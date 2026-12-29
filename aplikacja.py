"""Aplikacja w przeglądarce: obraz z kamer, dziennik, statystyki, radar i alarm.

Uruchamia ją kamera.py z opcją --aplikacja. Wygląd strony jest w pliku aplikacja.html.
Każde żądanie wymaga hasła (użytkownik: kamera).
"""
import base64
import collections
import hmac
import json
import math
import socket
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import serial

HTML = Path(__file__).parent / "aplikacja.html"


def adres_laptopa():
    """Adres IP laptopa w sieci domowej (connect na UDP niczego nie wysyła)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.168.0.1", 9))
            return s.getsockname()[0]
        except OSError:
            return "localhost"


class Radar:
    """Czyta z USB pomiary radaru w formacie opisanym w README.md (jeden JSON w linii)."""
    PAMIEC = 5.0  # s; tyle punkt zostaje na ekranie

    def __init__(self, port):
        self.port = port
        self.kat = None
        self.ostatnio = -math.inf
        self.punkty = collections.deque(maxlen=500)  # (czas, kąt, odległość w cm)
        if port:
            threading.Thread(target=self._czytaj, daemon=True).start()

    def _czytaj(self):
        while True:  # po odłączeniu kabla próbuje od nowa
            try:
                with serial.Serial(self.port, 115200, timeout=1) as usb:
                    while True:
                        self.przyjmij(usb.readline())
            except (serial.SerialException, OSError):
                time.sleep(2)

    def przyjmij(self, linia):
        try:
            d = json.loads(linia)
            kat, cm = float(d["kat"]), d.get("odleglosc_cm")
            cm = float(cm) if d.get("wykryto") and cm is not None else None
        except (ValueError, TypeError, KeyError, AttributeError):
            return  # urwana linia albo komunikat startowy płytki
        if not math.isfinite(kat) or (cm is not None and not math.isfinite(cm)):
            return
        self.kat, self.ostatnio = kat, time.monotonic()
        if cm is not None:
            self.punkty.append((self.ostatnio, kat, cm))

    def stan(self):
        teraz = time.monotonic()
        return {"polaczony": teraz - self.ostatnio < 3, "kat": self.kat,
                "punkty": [{"kat": k, "cm": cm, "wiek": round((teraz - t) / self.PAMIEC, 2)}
                           for t, k, cm in list(self.punkty) if teraz - t < self.PAMIEC]}


class Aplikacja:
    """Serwer strony. Obrazy dostaje z głównej pętli przez pokaz()."""

    def __init__(self, port, haslo, stanowiska, dziennik, radar, zrob_zdjecia, kolory, strzalka=None):
        self.stanowiska, self.dziennik, self.radar = stanowiska, dziennik, radar
        self.zrob_zdjecia = zrob_zdjecia
        self.monitoring = True
        self.kolory, self.strzalka = kolory, strzalka
        self.oznaczany = None  # kolor balonów z celownikiem na obrazie, wspólny dla wszystkich oglądających
        self.obrazy = [(0, b"")] * len(stanowiska)  # (numer klatki, JPEG) dla każdej kamery
        self.nowa = threading.Condition()
        self.oczekiwane = "Basic " + base64.b64encode(f"kamera:{haslo}".encode()).decode()
        self.adres = f"http://{adres_laptopa()}:{port}"
        aplikacja = self

        class Obsluga(ObslugaHTTP):
            app = aplikacja

        self.serwer = Serwer(("", port), Obsluga)
        threading.Thread(target=self.serwer.serve_forever, daemon=True).start()
        print(f"Aplikacja: {self.adres}  użytkownik: kamera, hasło w pliku haslo_kamery.txt", file=sys.stderr)

    def pokaz(self, nr, obraz):
        jpeg = cv2.imencode(".jpg", obraz, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        with self.nowa:
            self.obrazy[nr] = (self.obrazy[nr][0] + 1, jpeg)
            self.nowa.notify_all()

    def stan(self):
        return {"adres": self.adres, "monitoring": self.monitoring, "oznaczany": self.oznaczany,
                "kamery": [s.stan() for s in self.stanowiska], "radar": self.radar.stan(),
                "strzalka": self.strzalka.stan() if self.strzalka else None,
                "wpisy": self.dziennik.licznik, "alarm": self.dziennik.ostatni_czlowiek}


class Serwer(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], OSError):  # OSError = ktoś zamknął stronę w trakcie
            super().handle_error(request, client_address)


class ObslugaHTTP(BaseHTTPRequestHandler):
    timeout = 10
    app = None

    def log_message(self, *_):
        pass

    def _wpuszczony(self):
        podane = self.headers.get("Authorization", "")
        if hmac.compare_digest(podane.encode(), self.app.oczekiwane.encode()):
            return True
        self.send_response(401)
        self.send_header("WWW-Authenticate", 'Basic realm="Kamera"')
        self.send_header("Content-Length", "0")
        self.end_headers()
        return False

    def _odpowiedz(self, dane, typ="application/json"):
        if not isinstance(dane, bytes):
            dane = json.dumps(dane).encode()
        self.send_response(200)
        self.send_header("Content-Type", typ)
        self.send_header("Content-Length", str(len(dane)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(dane)

    def do_GET(self):
        if not self._wpuszczony():
            return
        adres = urllib.parse.urlsplit(self.path)
        if adres.path == "/":
            self._odpowiedz(HTML.read_bytes(), "text/html; charset=utf-8")
        elif adres.path == "/stan":
            self._odpowiedz(self.app.stan())
        elif adres.path == "/dziennik":
            dzien = urllib.parse.parse_qs(adres.query).get("dzien", [time.strftime("%Y-%m-%d")])[0]
            self._odpowiedz(self.app.dziennik.dzien(dzien))
        elif adres.path in [f"/obraz/{nr}" for nr in range(len(self.app.stanowiska))]:
            self._obraz(int(adres.path.rsplit("/", 1)[1]))
        else:
            self.send_error(404)

    def do_POST(self):
        if not self._wpuszczony():
            return
        # Przeglądarka sama dołącza hasło, więc bez tego nagłówka obca strona mogłaby klikać za nas.
        if self.headers.get("X-Aplikacja") != "1":
            self.send_error(403)
        elif self.path in ("/monitoring/wlacz", "/monitoring/wylacz"):
            self.app.monitoring = self.path.endswith("/wlacz")
            self._odpowiedz({"monitoring": self.app.monitoring})
        elif self.path == "/oznacz/brak" or self.path.removeprefix("/oznacz/") in self.app.kolory:
            kolor = self.path.rsplit("/", 1)[1]
            self.app.oznaczany = None if kolor == "brak" else kolor
            self._odpowiedz({"oznaczany": self.app.oznaczany})
        elif self.path.startswith("/strzalka/") and self.app.strzalka:
            try:
                self.app.strzalka.polecenie(*self.path.split("/")[2:4])
                self._odpowiedz({})
            except ValueError:
                self.send_error(400)
        elif self.path == "/zdjecie":
            self._odpowiedz({"pliki": self.app.zrob_zdjecia()})
        else:
            self.send_error(404)

    def _obraz(self, nr):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=klatka")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        wyslana = 0
        try:
            self.wfile.write(b"--klatka\r\n")
            while True:
                with self.app.nowa:
                    # Chrome pokazuje klatkę dopiero po nadejściu następnej, więc ostatnią powtarzamy.
                    self.app.nowa.wait_for(lambda: self.app.obrazy[nr][0] != wyslana, 1)
                    wyslana, jpeg = self.app.obrazy[nr]
                if jpeg:
                    self.wfile.write(b"Content-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode()
                                     + b"\r\n\r\n" + jpeg + b"\r\n--klatka\r\n")
        except OSError:
            pass  # ktoś zamknął przeglądarkę
