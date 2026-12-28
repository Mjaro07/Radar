"""Monitoring strefy - część z kamerą.

Rozpoznaje obiekty w obrazie i podaje kąt, pod jakim je widać:
    czlowiek - gotowy model YOLO
    balon    - okrągły kształt w mocnym kolorze, razem z nazwą koloru
    inny     - cokolwiek innego, co się rusza
Kąt: 0 = na wprost, minus = w lewo, plus = w prawo.

Uruchomienie:
    python kamera.py                          kamera nr 0
    python kamera.py --zrodlo usb             płytka XIAO ESP32S3 Sense przez USB
    python kamera.py --zrodlo wifi            ta sama płytka przez WiFi (najpierw ustaw_wifi.py)
    python kamera.py --zrodlo wifi:ADRES_IP   jak wyżej, gdy nazwa kamera1.local nie działa
    python kamera.py --zrodlo wifi --strona   dodatkowo podgląd w przeglądarce na innym komputerze
    python kamera.py --zrodlo 1               inna kamera
    python kamera.py --zrodlo http://IP/...   strumień z sieci
Klawisze (kliknij najpierw okno z obrazem):
    s = zapisz zdjęcie do folderu zdjecia,  q = koniec
"""
import argparse
import base64
import collections
import hmac
import http.client
import json
import math
import secrets
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import serial
from serial.tools import list_ports
from ultralytics import YOLO

OKNO = "Monitoring strefy"
ZDJECIA = Path(__file__).parent / "zdjecia"
PLIK_HASLA = Path(__file__).parent / "haslo_kamery.txt"  # poza GitHubem
KLATKI_NA_START = 30  # tyle klatek program uczy się pustego tła
JADRO = np.ones((5, 5), np.uint8)
KLASA_CZLOWIEK = 0  # numer klasy "person" w modelu YOLO
KOLORY = {"czlowiek": (0, 0, 255), "balon": (255, 0, 255), "inny": (0, 255, 0)}  # BGR

# Nazwa koloru i najwyższy odcień (skala OpenCV 0-179), do którego sięga.
NAZWY_KOLOROW = [("czerwony", 8), ("pomaranczowy", 20), ("zolty", 34), ("zielony", 85),
                 ("niebieski", 128), ("fioletowy", 150), ("rozowy", 168), ("czerwony", 179)]


class KameraUSB:
    """Płytka z programem kamera_usb.ino. Ma te same metody co cv2.VideoCapture."""
    VID_ESPRESSIF = 0x303A

    def __init__(self):
        porty = [p.device for p in list_ports.comports() if p.vid == self.VID_ESPRESSIF]
        self.port = None
        if porty:
            try:
                self.port = serial.Serial(porty[0], 115200, timeout=1, write_timeout=1)
            except serial.SerialException as blad:
                print(f"Port {porty[0]} jest zajęty lub niedostępny: {blad}", file=sys.stderr)

    def isOpened(self):
        return self.port is not None

    def _klatka(self):
        self.port.reset_input_buffer()
        self.port.write(b"k")
        smieci = self.port.read_until(b"JPG0")
        if not smieci.endswith(b"JPG0"):
            if b"BLAD" in smieci:
                print(smieci.decode("utf-8", "replace").strip(), file=sys.stderr)
            return None
        dlugosc = int.from_bytes(self.port.read(4), "little")
        if not 0 < dlugosc < 1_000_000:
            return None
        dane = self.port.read(dlugosc)
        if len(dane) < dlugosc:
            return None
        return cv2.imdecode(np.frombuffer(dane, np.uint8), cv2.IMREAD_COLOR)

    def read(self):
        for _ in range(8):  # po restarcie płytka potrzebuje kilku sekund
            try:
                obraz = self._klatka()
            except serial.SerialException as blad:
                print(f"Płytka odłączona: {blad}", file=sys.stderr)
                return False, None
            if obraz is not None:
                return True, obraz
        return False, None

    def release(self):
        if self.port:
            self.port.close()


def kat_z_piksela(x, szerokosc, pole_widzenia):
    """Zamienia położenie w poziomie (piksele) na kąt w stopniach."""
    ogniskowa = (szerokosc / 2) / math.tan(math.radians(pole_widzenia / 2))
    return math.degrees(math.atan((x - szerokosc / 2) / ogniskowa))


def najwiekszy_obiekt(maska, min_pole):
    """Zwraca prostokąt (x, y, szer, wys) największej plamy albo None."""
    maska = cv2.morphologyEx(maska, cv2.MORPH_OPEN, JADRO)
    maska = cv2.morphologyEx(maska, cv2.MORPH_CLOSE, JADRO, iterations=3)
    kontury, _ = cv2.findContours(maska, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not kontury:
        return None
    najwiekszy = max(kontury, key=cv2.contourArea)
    if cv2.contourArea(najwiekszy) < min_pole:
        return None
    return cv2.boundingRect(najwiekszy)


def haslo_kamery():
    """Hasło do kamery i strony. Za pierwszym razem losuje je i zapisuje do pliku."""
    if not PLIK_HASLA.exists():
        PLIK_HASLA.touch(mode=0o600)
        PLIK_HASLA.write_text(secrets.token_hex(6) + "\n")
    return PLIK_HASLA.read_text().strip()


class KameraWiFi:
    """Płytka z programem kamera_usb.ino przez WiFi. Metody jak w cv2.VideoCapture.

    Klatki odbiera osobny wątek, a read() daje zawsze najnowszą, więc obraz się nie opóźnia.
    """
    PORT = 80

    def __init__(self, adres, jakosc):
        self.adres = adres
        self.naglowki = {"X-Haslo": haslo_kamery(), "X-Jakosc": str(jakosc)}
        self.nowa = threading.Condition()
        self.dane = None  # najnowsza, jeszcze nieodebrana klatka JPEG
        self.sygnal = None
        self.czasy = collections.deque(maxlen=20)
        self.blad = None
        self.zle_haslo = False
        self.koniec = False
        threading.Thread(target=self._odbieraj, daemon=True).start()

    def _odbieraj(self):
        while not self.koniec and not self.zle_haslo:
            polaczenie = None
            try:
                ip = socket.gethostbyname(self.adres)
                polaczenie = http.client.HTTPConnection(ip, self.PORT, timeout=4)
                polaczenie.request("GET", "/strumien", headers=self.naglowki)
                self._strumien(polaczenie.getresponse())
            except (OSError, ValueError, http.client.HTTPException) as blad:
                self.blad = blad
            finally:
                if polaczenie:
                    polaczenie.close()
            time.sleep(0.5)

    def _strumien(self, odpowiedz):
        if odpowiedz.status == 403:
            with self.nowa:
                self.zle_haslo = True
                self.nowa.notify_all()
            return
        if odpowiedz.status != 200:
            raise http.client.HTTPException(f"kamera odpowiedziała kodem {odpowiedz.status}")
        sygnal = None
        while not self.koniec:
            linia = odpowiedz.readline()
            if not linia:
                return
            nazwa, _, wartosc = linia.decode("latin-1").partition(":")
            if nazwa == "X-Sygnal":
                sygnal = int(wartosc)
            elif nazwa == "Content-Length":
                odpowiedz.readline()  # pusta linia po nagłówkach
                dane = odpowiedz.read(int(wartosc))
                with self.nowa:
                    self.dane, self.sygnal = dane, sygnal
                    self.czasy.append(time.monotonic())
                    self.nowa.notify_all()

    def isOpened(self):
        print(f"Łączę z kamerą {self.adres} (do 30 s)...", file=sys.stderr)
        return self.read(30)[0]

    def read(self, czekaj=15):
        """Czeka na nową klatkę. Krótkie zerwanie WiFi nie kończy programu."""
        termin = time.monotonic() + czekaj
        while True:
            with self.nowa:
                self.nowa.wait_for(lambda: self.dane or self.zle_haslo, termin - time.monotonic())
                dane, self.dane = self.dane, None
            if self.zle_haslo:
                sys.exit("Kamera odrzuciła hasło. Podłącz ją przez USB i uruchom ustaw_wifi.py.")
            if dane is None:
                print(f"Brak obrazu z kamery {self.adres}: {self.blad}", file=sys.stderr)
                return False, None
            obraz = cv2.imdecode(np.frombuffer(dane, np.uint8), cv2.IMREAD_COLOR)
            if obraz is not None:
                return True, obraz

    def opis(self):
        """Siła sygnału i szybkość, do pokazania na podglądzie."""
        if self.sygnal is None or len(self.czasy) < 2:
            return ""
        ocena = "dobry" if self.sygnal >= -65 else "sredni" if self.sygnal >= -75 else "slaby"
        na_sekunde = (len(self.czasy) - 1) / (self.czasy[-1] - self.czasy[0])
        return f"WiFi {self.sygnal} dBm ({ocena}), {na_sekunde:.0f} kl/s"

    def release(self):
        self.koniec = True


class Strona:
    """Podgląd w przeglądarce, tylko po podaniu hasła (użytkownik: kamera)."""
    HTML = ("<!doctype html><html lang=pl><meta charset=utf-8>"
            "<meta name=viewport content='width=device-width'><title>Monitoring strefy</title>"
            "<style>body{margin:0;background:#111;display:grid;place-items:center;height:100vh}"
            "img{width:100vw;height:100vh;object-fit:contain}</style>"
            "<img src=/obraz alt='Obraz z kamery'></html>").encode()

    def __init__(self, port):
        self.jpeg = None
        self.nowa = threading.Condition()
        strona = self
        oczekiwane = "Basic " + base64.b64encode(f"kamera:{haslo_kamery()}".encode()).decode()

        class Obsluga(BaseHTTPRequestHandler):
            timeout = 10

            def log_message(self, *_):
                pass

            def do_GET(self):
                podane = self.headers.get("Authorization", "")
                if not hmac.compare_digest(podane.encode(), oczekiwane.encode()):
                    self.send_response(401)
                    self.send_header("WWW-Authenticate", 'Basic realm="Kamera"')
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                elif self.path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(strona.HTML)))
                    self.end_headers()
                    self.wfile.write(strona.HTML)
                elif self.path == "/obraz":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=klatka")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.obraz()
                else:
                    self.send_error(404)

            def obraz(self):
                try:
                    while True:
                        with strona.nowa:
                            if not strona.nowa.wait(timeout=10):
                                return
                            jpeg = strona.jpeg
                        self.wfile.write(b"--klatka\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except OSError:
                    pass  # ktoś zamknął przeglądarkę

        self.serwer = ThreadingHTTPServer(("", port), Obsluga)
        self.serwer.daemon_threads = True
        threading.Thread(target=self.serwer.serve_forever, daemon=True).start()
        print(f"Podgląd: http://{adres_laptopa()}:{port}  użytkownik: kamera, "
              f"hasło w pliku {PLIK_HASLA.name}", file=sys.stderr)

    def pokaz(self, obraz):
        jpeg = cv2.imencode(".jpg", obraz, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        with self.nowa:
            self.jpeg = jpeg
            self.nowa.notify_all()


def adres_laptopa():
    """Adres IP laptopa w sieci domowej (connect na UDP niczego nie wysyła)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.168.0.1", 9))
            return s.getsockname()[0]
        except OSError:
            return "localhost"


def nazwa_koloru(odcien, nasycenie):
    # Różowy ma prawie ten sam odcień co czerwony, tylko jest bledszy.
    if nasycenie < 140 and (odcien >= 151 or odcien <= 3):
        return "rozowy"
    return next(nazwa for nazwa, koniec in NAZWY_KOLOROW if round(odcien) % 180 <= koniec)


def znajdz_balony(hsv, min_pole):
    """Zwraca listę par (nazwa koloru, prostokąt) dla okrągłych plam w mocnym kolorze."""
    odcien, nasycenie, jasnosc = cv2.split(hsv)
    # Skóra ma odcień 4-22 (pomarańcz), więc tam wymagamy dużo mocniejszego koloru.
    skora = (odcien >= 4) & (odcien <= 22)
    rozowy = (odcien >= 155) & (odcien <= 179)  # blady, więc próg jest niższy
    mocny = (nasycenie >= np.where(skora, 170, np.where(rozowy, 55, 85))) & (jasnosc >= 30)
    balony = []
    for srodek in range(0, 180, 10):  # zakresy zachodzą na siebie, żeby nie przeciąć balonu
        roznica = np.abs(odcien.astype(np.int16) - srodek)
        roznica = np.minimum(roznica, 180 - roznica)
        maska = ((roznica <= 12) & mocny).astype(np.uint8)
        maska = cv2.morphologyEx(maska, cv2.MORPH_OPEN, JADRO)
        maska = cv2.morphologyEx(maska, cv2.MORPH_CLOSE, JADRO, iterations=2)
        kontury, _ = cv2.findContours(maska, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for kontur in kontury:
            pole = cv2.contourArea(kontur)
            if pole < min_pole:
                continue
            otoczka = cv2.convexHull(kontur)
            pole_otoczki = cv2.contourArea(otoczka)
            okraglosc = 4 * math.pi * pole_otoczki / cv2.arcLength(otoczka, True) ** 2
            if pole / pole_otoczki < 0.88 or okraglosc < 0.87:  # koło ma 1, kwadrat 0.79
                continue
            wnetrze = np.zeros_like(maska)
            cv2.drawContours(wnetrze, [kontur], -1, 1, -1)
            piksele = (wnetrze & maska) > 0
            kat = odcien[piksele].astype(float) * 2 * math.pi / 180
            sredni = math.atan2(np.sin(kat).mean(), np.cos(kat).mean()) * 180 / (2 * math.pi)
            nazwa = nazwa_koloru(sredni % 180, np.median(nasycenie[piksele]))
            balony.append((pole, nazwa, cv2.boundingRect(kontur)))

    # Ten sam balon wychodzi w kilku zakresach: zostaje największa plama.
    wynik = []
    for _, nazwa, (x, y, w, h) in sorted(balony, reverse=True):
        sx, sy = x + w / 2, y + h / 2
        if not any(a <= sx <= a + c and b <= sy <= b + d for _, (a, b, c, d) in wynik):
            wynik.append((nazwa, (x, y, w, h)))
    return wynik


class PewneBalony:
    """Przepuszcza balon dopiero, gdy widać go w tym samym miejscu w 3 z ostatnich 5 klatek."""
    OKNO_KLATEK = 5
    ILE_TRAFIEN = 3

    def __init__(self):
        self.slady = []  # [prostokąt, historia: nazwa koloru albo None w każdej klatce]

    def sprawdz(self, balony):
        """Zwraca dwie listy: pewne balony (nazwa, prostokąt) i prostokąty jeszcze niepewnych."""
        pewne, niepewne = [], []
        wolne = list(self.slady)
        for nazwa, prostokat in balony:
            slad = min(wolne, key=lambda s: self._odleglosc(s[0], prostokat), default=None)
            if slad and self._odleglosc(slad[0], prostokat) <= max(prostokat[2:]):
                wolne.remove(slad)
            else:
                slad = [prostokat, collections.deque(maxlen=self.OKNO_KLATEK)]
                self.slady.append(slad)
            slad[0] = prostokat
            slad[1].append(nazwa)
            nazwy = [n for n in slad[1] if n]
            if len(nazwy) >= self.ILE_TRAFIEN:
                pewne.append((max(set(nazwy), key=nazwy.count), prostokat))
            else:
                niepewne.append(prostokat)
        for slad in wolne:
            slad[1].append(None)
        self.slady = [s for s in self.slady if any(s[1])]
        return pewne, niepewne

    @staticmethod
    def _odleglosc(a, b):
        return math.hypot(a[0] + a[2] / 2 - b[0] - b[2] / 2, a[1] + a[3] / 2 - b[1] - b[3] / 2)


def znajdz_ludzi(model, obraz, pewnosc):
    """Zwraca listę prostokątów (x, y, szer, wys) z ludźmi."""
    wynik = model.predict(obraz, classes=[KLASA_CZLOWIEK], conf=pewnosc, verbose=False)[0]
    ludzie = []
    for x1, y1, x2, y2 in wynik.boxes.xyxy.tolist():
        ludzie.append((int(x1), int(y1), int(x2 - x1), int(y2 - y1)))
    return ludzie


def zamaz(maska, prostokat, margines=0.1):
    """Czyści w masce prostokąt z zapasem, żeby nie liczyć tego samego obiektu dwa razy."""
    x, y, w, h = prostokat
    dx, dy = int(w * margines), int(h * margines)
    maska[max(0, y - dy):y + h + dy, max(0, x - dx):x + w + dx] = 0


def rozpoznaj(ludzie, balony, niepewne, ruch, min_pole):
    """Zwraca listę trójek (typ, nazwa koloru, prostokąt). ruch=None oznacza, że tło nie jest jeszcze znane."""
    obiekty = [("czlowiek", None, r) for r in ludzie]
    obiekty += [("balon", nazwa, r) for nazwa, r in balony]
    if ruch is not None:
        maska = cv2.inRange(ruch, 255, 255)  # 127 to cień, pomijamy
        for prostokat in [r for _, _, r in obiekty] + niepewne:
            zamaz(maska, prostokat)
        inny = najwiekszy_obiekt(maska, min_pole)
        if inny:
            obiekty.append(("inny", None, inny))
    return obiekty


def main():
    p = argparse.ArgumentParser(description="Wykrywanie obiektu kamerą")
    p.add_argument("--zrodlo", default="0", help="usb, wifi, wifi:ADRES_IP, numer kamery, adres strumienia albo plik wideo")
    p.add_argument("--pole-widzenia", type=float, default=70.0,
                   help="poziomy kąt widzenia kamery w stopniach")
    p.add_argument("--min-pole", type=float, default=0.5,
                   help="najmniejszy obiekt, w procentach obrazu")
    p.add_argument("--pewnosc", type=float, default=0.5,
                   help="od jakiej pewności (0-1) uznać, że to człowiek")
    p.add_argument("--model", default="yolo11n.pt", help="model YOLO (pobierze się za pierwszym razem)")
    p.add_argument("--co-ile", type=float, default=0.2, help="co ile sekund wypisać pomiar")
    p.add_argument("--bez-okna", action="store_true", help="tylko dane, bez podglądu")
    p.add_argument("--jakosc", type=int, default=20,
                   help="kompresja obrazu przez WiFi, 8-40: więcej = szybciej, ale gorszy obraz")
    p.add_argument("--strona", action="store_true", help="podgląd w przeglądarce w sieci domowej")
    p.add_argument("--port", type=int, default=8000, help="port strony z podglądem")
    a = p.parse_args()

    model = YOLO(a.model)
    if a.zrodlo == "usb":
        kamera = KameraUSB()
    elif a.zrodlo.split(":")[0] == "wifi":
        kamera = KameraWiFi(a.zrodlo.partition(":")[2] or "kamera1.local", a.jakosc)
    else:
        kamera = cv2.VideoCapture(int(a.zrodlo) if a.zrodlo.isdigit() else a.zrodlo)
    if not kamera.isOpened():
        sys.exit("Nie mogę otworzyć kamery. Sprawdź numer (--zrodlo) i zgodę na kamerę w systemie.")

    tlo = cv2.createBackgroundSubtractorMOG2(history=500, varThreshold=40, detectShadows=True)

    strona = Strona(a.port) if a.strona else None
    if not a.bez_okna:
        cv2.namedWindow(OKNO)

    pewne_balony = PewneBalony()
    start = time.monotonic()
    ostatni_wpis = -a.co_ile
    klatka_nr = 0
    try:
        while True:
            ok, obraz = kamera.read()
            if not ok:
                print("Brak obrazu z kamery - koniec.", file=sys.stderr)
                break
            klatka_nr += 1
            wys, szer = obraz.shape[:2]
            hsv = cv2.cvtColor(obraz, cv2.COLOR_BGR2HSV)

            ruch = tlo.apply(cv2.GaussianBlur(obraz, (5, 5), 0))
            uczy_sie = klatka_nr <= KLATKI_NA_START
            ludzie = znajdz_ludzi(model, obraz, a.pewnosc)
            min_pole = a.min_pole / 100 * wys * szer
            balony, niepewne = pewne_balony.sprawdz(znajdz_balony(hsv, min_pole))
            obiekty = rozpoznaj(ludzie, balony, niepewne, None if uczy_sie else ruch, min_pole)
            pomiary = [(typ, kolor, round(kat_z_piksela(x + w / 2, szer, a.pole_widzenia), 1))
                       for typ, kolor, (x, y, w, h) in obiekty]

            # Jedna linia na obiekt; gdy pusto, jedna linia z "wykryto": false.
            teraz = time.monotonic() - start
            if not uczy_sie and teraz - ostatni_wpis >= a.co_ile:
                ostatni_wpis = teraz
                for typ, kolor, kat in pomiary or [(None, None, None)]:
                    print(json.dumps({"t_ms": int(teraz * 1000), "zrodlo": "kamera", "typ": typ,
                                      "kolor": kolor, "kat": kat, "wykryto": typ is not None}), flush=True)

            if strona or not a.bez_okna:
                czysty = obraz.copy()  # bez ramek, do zapisu zdjęcia
                cv2.line(obraz, (szer // 2, 0), (szer // 2, wys), (120, 120, 120), 1)
                for (typ, kolor, (x, y, w, h)), (_, _, kat) in zip(obiekty, pomiary):
                    cv2.rectangle(obraz, (x, y), (x + w, y + h), KOLORY[typ], 2)
                    podpis = f"{typ} {kolor}" if kolor else typ
                    cv2.putText(obraz, f"{podpis} {kat:+.1f} st.", (x, max(20, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, KOLORY[typ], 2)
                if uczy_sie:
                    napis = "ucze sie tla, nie wchodz w kadr"
                else:
                    napis = f"obiekty: {len(obiekty)}"
                cv2.putText(obraz, napis, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                if isinstance(kamera, KameraWiFi):
                    cv2.putText(obraz, kamera.opis(), (10, wys - 12),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            if strona:
                strona.pokaz(obraz)
            if not a.bez_okna:
                cv2.imshow(OKNO, obraz)
                klawisz = cv2.waitKey(1) & 0xFF
                if klawisz == ord("q"):
                    break
                if klawisz == ord("s"):
                    ZDJECIA.mkdir(exist_ok=True)
                    plik = ZDJECIA / time.strftime("%Y%m%d_%H%M%S.png")
                    cv2.imwrite(str(plik), czysty)
                    print(f"Zapisano {plik}", file=sys.stderr)
    except KeyboardInterrupt:
        pass
    finally:
        kamera.release()
        if not a.bez_okna:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
