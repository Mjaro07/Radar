"""Ekran radaru bez klikania: znajduje ESP32, otwiera strone i wysyla jej wyniki.

Uruchomienie: python ekran_radaru.py   (wymaga pyserial; koniec: Ctrl+C)
"""
import json
import queue
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial
from serial.tools import list_ports

ADRES = ("127.0.0.1", 8765)  # tylko ten komputer
STRONA = Path(__file__).with_name("ekran_radaru.html")
klienci = set()
blokada = threading.Lock()
ostatni_stan = None


def wyslij(tekst):
    with blokada:
        for k in klienci:
            k.put(tekst)


def stan(tekst, blad=False):
    """Pokazuje komunikat w terminalu i na stronie, ale tylko gdy sie zmienil."""
    global ostatni_stan
    nowy = "event: stan\ndata: " + json.dumps({"tekst": tekst, "blad": blad}) + "\n\n"
    if nowy != ostatni_stan:
        ostatni_stan = nowy
        print("#", tekst, flush=True)
        wyslij(nowy)


def znajdz_port():
    for p in list_ports.comports():
        if p.vid == 0x10C4:  # uklad CP210x na plytce ESP32
            return p.device
    return None


def czytaj_radar():
    while True:
        nazwa = znajdz_port()
        if nazwa is None:
            stan("Nie widzę ESP32. Podłącz kabel USB.", True)
            time.sleep(1)
            continue
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = nazwa, 115200, 1
        s.dtr = s.rts = False  # nie resetuj plytki przy laczeniu
        try:
            s.open()
            stan(f"Połączono z ESP32 ({nazwa})")
            while True:
                linia = s.readline().decode("utf-8", "replace").strip()
                if linia:
                    print(linia, flush=True)
                    wyslij(f"data: {linia}\n\n")
        except serial.SerialException:
            if znajdz_port():
                stan(f"Port {nazwa} jest zajęty. Zamknij Serial Monitor.", True)
        finally:
            s.close()
        time.sleep(1)


class Serwer(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            tresc = STRONA.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(tresc)))
            self.end_headers()
            self.wfile.write(tresc)
        elif self.path == "/dane":
            self.wyslij_dane()
        else:
            self.send_error(404)

    def wyslij_dane(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        k = queue.Queue()
        with blokada:
            klienci.add(k)
        try:
            self.wfile.write((ostatni_stan or ": start\n\n").encode())
            while True:
                try:
                    tekst = k.get(timeout=5)
                except queue.Empty:
                    tekst = ": nadal dzialam\n\n"
                self.wfile.write(tekst.encode())
        except OSError:
            pass  # strona zostala zamknieta
        finally:
            with blokada:
                klienci.discard(k)

    def log_message(self, *_):
        pass


class Http(ThreadingHTTPServer):
    allow_reuse_address = False
    daemon_threads = True


def main():
    url = f"http://{ADRES[0]}:{ADRES[1]}/"
    try:
        serwer = Http(ADRES, Serwer)
    except OSError:
        print("# Ekran radaru juz dziala, otwieram strone:", url)
        webbrowser.open(url)
        return
    print("# Strona:", url, "(koniec: Ctrl+C)", flush=True)
    threading.Thread(target=czytaj_radar, daemon=True).start()
    webbrowser.open(url)
    try:
        serwer.serve_forever()
    except KeyboardInterrupt:
        print("# Koniec")


if __name__ == "__main__":
    main()
