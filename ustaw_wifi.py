"""Zapisuje w płytce z kamerą albo strzałką nazwę i hasło sieci WiFi.

Podłącz płytkę przez USB, zamknij kamera.py i uruchom:
    python ustaw_wifi.py                    kamera
    python ustaw_wifi.py --strzalka         ESP32 ze strzałką
"""
import getpass
import sys
import time

import serial

from kamera import KameraUSB, haslo_kamery
from strzalka import port_strzalki


def znajdz_sieci(port):
    """Lista nazw sieci 2,4 GHz widzianych przez płytkę, od najsilniejszej."""
    port.reset_input_buffer()
    port.write(b"s")
    sieci = {}
    koniec = time.monotonic() + 20
    while time.monotonic() < koniec:
        linia = port.readline().decode("utf-8", "replace").rstrip("\r\n")
        if linia == "KONIEC":
            break
        czesci = linia.split(" ", 2)
        if len(czesci) == 3 and czesci[0] == "SIEC" and czesci[2]:
            sieci[czesci[2]] = max(int(czesci[1]), sieci.get(czesci[2], -200))
    return sorted(sieci.items(), key=lambda s: -s[1])


def wyslij(port, dane):
    """Wysyła po kawałku: przy wgrywaniu programu na płytkę ze strzałką duże paczki danych się psuły."""
    for i in range(0, len(dane), 16):
        port.write(dane[i:i + 16])
        port.flush()
        time.sleep(0.01)


def main():
    strzalka = sys.argv[1:2] == ["--strzalka"]
    if strzalka:
        port = serial.Serial(port_strzalki(), 115200, timeout=1)
    else:
        kamera = KameraUSB()
        if not kamera.isOpened():
            sys.exit("Nie widzę płytki. Sprawdź kabel USB i zamknij kamera.py.")
        port = kamera.port

    print("Szukam sieci 2,4 GHz (płytka nie obsługuje 5 GHz)...")
    sieci = znajdz_sieci(port)
    for nr, (nazwa, sila) in enumerate(sieci, 1):
        print(f"  {nr}. {nazwa}  ({sila} dBm)")
    siec = input("Numer sieci z listy albo jej nazwa: ").strip()
    if siec.isdigit() and 1 <= int(siec) <= len(sieci):
        siec = sieci[int(siec) - 1][0]
    haslo = getpass.getpass("Hasło sieci (nie będzie widoczne): ")
    if not siec:
        sys.exit("Nie podano nazwy sieci.")

    port.reset_input_buffer()
    wyslij(port, f"w{siec}\n{haslo}\n{haslo_kamery()}\n".encode())
    print("Łączę...")
    time.sleep(3)  # płytka najpierw zrywa stare połączenie
    for _ in range(20):
        port.reset_input_buffer()
        port.write(b"?")
        stan = port.readline().decode("utf-8", "replace").split()
        if len(stan) == 3 and stan[:2] == ["WIFI", "1"]:
            print(f"Połączono, adres płytki: {stan[2]}")
            print("Teraz uruchom: .venv/bin/python kamera.py --zrodlo wifi --aplikacja --bez-okna"
                  + (" --strzalka wifi" if strzalka else ""))
            print(f"Gdyby nie działało: {'--strzalka' if strzalka else '--zrodlo'} wifi:{stan[2]}")
            return
        time.sleep(1)
    sys.exit("Nie udało się połączyć. Sprawdź nazwę, hasło, sieć 2,4 GHz i czy antena jest wpięta w płytkę.")


if __name__ == "__main__":
    main()
