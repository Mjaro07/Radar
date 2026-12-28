"""Monitoring strefy - część z kamerą.

Rozpoznaje obiekty w obrazie i podaje kąt, pod jakim je widać:
    czlowiek - gotowy model YOLO
    balon    - kolor kliknięty myszką
    inny     - cokolwiek innego, co się rusza
Kąt: 0 = na wprost, minus = w lewo, plus = w prawo.

Uruchomienie:
    python kamera.py                          kamera nr 0
    python kamera.py --zrodlo usb             płytka XIAO ESP32S3 Sense przez USB
    python kamera.py --zrodlo 1               inna kamera
    python kamera.py --zrodlo http://IP/...   strumień z sieci
Klawisze (kliknij najpierw okno z obrazem):
    klik myszką na balon = zapamiętaj jego kolor
    r = zapomnij kolor balonu,  q = koniec
"""
import argparse
import json
import math
import sys
import time

import cv2
import numpy as np
import serial
from serial.tools import list_ports
from ultralytics import YOLO

OKNO = "Monitoring strefy"
KLATKI_NA_START = 30  # tyle klatek program uczy się pustego tła
JADRO = np.ones((5, 5), np.uint8)
KLASA_CZLOWIEK = 0  # numer klasy "person" w modelu YOLO
KOLORY = {"czlowiek": (0, 0, 255), "balon": (255, 0, 255), "inny": (0, 255, 0)}  # BGR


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


def probka_koloru(hsv, x, y):
    """Typowy kolor (HSV) z małego kwadratu wokół klikniętego punktu."""
    wycinek = hsv[max(0, y - 5):y + 6, max(0, x - 5):x + 6].reshape(-1, 3)
    # Odcień jest kołem 0-179, więc uśredniamy go jako kąt (ważne dla czerwieni).
    kat = wycinek[:, 0].astype(float) * 2 * math.pi / 180
    odcien = math.atan2(np.sin(kat).mean(), np.cos(kat).mean()) * 180 / (2 * math.pi)
    return odcien % 180, np.median(wycinek[:, 1]), np.median(wycinek[:, 2])


def maska_koloru(hsv, kolor, tolerancja=10):
    odcien, nasycenie, jasnosc = kolor
    roznica = np.abs(hsv[:, :, 0].astype(np.int16) - int(round(odcien)))
    roznica = np.minimum(roznica, 180 - roznica)
    pasuje = ((roznica <= tolerancja)
              & (hsv[:, :, 1] >= max(50, nasycenie * 0.5))
              & (hsv[:, :, 2] >= max(40, jasnosc * 0.4)))
    return pasuje.astype(np.uint8) * 255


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


def rozpoznaj(ludzie, hsv, ruch, kolor, min_pole):
    """Zwraca listę par (typ, prostokąt). ruch=None oznacza, że tło nie jest jeszcze znane."""
    obiekty = [("czlowiek", r) for r in ludzie]
    if kolor is not None:
        balon = najwiekszy_obiekt(maska_koloru(hsv, kolor), min_pole)
        if balon:
            obiekty.append(("balon", balon))
    if ruch is not None:
        maska = cv2.inRange(ruch, 255, 255)  # 127 to cień, pomijamy
        for _, prostokat in obiekty:
            zamaz(maska, prostokat)
        inny = najwiekszy_obiekt(maska, min_pole)
        if inny:
            obiekty.append(("inny", inny))
    return obiekty


def main():
    p = argparse.ArgumentParser(description="Wykrywanie obiektu kamerą")
    p.add_argument("--zrodlo", default="0", help="usb, numer kamery, adres strumienia albo plik wideo")
    p.add_argument("--pole-widzenia", type=float, default=70.0,
                   help="poziomy kąt widzenia kamery w stopniach")
    p.add_argument("--min-pole", type=float, default=0.5,
                   help="najmniejszy obiekt, w procentach obrazu")
    p.add_argument("--pewnosc", type=float, default=0.5,
                   help="od jakiej pewności (0-1) uznać, że to człowiek")
    p.add_argument("--model", default="yolo11n.pt", help="model YOLO (pobierze się za pierwszym razem)")
    p.add_argument("--co-ile", type=float, default=0.2, help="co ile sekund wypisać pomiar")
    p.add_argument("--bez-okna", action="store_true", help="tylko dane, bez podglądu")
    a = p.parse_args()

    model = YOLO(a.model)
    if a.zrodlo == "usb":
        kamera = KameraUSB()
    else:
        kamera = cv2.VideoCapture(int(a.zrodlo) if a.zrodlo.isdigit() else a.zrodlo)
    if not kamera.isOpened():
        sys.exit("Nie mogę otworzyć kamery. Sprawdź numer (--zrodlo) i zgodę na kamerę w systemie.")

    tlo = cv2.createBackgroundSubtractorMOG2(history=500, varThreshold=40, detectShadows=True)
    stan = {"kolor": None, "klik": None}

    if not a.bez_okna:
        def myszka(zdarzenie, x, y, _flagi, _dane):
            if zdarzenie == cv2.EVENT_LBUTTONDOWN:
                stan["klik"] = (x, y)
        cv2.namedWindow(OKNO)
        cv2.setMouseCallback(OKNO, myszka)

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

            if stan["klik"]:
                stan["kolor"] = probka_koloru(hsv, *stan["klik"])
                stan["klik"] = None

            ruch = tlo.apply(cv2.GaussianBlur(obraz, (5, 5), 0))
            uczy_sie = klatka_nr <= KLATKI_NA_START
            ludzie = znajdz_ludzi(model, obraz, a.pewnosc)
            obiekty = rozpoznaj(ludzie, hsv, None if uczy_sie else ruch, stan["kolor"],
                                a.min_pole / 100 * wys * szer)
            pomiary = [(typ, round(kat_z_piksela(x + w / 2, szer, a.pole_widzenia), 1))
                       for typ, (x, y, w, h) in obiekty]

            # Jedna linia na obiekt; gdy pusto, jedna linia z "wykryto": false.
            teraz = time.monotonic() - start
            if not uczy_sie and teraz - ostatni_wpis >= a.co_ile:
                ostatni_wpis = teraz
                for typ, kat in pomiary or [(None, None)]:
                    print(json.dumps({"t_ms": int(teraz * 1000), "zrodlo": "kamera", "typ": typ,
                                      "kat": kat, "wykryto": typ is not None}), flush=True)

            if not a.bez_okna:
                cv2.line(obraz, (szer // 2, 0), (szer // 2, wys), (120, 120, 120), 1)
                for (typ, (x, y, w, h)), (_, kat) in zip(obiekty, pomiary):
                    cv2.rectangle(obraz, (x, y), (x + w, y + h), KOLORY[typ], 2)
                    cv2.putText(obraz, f"{typ} {kat:+.1f} st.", (x, max(20, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, KOLORY[typ], 2)
                if uczy_sie:
                    napis = "ucze sie tla, nie wchodz w kadr"
                else:
                    napis = f"obiekty: {len(obiekty)}"
                cv2.putText(obraz, napis, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                cv2.imshow(OKNO, obraz)
                klawisz = cv2.waitKey(1) & 0xFF
                if klawisz == ord("q"):
                    break
                if klawisz == ord("r"):
                    stan["kolor"] = None
    except KeyboardInterrupt:
        pass
    finally:
        kamera.release()
        if not a.bez_okna:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
