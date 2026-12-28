"""Monitoring strefy - część z kamerą.

Rozpoznaje obiekty w obrazie i podaje kąt, pod jakim je widać:
    czlowiek - gotowy model YOLO
    balon    - okrągły kształt w mocnym kolorze, razem z nazwą koloru
    inny     - cokolwiek innego, co się rusza
Kąt: 0 = na wprost, minus = w lewo, plus = w prawo.

Uruchomienie:
    python kamera.py                          kamera nr 0
    python kamera.py --zrodlo usb             płytka XIAO ESP32S3 Sense przez USB
    python kamera.py --zrodlo 1               inna kamera
    python kamera.py --zrodlo http://IP/...   strumień z sieci
Klawisze (kliknij najpierw okno z obrazem):
    s = zapisz zdjęcie do folderu zdjecia,  q = koniec
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import serial
from serial.tools import list_ports
from ultralytics import YOLO

OKNO = "Monitoring strefy"
ZDJECIA = Path(__file__).parent / "zdjecia"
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


def rozpoznaj(ludzie, hsv, ruch, min_pole):
    """Zwraca listę trójek (typ, nazwa koloru, prostokąt). ruch=None oznacza, że tło nie jest jeszcze znane."""
    obiekty = [("czlowiek", None, r) for r in ludzie]
    obiekty += [("balon", nazwa, r) for nazwa, r in znajdz_balony(hsv, min_pole)]
    if ruch is not None:
        maska = cv2.inRange(ruch, 255, 255)  # 127 to cień, pomijamy
        for _, _, prostokat in obiekty:
            zamaz(maska, prostokat)
        inny = najwiekszy_obiekt(maska, min_pole)
        if inny:
            obiekty.append(("inny", None, inny))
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

    if not a.bez_okna:
        cv2.namedWindow(OKNO)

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
            obiekty = rozpoznaj(ludzie, hsv, None if uczy_sie else ruch,
                                a.min_pole / 100 * wys * szer)
            pomiary = [(typ, kolor, round(kat_z_piksela(x + w / 2, szer, a.pole_widzenia), 1))
                       for typ, kolor, (x, y, w, h) in obiekty]

            # Jedna linia na obiekt; gdy pusto, jedna linia z "wykryto": false.
            teraz = time.monotonic() - start
            if not uczy_sie and teraz - ostatni_wpis >= a.co_ile:
                ostatni_wpis = teraz
                for typ, kolor, kat in pomiary or [(None, None, None)]:
                    print(json.dumps({"t_ms": int(teraz * 1000), "zrodlo": "kamera", "typ": typ,
                                      "kolor": kolor, "kat": kat, "wykryto": typ is not None}), flush=True)

            if not a.bez_okna:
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
