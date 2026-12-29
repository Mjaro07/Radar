"""Monitoring strefy - część z kamerą.

Rozpoznaje obiekty w obrazie i podaje kąt, pod jakim je widać:
    czlowiek - gotowy model YOLO
    balon    - okrągły kształt w mocnym kolorze, razem z nazwą koloru
    inny     - cokolwiek innego, co się rusza
Kąt: 0 = na wprost, minus = w lewo, plus = w prawo.

Uruchomienie:
    python kamera.py                          kamera laptopa
    python kamera.py --zrodlo wifi laptop     płytka i laptop naraz, obrazy obok siebie
    python kamera.py --zrodlo usb             płytka XIAO ESP32S3 Sense przez USB
    python kamera.py --zrodlo wifi            ta sama płytka przez WiFi (najpierw ustaw_wifi.py)
    python kamera.py --zrodlo wifi:ADRES_IP   jak wyżej, gdy nazwa kamera1.local nie działa
    python kamera.py --zrodlo wifi laptop --aplikacja --bez-okna
                                              aplikacja w przeglądarce, także na telefonie
    python kamera.py --zrodlo wifi --aplikacja --bez-okna --strzalka wifi
                                              dodatkowo strzałka na dwóch serwach, opis w README.md
    python kamera.py --zrodlo 1               inna kamera
    python kamera.py --zrodlo http://IP/...   strumień z sieci
Klawisze (kliknij najpierw okno z obrazem):
    s = zapisz zdjęcie z każdej kamery do folderu zdjecia,  q = koniec
Każde pojawienie się obiektu trafia też do pliku dziennik.csv (otworzysz go w Excelu lub Numbers).
"""
import argparse
import collections
import csv
import http.client
import json
import math
import secrets
import socket
import sys
import threading
import time
import webbrowser
from pathlib import Path

import cv2
import numpy as np
import serial
from serial.tools import list_ports
from ultralytics import YOLO

from aplikacja import Aplikacja, Radar
from strzalka import Strzalka, czy_strzalka, port_strzalki

OKNO = "Monitoring strefy"
ZDJECIA = Path(__file__).parent / "zdjecia"
PLIK_HASLA = Path(__file__).parent / "haslo_kamery.txt"  # poza GitHubem
MAKS_SZEROKOSC = 1280  # większy obraz tylko spowalnia rozpoznawanie
WYSOKOSC_PANELU = 480  # gdy kamer jest kilka
DZIENNIK = Path(__file__).parent / "dziennik.csv"  # poza GitHubem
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
        if len(porty) > 1:  # strzałka ma taki sam układ USB
            porty = [p for p in porty if not czy_strzalka(p)]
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


def pion_z_piksela(x, y, szerokosc, wysokosc, pole_widzenia):
    """Kąt w pionie: 0 = na wysokości kamery, plus = w górę. Zakłada, że kamera stoi poziomo."""
    ogniskowa = (szerokosc / 2) / math.tan(math.radians(pole_widzenia / 2))
    return math.degrees(math.atan2(wysokosc / 2 - y, math.hypot(ogniskowa, x - szerokosc / 2)))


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
        ok = self.read(30)[0]
        if not ok and not self.zle_haslo:
            print(f"Kamera {self.adres} nie odpowiada: {self.blad}", file=sys.stderr)
        return ok

    def read(self, czekaj=3):
        """Czeka na nową klatkę. Krótkie zerwanie WiFi nie kończy programu."""
        termin = time.monotonic() + czekaj
        while True:
            with self.nowa:
                self.nowa.wait_for(lambda: self.dane or self.zle_haslo, termin - time.monotonic())
                dane, self.dane = self.dane, None
            if self.zle_haslo:
                print("Kamera odrzuciła hasło. Podłącz ją przez USB i uruchom ustaw_wifi.py.", file=sys.stderr)
                return False, None
            if dane is None:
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


def nazwa_koloru(odcien, nasycenie):
    # Różowy ma prawie ten sam odcień co czerwony, tylko jest bledszy.
    if nasycenie < 140 and (odcien >= 151 or odcien <= 3):
        return "rozowy"
    return next(nazwa for nazwa, koniec in NAZWY_KOLOROW if round(odcien) % 180 <= koniec)


def okragly(kontur):
    """Czy plama ma kształt balonu: bez wcięć i prawie okrągła."""
    otoczka = cv2.convexHull(kontur)
    pole_otoczki = cv2.contourArea(otoczka)
    okraglosc = 4 * math.pi * pole_otoczki / cv2.arcLength(otoczka, True) ** 2
    return cv2.contourArea(kontur) / pole_otoczki >= 0.88 and okraglosc >= 0.87  # koło ma 1, kwadrat 0.79


def odetnij_tlo(kontur, maska, nasycenie, jasnosc):
    """Balon sklejony z tłem w podobnym kolorze (np. z rośliną): zostawia jego najmocniejszy kolor.

    Zwraca (kontur, maska) największej pozostałej plamy albo None.
    """
    plama = np.zeros_like(maska)
    cv2.drawContours(plama, [kontur], -1, 1, -1)
    piksele = (plama & maska) > 0
    mocne = piksele & (nasycenie >= 0.7 * np.median(nasycenie[piksele])) & (jasnosc >= 0.6 * np.median(jasnosc[piksele]))
    bok = max(5, round(math.sqrt(cv2.contourArea(kontur)) / 8)) | 1  # odrywa cienkie połączenia
    mocne = cv2.morphologyEx(mocne.astype(np.uint8), cv2.MORPH_CLOSE, JADRO)
    mocne = cv2.morphologyEx(mocne, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (bok, bok)))
    kontury, _ = cv2.findContours(mocne, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return (max(kontury, key=cv2.contourArea), mocne) if kontury else None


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
            if cv2.contourArea(kontur) < min_pole:
                continue
            x, y, w, h = cv2.boundingRect(kontur)  # dalej liczymy tylko na tym wycinku
            wycinek = np.s_[y:y + h, x:x + w]
            kontur, kolorowe = kontur - (x, y), maska[wycinek]
            if not okragly(kontur):
                reszta = odetnij_tlo(kontur, kolorowe, nasycenie[wycinek], jasnosc[wycinek])
                if not reszta or cv2.contourArea(reszta[0]) < min_pole or not okragly(reszta[0]):
                    continue
                kontur, kolorowe = reszta
            pole = cv2.contourArea(kontur)
            wnetrze = np.zeros_like(kolorowe)
            cv2.drawContours(wnetrze, [kontur], -1, 1, -1)
            piksele = (wnetrze & kolorowe) > 0
            kat = odcien[wycinek][piksele].astype(float) * 2 * math.pi / 180
            sredni = math.atan2(np.sin(kat).mean(), np.cos(kat).mean()) * 180 / (2 * math.pi)
            nazwa = nazwa_koloru(sredni % 180, np.median(nasycenie[wycinek][piksele]))
            a, b, w, h = cv2.boundingRect(kontur)
            balony.append((pole, nazwa, (x + a, y + b, w, h)))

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


class Dziennik:
    """Dopisuje do pliku CSV jeden wiersz na każde pojawienie się obiektu przed kamerą."""
    NAGLOWEK = ["data", "godzina", "kamera", "typ", "kolor", "kat"]
    MIN_CZAS = 0.5  # s; krótsze mignięcia pomijamy
    MIN_KLATEK = 3
    PRZERWA = 3.0  # s; po tak długim zniknięciu obiekt liczy się jako nowy
    MAKS_SKOK = 20.0  # stopnie; dalej od ostatniego miejsca to już inny obiekt

    def __init__(self, plik):
        self.plik = Path(plik)
        self.slady = []
        self.licznik = 0  # wpisy od startu programu; po zmianie aplikacja wczytuje dziennik od nowa
        self.ostatni_czlowiek = None  # dla alarmu w aplikacji

    def dodaj(self, kamera, pomiary, teraz):
        """pomiary to lista trójek (typ, kolor, kąt) z jednej klatki."""
        self.slady = [s for s in self.slady if teraz - s["ostatnio"] <= self.PRZERWA]
        wolne = [s for s in self.slady if s["kamera"] == kamera]
        for typ, kolor, kat in pomiary:
            pasujace = [s for s in wolne if (s["typ"], s["kolor"]) == (typ, kolor)
                        and abs(s["kat"] - kat) <= self.MAKS_SKOK]
            if pasujace:
                slad = min(pasujace, key=lambda s: abs(s["kat"] - kat))
                wolne.remove(slad)
            else:
                slad = {"kamera": kamera, "typ": typ, "kolor": kolor, "od": teraz, "klatek": 0,
                        "kiedy": time.localtime(), "kat_na_start": kat, "zapisany": False}
                self.slady.append(slad)
            slad.update(kat=kat, ostatnio=teraz, klatek=slad["klatek"] + 1)
            if (not slad["zapisany"] and slad["klatek"] >= self.MIN_KLATEK
                    and teraz - slad["od"] >= self.MIN_CZAS):
                slad["zapisany"] = True
                self._zapisz(slad)

    def _zapisz(self, s):
        # Średnik i przecinek w liczbach, bo tak czyta je polski Excel.
        wiersz = [time.strftime("%Y-%m-%d", s["kiedy"]), time.strftime("%H:%M:%S", s["kiedy"]),
                  s["kamera"], s["typ"], s["kolor"] or "", f"{s['kat_na_start']:.1f}".replace(".", ",")]
        try:
            with self.plik.open("a", newline="", encoding="utf-8") as f:
                pisarz = csv.writer(f, delimiter=";")
                if f.tell() == 0:
                    pisarz.writerow(self.NAGLOWEK)
                pisarz.writerow(wiersz)
        except OSError as blad:
            print(f"Nie mogę zapisać dziennika: {blad}", file=sys.stderr)
        self.licznik += 1
        if s["typ"] == "czlowiek":
            self.ostatni_czlowiek = {"nr": time.time_ns() // 1_000_000, "kamera": s["kamera"], "godzina": wiersz[1]}

    def dzien(self, data):
        """Wpisy z jednego dnia i lista wszystkich dni, dla aplikacji."""
        wpisy, dni, dzisiaj = [], set(), time.strftime("%Y-%m-%d")
        if self.plik.exists():
            with self.plik.open(newline="", encoding="utf-8", errors="replace") as f:
                for w in csv.DictReader(f, delimiter=";"):
                    if not all(w.get(pole) for pole in ("data", "godzina", "kamera", "typ", "kat")):
                        continue  # wiersz popsuty przy ręcznej edycji
                    dni.add(w["data"])
                    if w["data"] == data:
                        wpisy.append({pole: w.get(pole) for pole in self.NAGLOWEK})
        return {"dzien": data, "dzisiaj": dzisiaj, "dni": sorted(dni | {dzisiaj, data}, reverse=True), "wpisy": wpisy}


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


def otworz(zrodlo, jakosc):
    """Zwraca parę (nazwa kamery, kamera) dla jednego źródła z --zrodlo."""
    if zrodlo == "usb":
        return "plytka", KameraUSB()
    if zrodlo.split(":")[0] == "wifi":
        return "plytka", KameraWiFi(zrodlo.partition(":")[2] or "kamera1.local", jakosc)
    if zrodlo in ("laptop", "0"):
        return "laptop", cv2.VideoCapture(0)
    return zrodlo, cv2.VideoCapture(int(zrodlo) if zrodlo.isdigit() else zrodlo)


class Stanowisko:
    """Jedna kamera razem ze wszystkim, co program o niej pamięta (tło, balony, ostatni obraz).

    Klatki czyta osobny wątek, żeby zacięcie jednej kamery nie zatrzymywało drugiej.
    """

    def __init__(self, nazwa, kamera, pole_widzenia, plik, jest_klatka, odwrocona=False):
        self.nazwa, self.kamera, self.pole_widzenia = nazwa, kamera, pole_widzenia
        self.odwrocona = odwrocona  # kamera zamontowana do góry nogami
        self.plik = plik  # z pliku wideo bierzemy każdą klatkę, z kamery tylko najnowszą
        self.jest_klatka = jest_klatka  # wspólne dla wszystkich kamer
        self.tlo = cv2.createBackgroundSubtractorMOG2(history=500, varThreshold=40, detectShadows=True)
        self.pewne_balony = PewneBalony()
        self.klatka = None  # najnowsza, jeszcze nieprzetworzona
        self.klatka_nr = 0
        self.ostatni_wpis = -math.inf
        self.dziala = True  # False = kamera już nie wróci
        self.brak_obrazu = False
        self.koniec = False
        self.czysty = self.podglad = None
        self.pomiary = []  # (typ, kolor, kąt)
        self.piony = []  # kąty w pionie, w tej samej kolejności
        self.watek = threading.Thread(target=self._czytaj, daemon=True)
        self.watek.start()

    def _czytaj(self):
        while not self.koniec:
            ok, obraz = self.kamera.read()
            if ok == self.brak_obrazu:  # piszemy tylko, gdy coś się zmieniło
                print(f"Kamera {self.nazwa}: {'obraz wrócił' if ok else 'brak obrazu'}.", file=sys.stderr)
            with self.jest_klatka:
                self.brak_obrazu = not ok
                if ok:
                    if self.plik:
                        self.jest_klatka.wait_for(lambda: self.klatka is None or self.koniec)
                    self.klatka = obraz
                elif not isinstance(self.kamera, KameraWiFi) or self.kamera.zle_haslo:
                    self.dziala = False  # tylko WiFi samo łączy się ponownie
                self.jest_klatka.notify_all()
            if not self.dziala:
                return

    def wez_klatke(self):
        with self.jest_klatka:
            obraz, self.klatka = self.klatka, None
            self.jest_klatka.notify_all()
        if obraz is not None and obraz.shape[1] > MAKS_SZEROKOSC:
            wys = round(obraz.shape[0] * MAKS_SZEROKOSC / obraz.shape[1])
            obraz = cv2.resize(obraz, (MAKS_SZEROKOSC, wys), interpolation=cv2.INTER_AREA)
        if obraz is not None and self.odwrocona:
            obraz = cv2.rotate(obraz, cv2.ROTATE_180)
        return obraz

    def przetworz(self, obraz, model, a, teraz, dziennik, monitoring, oznaczany=None):
        """Rozpoznaje obiekty w klatce, wypisuje pomiary i rysuje podgląd.

        Przy wyłączonym monitoringu tylko pokazuje obraz i dalej uczy się tła.
        oznaczany to kolor balonów, które mają dostać celownik, albo None.
        """
        self.klatka_nr += 1
        wys, szer = obraz.shape[:2]
        hsv = cv2.cvtColor(obraz, cv2.COLOR_BGR2HSV)

        ruch = self.tlo.apply(cv2.GaussianBlur(obraz, (5, 5), 0))
        uczy_sie = self.klatka_nr <= KLATKI_NA_START
        obiekty = []
        if monitoring:
            ludzie = znajdz_ludzi(model, obraz, a.pewnosc)
            min_pole = a.min_pole / 100 * wys * szer
            balony, niepewne = self.pewne_balony.sprawdz(znajdz_balony(hsv, min_pole))
            obiekty = rozpoznaj(ludzie, balony, niepewne, None if uczy_sie else ruch, min_pole)
        pomiary = [(typ, kolor, round(kat_z_piksela(x + w / 2, szer, self.pole_widzenia), 1))
                   for typ, kolor, (x, y, w, h) in obiekty]
        self.pomiary = pomiary
        self.piony = [round(pion_z_piksela(x + w / 2, y + h / 2, szer, wys, self.pole_widzenia), 1)
                      for _, _, (x, y, w, h) in obiekty]
        zapisuj = monitoring and not uczy_sie

        if zapisuj:
            dziennik.dodaj(self.nazwa, pomiary, teraz)

        # Jedna linia na obiekt; gdy pusto, jedna linia z "wykryto": false.
        if zapisuj and teraz - self.ostatni_wpis >= a.co_ile:
            self.ostatni_wpis = teraz
            for typ, kolor, kat in pomiary or [(None, None, None)]:
                print(json.dumps({"t_ms": int(teraz * 1000), "zrodlo": "kamera", "kamera": self.nazwa,
                                  "typ": typ, "kolor": kolor, "kat": kat, "wykryto": typ is not None}),
                      flush=True)

        if not a.aplikacja and a.bez_okna:
            return
        self.czysty = obraz.copy()  # bez ramek, do zapisu zdjęcia
        cv2.line(obraz, (szer // 2, 0), (szer // 2, wys), (120, 120, 120), 1)
        for (typ, kolor, (x, y, w, h)), (_, _, kat) in zip(obiekty, pomiary):
            if kolor and kolor == oznaczany:
                continue  # zamiast ramki dostanie celownik
            cv2.rectangle(obraz, (x, y), (x + w, y + h), KOLORY[typ], 2)
            podpis = f"{typ} {kolor}" if kolor else typ
            cv2.putText(obraz, f"{podpis} {kat:+.1f} st.", (x, max(20, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7 * wys / 480, KOLORY[typ], 2)
        if oznaczany and monitoring:
            obraz = oznacz(obraz, self.czysty, [(r, f"balon {kolor} {kat:+.1f} st.") for (_, kolor, r), (_, _, kat)
                                                in zip(obiekty, pomiary) if kolor == oznaczany])
        self.napis = ("monitoring wylaczony" if not monitoring else
                      "ucze sie tla, nie wchodz w kadr" if uczy_sie else f"obiekty: {len(obiekty)}")
        self.podglad = obraz

    def panel(self, wysokosc=None):
        """Podgląd z napisami, przeskalowany do podanej wysokości."""
        if self.podglad is None:
            obraz, napis = np.zeros((480, 640, 3), np.uint8), "czekam na obraz"
        else:
            obraz, napis = self.podglad, self.napis
        szer = round(obraz.shape[1] * wysokosc / obraz.shape[0]) if wysokosc else obraz.shape[1]
        obraz = cv2.resize(obraz, (szer, wysokosc or obraz.shape[0]))
        kolor = (0, 255, 0)
        if self.brak_obrazu:
            napis, kolor = "BRAK OBRAZU", (0, 0, 255)
        cv2.putText(obraz, f"{self.nazwa}: {napis}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, kolor, 2)
        if isinstance(self.kamera, KameraWiFi) and not self.brak_obrazu:
            cv2.putText(obraz, self.kamera.opis(), (10, obraz.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, kolor, 2)
        return obraz

    def stan(self):
        """To, co aplikacja pokazuje pod obrazem."""
        return {"nazwa": self.nazwa, "brak_obrazu": self.brak_obrazu, "uczy_sie": self.klatka_nr <= KLATKI_NA_START,
                "obiekty": [] if self.brak_obrazu else
                [{"typ": typ, "kolor": kolor, "kat": kat} for typ, kolor, kat in self.pomiary]}

    def zamknij(self):
        with self.jest_klatka:
            self.koniec = True
            self.jest_klatka.notify_all()
        self.watek.join(timeout=2)  # nie zamykamy kamery w trakcie czytania
        self.kamera.release()


def oznacz(obraz, czysty, balony):
    """Przygasza obraz i stawia celownik na podanych balonach (prostokąt, podpis)."""
    wynik = cv2.convertScaleAbs(obraz, alpha=0.35)
    maska = np.zeros(obraz.shape[:2], np.uint8)
    kola = [((x + w // 2, y + h // 2), max(w, h) // 2 + 6, podpis) for (x, y, w, h), podpis in balony]
    for srodek, promien, _ in kola:
        cv2.circle(maska, srodek, promien, 255, -1)
    cv2.copyTo(czysty, maska, wynik)
    skala = obraz.shape[0] / 480
    grubosc = max(2, round(2 * skala))
    for (sx, sy), promien, podpis in kola:
        cv2.circle(wynik, (sx, sy), promien, (255, 255, 255), grubosc)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cv2.line(wynik, (sx + dx * promien * 3 // 4, sy + dy * promien * 3 // 4),
                     (sx + dx * promien * 5 // 4, sy + dy * promien * 5 // 4), (255, 255, 255), grubosc)
        (szer, wys), _ = cv2.getTextSize(podpis, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * skala, grubosc)
        x = max(0, min(sx - szer // 2, obraz.shape[1] - szer))
        y = sy - promien * 5 // 4 - round(8 * skala)
        if y < wys:  # balon przy górnej krawędzi: podpis pod spodem
            y = sy + promien * 5 // 4 + wys + round(8 * skala)
        cv2.putText(wynik, podpis, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * skala, (255, 255, 255), grubosc)
    return wynik


def zapisz_zdjecia(stanowiska):
    """Zapisuje ostatni obraz z każdej kamery. Zwraca nazwy plików."""
    ZDJECIA.mkdir(exist_ok=True)
    pliki = []
    for s in stanowiska:
        if s.czysty is not None:
            plik = ZDJECIA / f"{time.strftime('%Y%m%d_%H%M%S')}_{Path(s.nazwa).stem}.png"
            if cv2.imwrite(str(plik), s.czysty):
                pliki.append(plik.name)
                print(f"Zapisano {plik}", file=sys.stderr)
    return pliki


def main():
    p = argparse.ArgumentParser(description="Wykrywanie obiektu kamerą")
    p.add_argument("--zrodlo", nargs="+", default=["laptop"],
                   help="jedna lub kilka kamer: laptop, usb, wifi, wifi:ADRES_IP, numer kamery, "
                        "adres strumienia albo plik wideo")
    p.add_argument("--pole-widzenia", type=float, nargs="+", default=[70.0],
                   help="poziomy kąt widzenia w stopniach: jeden dla wszystkich kamer albo po kolei dla każdej")
    p.add_argument("--min-pole", type=float, default=0.5,
                   help="najmniejszy obiekt, w procentach obrazu")
    p.add_argument("--pewnosc", type=float, default=0.5,
                   help="od jakiej pewności (0-1) uznać, że to człowiek")
    p.add_argument("--model", default="yolo11n.pt", help="model YOLO (pobierze się za pierwszym razem)")
    p.add_argument("--co-ile", type=float, default=0.2, help="co ile sekund wypisać pomiar")
    p.add_argument("--bez-okna", action="store_true", help="tylko dane, bez podglądu")
    p.add_argument("--jakosc", type=int, default=20,
                   help="kompresja obrazu przez WiFi, 8-40: więcej = szybciej, ale gorszy obraz")
    p.add_argument("--aplikacja", "--strona", action="store_true",
                   help="aplikacja w przeglądarce, dostępna w sieci domowej")
    p.add_argument("--port", type=int, default=8000, help="port aplikacji")
    p.add_argument("--radar", metavar="PORT_USB", help="port radaru do pokazania w aplikacji, np. /dev/cu.usbserial-10")
    p.add_argument("--strzalka", metavar="ADRES",
                   help="strzałka na serwach: wifi, wifi:ADRES_IP, usb albo port USB; wymaga --aplikacja")
    p.add_argument("--strzalka-kamera", default="plytka", help="kamera, przy której stoi strzałka: plytka albo laptop")
    p.add_argument("--obroc-plytke", action="store_true",
                   help="obróć obraz z płytki o 180 stopni; potrzebne w obudowie, gdzie kabel kamery idzie od dołu")
    p.add_argument("--dziennik", default=DZIENNIK, help="plik CSV, do którego dopisywać wykrycia")
    a = p.parse_args()
    pola = a.pole_widzenia * len(a.zrodlo) if len(a.pole_widzenia) == 1 else a.pole_widzenia
    if len(pola) != len(a.zrodlo):
        p.error("--pole-widzenia: podaj jedną liczbę albo tyle, ile jest kamer")

    if a.strzalka and not a.aplikacja:
        p.error("--strzalka działa tylko razem z --aplikacja, bo tam wybiera się kolor")
    if a.strzalka == "usb":
        a.strzalka = port_strzalki()

    model = YOLO(a.model)
    jest_klatka = threading.Condition()
    stanowiska = []
    for zrodlo, pole in zip(a.zrodlo, pola):
        nazwa, kamera = otworz(zrodlo, a.jakosc)
        if kamera.isOpened():
            stanowiska.append(Stanowisko(nazwa, kamera, pole, Path(zrodlo).is_file(), jest_klatka,
                                         a.obroc_plytke and nazwa == "plytka"))
        else:
            kamera.release()
            print(f"Nie mogę otworzyć kamery {zrodlo}, pomijam ją.", file=sys.stderr)
    if not stanowiska:
        sys.exit("Nie działa żadna kamera. Sprawdź --zrodlo i zgodę na kamerę w systemie.")

    wysokosc = WYSOKOSC_PANELU if len(stanowiska) > 1 else None
    dziennik = Dziennik(a.dziennik)
    strzalka = Strzalka(a.strzalka, haslo_kamery(), a.strzalka_kamera) if a.strzalka else None
    if strzalka and a.strzalka_kamera not in [s.nazwa for s in stanowiska]:
        print(f"Strzałka stoi przy kamerze {a.strzalka_kamera}, a ta kamera nie działa.", file=sys.stderr)
    aplikacja = None
    if a.aplikacja:
        try:
            aplikacja = Aplikacja(a.port, haslo_kamery(), stanowiska, dziennik, Radar(a.radar),
                                  lambda: zapisz_zdjecia(stanowiska), {nazwa for nazwa, _ in NAZWY_KOLOROW}, strzalka)
        except OSError as blad:
            sys.exit(f"Nie mogę uruchomić aplikacji na porcie {a.port} ({blad}). "
                     "Może program już działa w innym terminalu?")
        webbrowser.open(aplikacja.adres)
    if not a.bez_okna:
        cv2.namedWindow(OKNO)

    pokazany_brak = [None] * len(stanowiska)
    start = time.monotonic()
    try:
        while True:
            with jest_klatka:  # limit czasu, żeby klawisze działały też bez obrazu
                jest_klatka.wait_for(lambda: any(s.klatka is not None for s in stanowiska), 0.1)
            if not any(s.dziala or s.klatka is not None for s in stanowiska):
                print("Żadna kamera nie daje obrazu - koniec.", file=sys.stderr)
                break
            monitoring = aplikacja is None or aplikacja.monitoring
            oznaczany = aplikacja.oznaczany if aplikacja else None
            for nr, s in enumerate(stanowiska):
                obraz = s.wez_klatke()
                if obraz is not None:
                    s.przetworz(obraz, model, a, time.monotonic() - start, dziennik, monitoring, oznaczany)
                if aplikacja and (obraz is not None or s.brak_obrazu != pokazany_brak[nr]):
                    pokazany_brak[nr] = s.brak_obrazu
                    aplikacja.pokaz(nr, s.panel())

            if strzalka:
                strzalka.aktualizuj(stanowiska, oznaczany, monitoring)

            if not a.bez_okna:
                cv2.imshow(OKNO, np.hstack([s.panel(wysokosc) for s in stanowiska]))
                klawisz = cv2.waitKey(1) & 0xFF
                if klawisz == ord("q"):
                    break
                if klawisz == ord("s"):
                    zapisz_zdjecia(stanowiska)
    except KeyboardInterrupt:
        pass
    finally:
        for s in stanowiska:
            s.zamknij()
        if not a.bez_okna:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
