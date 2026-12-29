"""Strzałka na dwóch serwach (poziom i pion): obraca się w stronę balonu wybranego koloru.

Używa jej kamera.py z opcją --strzalka. Strzałka stoi tuż przy kamerze i jest skierowana tak samo jak ona,
więc kąty balonu na obrazie są też kątami dla strzałki. Pion: 0 = poziomo, plus = w górę.
"""
import collections
import http.client
import json
import math
import socket
import sys
import threading
import time
from pathlib import Path

import numpy as np
import serial
from serial.tools import list_ports

USTAWIENIA = Path(__file__).parent / "ustawienia_strzalki.json"  # poza GitHubem
MAKS_KAT = 80  # te trzy tak samo jak w strzalka_esp32.ino
MIN_PION, MAKS_PION = -25, 60


def czy_strzalka(port):
    """Pyta płytkę, czy ma program strzałki. Kamera na to pytanie nie odpowiada."""
    try:
        with serial.Serial(port, 115200, timeout=0.5, write_timeout=1) as usb:
            for _ in range(6):  # niektóre płytki restartują się po otwarciu portu
                usb.write(b"n")
                if b"STRZALKA" in usb.readline():
                    return True
    except serial.SerialException:
        pass  # port zajęty przez inny program
    return False


def port_strzalki():
    """Port podłączonej płytki z programem strzałki."""
    for p in list_ports.comports():
        if p.vid in (0x303A, 0x10C4, 0x1A86) and czy_strzalka(p.device):  # układy USB używane w ESP32
            return p.device
    sys.exit("Nie widzę płytki strzałki. Sprawdź kabel USB i czy nie używa jej inny program.")


class Kalibracja:
    """Strzałka staje kolejno w kilku pozycjach, a człowiek trzyma balon tam, gdzie ona pokazuje.

    Z kątów balonu na obrazie wychodzi wzór: kąt serwa = skala * kąt z kamery + środek, osobno dla poziomu i pionu.
    """
    POZYCJE = ((0, 0), (-20, -10), (20, 10))  # kąty serw: poziom, pion
    CZAS_NA_DOJSCIE = 4.0  # s po ruchu strzałki, zanim zaczniemy mierzyć
    NIERUCHOMO = 3.0  # s
    DRGANIE = 3.5  # stopnie; tyle balon może się ruszać podczas pomiaru
    MIN_ZMIANA = 7.0  # stopnie; bliżej poprzedniego miejsca = balon jeszcze nie przeniesiony
    LIMIT = 60.0  # s na jedną pozycję
    MAKS_BLAD = 1.5  # stopnie; balon trzymany raz o ok. 7 stopni obok daje już więcej
    MIN_PION = 7.0  # stopnie; gdy balon był na mniej różnych wysokościach, pion zostaje bez zmian (np. jedno serwo)

    def __init__(self, teraz):
        self.zmierzone = []  # (poziom, pion)
        self.probki = collections.deque()  # (czas, poziom, pion)
        self.od = teraz

    def pozycja(self):
        return self.POZYCJE[len(self.zmierzone)]

    def krok(self, katy, teraz):
        """Zwraca (komunikat, wynik). Wynik to None, dopóki trwa, potem ((skala, środek), pion) albo "blad".

        katy to lista par (poziom, pion). Pion w wyniku to (skala, środek) albo None = bez zmian."""
        nr = f"Kalibracja {len(self.zmierzone) + 1} z {len(self.POZYCJE)}"
        if teraz - self.od > self.LIMIT:
            return "Kalibracja przerwana: przez minutę nie było nieruchomego balonu", "blad"
        if len(katy) != 1:
            self.probki.clear()
            return f"{nr}: " + ("widzę kilka balonów, zostaw jeden" if katy else
                                "trzymaj balon tam, gdzie pokazuje strzałka"), None
        kat, pion = katy[0]
        if teraz - self.od < self.CZAS_NA_DOJSCIE or any(abs(kat - z) < self.MIN_ZMIANA for z, _ in self.zmierzone):
            self.probki.clear()
            return f"{nr}: przenieś balon tam, gdzie pokazuje strzałka", None
        self.probki.append((teraz, kat, pion))
        while any(max(os) - min(os) > self.DRGANIE for os in list(zip(*self.probki))[1:]):
            self.probki.popleft()
        if teraz - self.probki[0][0] < self.NIERUCHOMO:
            return f"{nr}: trzymaj nieruchomo", None
        self.zmierzone.append(tuple(float(np.median(os)) for os in list(zip(*self.probki))[1:]))
        self.probki.clear()
        self.od = teraz
        if len(self.zmierzone) < len(self.POZYCJE):
            return f"{nr}: zapisane", None
        return self._wynik()

    def _wynik(self):
        poziom, blad = self._dopasuj(0)
        piony = [p for _, p in self.zmierzone]
        pion = None
        if max(piony) - min(piony) >= self.MIN_PION:
            pion, blad_pionu = self._dopasuj(1)
            blad = max(blad, blad_pionu)
        if blad > self.MAKS_BLAD:
            return "Kalibracja nieudana: pozycje balonu do siebie nie pasują. Spróbuj jeszcze raz", "blad"
        return (f"Kalibracja gotowa, błąd do {blad:.1f}°".replace(".", ",")
                + ("" if pion else ". Pion bez zmian, bo balon był cały czas na podobnej wysokości")), (poziom, pion)

    def _dopasuj(self, os):
        """Zwraca ((skala, środek), największy błąd) dla jednej osi: 0 = poziom, 1 = pion."""
        zmierzone, pozycje = [z[os] for z in self.zmierzone], [p[os] for p in self.POZYCJE]
        skala, srodek = np.polyfit(zmierzone, pozycje, 1)
        blad = max(abs(skala * z + srodek - p) for z, p in zip(zmierzone, pozycje))
        return (float(skala), float(srodek)), blad if 0.6 < abs(skala) < 1.6 else math.inf


class Strzalka:
    MARTWA_STREFA = 1.5  # stopnie; mniejszych zmian nie pokazujemy, żeby strzałka nie drgała
    POWROT = 3.0  # s bez balonu, po których strzałka wraca na środek
    CZAS_TESTU = 4.0  # s

    def __init__(self, adres, haslo, nazwa_kamery, plik=USTAWIENIA):
        self.adres, self.haslo, self.nazwa_kamery, self.plik = adres, haslo, nazwa_kamery, plik
        self.srodek, self.skala = 0.0, 1.0  # kąt serwa = skala * kąt z kamery + środek
        self.srodek_pion, self.skala_pion = 0.0, 1.0
        self.kalibracja = None
        self.komunikat = ""  # wynik ostatniej kalibracji
        self.zamek = threading.Lock()  # przyciski przychodzą z innego wątku niż obraz
        self.cel = self.cel_pion = 0.0  # kąty widziane z kamery
        self.napis = ""
        self.balon_od = -math.inf  # kiedy ostatnio było widać balon
        self.test_do = -math.inf
        self.blad = "łączę się"
        self.ostatnia_odpowiedz = -math.inf
        try:
            d = json.loads(self.plik.read_text())
            self.srodek = float(d["srodek"])
            self.skala = float(d["skala"]) if "skala" in d else -1.0 if d["odwroc"] else 1.0  # starszy zapis
            self.srodek_pion, self.skala_pion = float(d.get("srodek_pion", 0)), float(d.get("skala_pion", 1))
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as blad:
            print(f"Nie mogę wczytać ustawień strzałki: {blad}", file=sys.stderr)
        threading.Thread(target=self._wysylaj, daemon=True).start()

    # --- wybór kąta; wołane w każdym obiegu głównej pętli ---

    def aktualizuj(self, stanowiska, kolor, monitoring):
        teraz = time.monotonic()
        if teraz < self.test_do:
            self.napis = "Test"
            return
        balony = [(k, (kat, pion)) for s in stanowiska if s.nazwa == self.nazwa_kamery and not s.brak_obrazu
                  for (typ, k, kat), pion in zip(s.pomiary, s.piony) if typ == "balon"]
        with self.zamek:
            if self.kalibracja:
                katy = [para for k, para in balony if kolor in (None, k)] if monitoring else []
                self.napis, wynik = self.kalibracja.krok(katy, teraz)
                if wynik:
                    self.kalibracja, self.komunikat = None, self.napis
                    self.cel = self.cel_pion = 0.0
                    if wynik != "blad":
                        (self.skala, self.srodek), pion = wynik
                        if pion:
                            self.skala_pion, self.srodek_pion = pion
                        self._zapisz()
                return
        katy = [para for k, para in balony if k == kolor]
        if monitoring and kolor and katy:
            # przy kilku balonach trzyma się najbliższego
            kat, pion = min(katy, key=lambda k: math.hypot(k[0] - self.cel, k[1] - self.cel_pion))
            self.balon_od = teraz
            if abs(kat - self.cel) > self.MARTWA_STREFA:
                self.cel = kat
            if abs(pion - self.cel_pion) > self.MARTWA_STREFA:
                self.cel_pion = pion
            self.napis = "Pokazuje balon"
            return
        if teraz - self.balon_od > self.POWROT:
            self.cel = self.cel_pion = 0.0
        self.napis = ("Monitoring wyłączony" if not monitoring else
                      "Nie widzę balonu w tym kolorze" if kolor else "Wybierz kolor w polu „Oznaczaj balony”")

    def katy_serw(self):
        """Zwraca (poziom, pion)."""
        kalibracja = self.kalibracja
        kat, pion = kalibracja.pozycja() if kalibracja else (self.skala * self.cel + self.srodek,
                                                             self.skala_pion * self.cel_pion + self.srodek_pion)
        return max(-MAKS_KAT, min(MAKS_KAT, kat)), max(MIN_PION, min(MAKS_PION, pion))

    # --- łączność w osobnym wątku, żeby nie zatrzymywała kamer ---

    def _wysylaj(self):
        while True:
            try:
                if self.adres.split(":")[0] == "wifi":
                    self._wifi(self.adres.partition(":")[2] or "strzalka1.local")
                else:
                    self._usb()
            except (OSError, serial.SerialException, http.client.HTTPException) as blad:
                self.blad = str(blad)
            time.sleep(1)

    def _powtarzaj(self, wyslij):
        """Wysyła kąty po każdej zmianie, a bez zmian co sekundę, żeby wykryć zerwane połączenie."""
        wyslane, kiedy = None, -math.inf
        while True:
            katy = tuple(round(k, 1) for k in self.katy_serw())
            if katy != wyslane or time.monotonic() - kiedy > 1:
                wyslij(*katy)
                wyslane, kiedy = katy, time.monotonic()
                self.ostatnia_odpowiedz = kiedy
            time.sleep(0.05)

    def _wifi(self, host):
        ip = socket.gethostbyname(host)

        def wyslij(kat, pion):
            polaczenie = http.client.HTTPConnection(ip, 80, timeout=3)
            try:
                polaczenie.request("POST", f"/kat?k={kat}&p={pion}", headers={"X-Haslo": self.haslo})
                status = polaczenie.getresponse().status
            finally:
                polaczenie.close()
            if status == 403:
                raise OSError("złe hasło, uruchom ustaw_wifi.py --strzalka")
            if status != 200:
                raise OSError(f"płytka odpowiedziała kodem {status}")
        self._powtarzaj(wyslij)

    def _usb(self):
        with serial.Serial(self.adres, 115200, timeout=1, write_timeout=1) as port:
            time.sleep(2)  # otwarcie portu może zrestartować płytkę

            def wyslij(kat, pion):
                port.reset_input_buffer()
                port.write(f"A{kat} {pion}\n".encode())
                if not port.readline().startswith(b"OK"):
                    raise OSError("płytka nie odpowiada, sprawdź, czy ma wgrany program strzałki")
            self._powtarzaj(wyslij)

    # --- aplikacja ---

    def polecenie(self, nazwa, wartosc="0"):
        """Przyciski ustawiania. ValueError oznacza złe polecenie."""
        with self.zamek:
            self._polecenie(nazwa, wartosc)

    def _polecenie(self, nazwa, wartosc):
        self.kalibracja, self.komunikat = None, ""  # każdy przycisk przerywa kalibrację
        if nazwa == "przerwij":
            return
        if nazwa == "kalibruj":
            self.test_do = -math.inf
            self.kalibracja = Kalibracja(time.monotonic())
            return
        if nazwa in ("test", "test-pion"):
            kat = float(wartosc)
            if not abs(kat) <= MAKS_KAT:
                raise ValueError(wartosc)
            self.cel, self.cel_pion = (kat, 0.0) if nazwa == "test" else (0.0, kat)
            self.test_do = time.monotonic() + self.CZAS_TESTU
            return
        if nazwa in ("srodek", "srodek-pion"):
            krok = float(wartosc)
            if not abs(krok) <= 10:
                raise ValueError(wartosc)
            if nazwa == "srodek":
                self.srodek = max(-40.0, min(40.0, self.srodek + krok))
            else:
                self.srodek_pion = max(-20.0, min(20.0, self.srodek_pion + krok))
        elif nazwa == "odwroc":
            self.skala = -self.skala
        elif nazwa == "odwroc-pion":
            self.skala_pion = -self.skala_pion
        else:
            raise ValueError(nazwa)
        self._zapisz()

    def _zapisz(self):
        self.plik.write_text(json.dumps({
            "srodek": round(self.srodek, 2), "skala": round(self.skala, 3),
            "srodek_pion": round(self.srodek_pion, 2), "skala_pion": round(self.skala_pion, 3)}))

    def stan(self):
        polaczona = time.monotonic() - self.ostatnia_odpowiedz < 5
        return {"kamera": self.nazwa_kamery, "polaczona": polaczona, "blad": "" if polaczona else self.blad,
                "napis": self.napis, "kat": round(self.cel, 1), "srodek": round(self.srodek, 1), "skala": round(self.skala, 2),
                "pion": round(self.cel_pion, 1), "srodek_pion": round(self.srodek_pion, 1), "skala_pion": round(self.skala_pion, 2),
                "kalibruje": self.kalibracja is not None, "komunikat": self.komunikat}
