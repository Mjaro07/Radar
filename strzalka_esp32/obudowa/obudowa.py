"""Obudowa strzałki na dwóch serwach MG90S: tworzy pliki STL do druku 3D.

W pudełku stoi nieruchomo kamera XIAO ESP32S3 Sense i leży płytka ESP32. Na pokrywie obraca się głowica
(poziom), a na niej strzałka (pion). Wymiary w mm. Po zmianie liczb uruchom:

    .venv/bin/pip install manifold3d trimesh
    .venv/bin/python strzalka_esp32/obudowa/obudowa.py

Osie: X = w prawo, Y = do przodu (tam patrzy kamera), Z = w górę. Z = 0 to wierzch pokrywy.
"""
import math
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

# --- ZMIERZONE CZĘŚCI (litery z co_zmierzyc.png) ------------------------------------------------

# Serwo MG90S
SERWO_DL = 23.0  # E, korpus bez uszu
SERWO_SZER = 12.0  # F
SERWO_USZY = 32.0  # G, długość razem z uszami
SERWO_OTWORY = 28.0  # H, między środkami otworów w uszach
SERWO_DO_USZU = 19.0  # J, od spodu korpusu do spodu uszu
SERWO_UCHO = 4.0  # K, grubość uszu
SERWO_WYS = 33.0  # L, od spodu korpusu do czubka osi
SERWO_OS = 7.0  # I, od środka osi do bliższego końca korpusu

# Jednostronne ramię serwa
RAMIE_DL = 22.0  # A, całkowita długość
RAMIE_PIASTA = 7.0  # B, szerokość przy osi
RAMIE_KONIEC = 4.0  # C, szerokość na końcu
RAMIE_GR = 3.0  # D

# Kamera XIAO ESP32S3 Sense, z modelu 3D firmy Seeed (tylko piny zmierzone)
XIAO_PINY = 10.5  # R, ile piny wystają z tyłu
XIAO_SZER = 17.8
XIAO_DL = 21.0
XIAO_DO_MODULU = 12.2  # od spodu płytki do wierzchu kwadratowej części kamery
XIAO_OBIEKTYW = 3.55  # od środka obiektywu do krawędzi z USB
XIAO_BOK = 0.64  # środek płytki jest tyle w prawo od obiektywu (USB w dół, patrząc od tyłu)
OBIEKTYW_SR = 6.4

# Płytka ESP32
ESP_DL, ESP_SZER = 54.0, 29.0  # M, N
ESP_USB = 11.0  # P, od czubków pinów do środka gniazda USB
ESP_WTYCZKI = 13.0  # o tyle wyżej stoi płytka, gdy na pinach są wtyczki z kablami

# Strzałka: wsuwa się od przodu, z tyłu się zwęża. Przed oś może wystawać najwyżej 50 mm.
STRZALKA_SR = 6.0
STRZALKA_PROSTA = 10.0  # tak głęboko wchodzi prosta część
WYJSCIE_SR = 3.0  # otwór z tyłu, mniejszy od strzałki, żeby miała się o co oprzeć

# --- LUZY I PUDEŁKO ----------------------------------------------------------------------------

LUZ = 0.4  # na całą szerokość otworu; większy, jeśli drukarka robi ciasne otwory
SCIANA = 2.4
WNETRZE_X, WNETRZE_Y, WNETRZE_Z = 77.0, 58.0, 54.0
POKRYWA = 4.0
PODKLADKA = 1.0  # zgrubienie pod uszami serwa, żeby wkręt nie wyszedł na wierzch
WKRET_M3, OTWOR_M3 = 2.7, 3.4  # otwór pod gwint i przelotowy
WKRET_SERWA = 1.6
USB_LUZ_DOL = 30.0  # miejsce na wtyczkę pod płytką kamery

ZWEZENIE = 4.0  # na takiej długości otwór w uchwycie zwęża się do WYJSCIE_SR
DUZO = 200.0


def blok(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def walec(sr, z0, z1, x=0.0, y=0.0, sr2=None):
    return Manifold.cylinder(z1 - z0, sr / 2, (sr if sr2 is None else sr2) / 2, 64).translate((x, y, z0))


def slupek(x, y, z0, z1, r):
    return blok(x - r, x + r, y - r, y + r, z0, z1)


def zaokraglony(dl, szer, r, z0, z1):
    p = CrossSection.square((dl - 2 * r, szer - 2 * r), True).offset(r, quality=64)
    return p.extrude(z1 - z0).translate((0, 0, z0))


# Serwo ma oś w (0, 0), korpus w stronę +X. Wierzch uszu leży na z = 0, oś celuje w górę.
KORPUS_X0, KORPUS_X1 = -SERWO_OS, SERWO_DL - SERWO_OS
USZY_SRODEK = (KORPUS_X0 + KORPUS_X1) / 2
CZUBEK = SERWO_WYS - SERWO_DO_USZU - SERWO_UCHO  # od wierzchu uszu do czubka osi
GR_MOCOWANIA = POKRYWA + PODKLADKA


def serwo():
    """Uproszczone serwo, tylko do podglądu i sprawdzania kolizji."""
    b = SERWO_SZER / 2
    dol = -SERWO_UCHO - SERWO_DO_USZU
    return (blok(KORPUS_X0, KORPUS_X1, -b, b, dol, 4.0)
            + blok(USZY_SRODEK - SERWO_USZY / 2, USZY_SRODEK + SERWO_USZY / 2, -b, b, -SERWO_UCHO, 0)
            + walec(11.8, 0, 5.5) + walec(4.8, 0, CZUBEK))


def otwory_serwa():
    """Wycięcie na korpus i dwa ślepe otwory na wkręty; serwo wkłada się od strony -Z."""
    b = (SERWO_SZER + LUZ) / 2
    w = blok(KORPUS_X0 - LUZ / 2, KORPUS_X1 + LUZ / 2, -b, b, -1, GR_MOCOWANIA + 1)
    for s in (-1, 1):
        w += walec(WKRET_SERWA, -1, GR_MOCOWANIA - 0.6, USZY_SRODEK + s * SERWO_OTWORY / 2)
    return w


def gniazdo_ramienia(gr):
    """Kieszeń na ramię serwa skierowane w +X, otwarta w dół, i otwór na śrubokręt."""
    koniec = RAMIE_DL - RAMIE_PIASTA / 2 - RAMIE_KONIEC / 2
    glebokosc = RAMIE_GR + 0.2
    ksztalt = Manifold.batch_hull([walec(RAMIE_PIASTA + LUZ, -1, glebokosc),
                                   walec(RAMIE_KONIEC + LUZ, -1, glebokosc, koniec)])
    return ksztalt + walec(5.6, -1, gr + 1)


# --- CZĘŚCI, każda od razu na swoim miejscu ----------------------------------------------------

SPOD = -POKRYWA - WNETRZE_Z  # wierzch dna
PRZOD = WNETRZE_Y / 2  # wewnętrzna strona przedniej ściany
OBIEKTYW_Z = SPOD + USB_LUZ_DOL + XIAO_OBIEKTYW
TYL_XIAO = PRZOD - XIAO_DO_MODULU
PIANKA = 1.0
FILAR_Y = TYL_XIAO - PIANKA - XIAO_PINY  # koniec filarów; docisk omija piny
FILAR_X = [XIAO_BOK + s * (XIAO_SZER / 2 + 0.4 + 4) for s in (-1, 1)]
FILAR_Z = SPOD + USB_LUZ_DOL + 9.0
WKRETY = [(sx * (WNETRZE_X / 2 - 3.6), sy * (WNETRZE_Y / 2 - 3.6)) for sx in (-1, 1) for sy in (-1, 1)]
SRODEK_ESP = -WNETRZE_Y / 2 + 2 + ESP_SZER / 2  # 2 mm od tylnej ściany, na opaski
DOCISK_GR = 3.0
OS_Y = FILAR_Y - DOCISK_GR - 3.2 - SERWO_SZER / 2  # oś obrotu głowicy; 3,2 na łby śrub docisku


def pudelko():
    x, y = WNETRZE_X / 2, WNETRZE_Y / 2
    p = zaokraglony(WNETRZE_X + 2 * SCIANA, WNETRZE_Y + 2 * SCIANA, 5, SPOD - SCIANA, -POKRYWA)
    p -= zaokraglony(WNETRZE_X, WNETRZE_Y, 2.6, SPOD, 1)
    obrys = zaokraglony(WNETRZE_X + 2, WNETRZE_Y + 2, 3.6, SPOD, -POKRYWA)
    for wx, wy in WKRETY:  # słupki tylko u góry, żeby nie przeszkadzały płytce
        gora = slupek(wx, wy, -POKRYWA - 13, -POKRYWA, 4.2)
        rog = slupek(math.copysign(x, wx), math.copysign(y, wy), -POKRYWA - 24, -POKRYWA - 23, 0.4)
        p += Manifold.batch_hull([gora, rog]) ^ obrys
        p -= walec(WKRET_M3, -POKRYWA - 11, 0, wx, wy)

    # Kamera: dwa filary po bokach płytki, z półkami, na których stoi (między nimi wchodzi wtyczka USB).
    dol = SPOD + USB_LUZ_DOL - 0.3
    for s, fx in zip((-1, 1), FILAR_X):
        p += blok(fx - 4, fx + 4, FILAR_Y, PRZOD + 0.5, dol - 2, dol + XIAO_DL + 0.6)
        p += Manifold.batch_hull([blok(fx - 4, fx + 4, PRZOD - 0.1, PRZOD + 0.5, dol - (PRZOD - FILAR_Y), dol),  # skos pod filarem
                                  blok(fx - 4, fx + 4, FILAR_Y, PRZOD + 0.5, dol - 2, dol)])
        krawedz = XIAO_BOK + s * XIAO_SZER / 2
        p += blok(min(krawedz - s * 1.8, fx), max(krawedz - s * 1.8, fx), TYL_XIAO, TYL_XIAO + 5, dol - 2, dol)
        p -= walec(WKRET_M3, 0, 10).rotate((-90, 0, 0)).translate((fx, FILAR_Y - 0.5, FILAR_Z))
    okno = walec(OBIEKTYW_SR + 1.2, -1, SCIANA + 1) + walec(OBIEKTYW_SR + 1.2, 0.8, SCIANA + 0.01, sr2=OBIEKTYW_SR + 7)
    p -= okno.rotate((-90, 0, 0)).translate((0, PRZOD, OBIEKTYW_Z))

    # Kable: prawa ściana - USB płytki ESP32, lewa - kabel kamery.
    p -= blok(x - 1, x + 9, SRODEK_ESP - 7.5, SRODEK_ESP + 7.5, SPOD + ESP_USB - 5, SPOD + ESP_USB + ESP_WTYCZKI + 5)
    p -= blok(-x - 9, -x + 1, PRZOD - 18, PRZOD - 4, SPOD + 3, SPOD + 13)
    for i in range(-4, 5):  # szczeliny na ciepło z tyłu
        p -= blok(i * 6 - 1.2, i * 6 + 1.2, -y - 9, -y + 1, -POKRYWA - 26, -POKRYWA - 8)
    for fx in FILAR_X:  # tędy wchodzi śrubokręt do docisku kamery
        p -= walec(7, 0, 9).rotate((-90, 0, 0)).translate((fx, -y - 5, FILAR_Z))
    # Opaski zaciskowe trzymające płytkę ESP32: szczelina przed płytką i za nią, pod dnem rowek.
    for ex in (x - ESP_DL / 2 - 16, x - ESP_DL / 2 + 16):
        for ey in (-y + 0.9, SRODEK_ESP + ESP_SZER / 2 + 1.7):
            p -= blok(ex - 2, ex + 2, ey - 0.9, ey + 0.9, SPOD - 9, SPOD + 1)
        p -= blok(ex - 2, ex + 2, -y, SRODEK_ESP + ESP_SZER / 2 + 2.6, SPOD - 9, SPOD - SCIANA + 1.2)
    return p


def pokrywa():
    p = zaokraglony(WNETRZE_X + 2 * SCIANA, WNETRZE_Y + 2 * SCIANA, 5, -POKRYWA, 0)
    b = SERWO_SZER / 2 + 1.5
    ucho = SERWO_USZY / 2 + 1.5
    p += blok(USZY_SRODEK - ucho, USZY_SRODEK + ucho, OS_Y - b, OS_Y + b, -GR_MOCOWANIA, -POKRYWA + 0.5)
    p -= otwory_serwa().translate((0, OS_Y, -GR_MOCOWANIA))
    for wx, wy in WKRETY:
        p -= walec(OTWOR_M3, -9, 1, wx, wy)
        p -= walec(6.4, -1.8, 1, wx, wy)
    p -= zaokraglony(13, 6, 2, -9, 1).translate((-16, -WNETRZE_Y / 2 + 4, 0))  # kabel górnego serwa
    return p


def docisk_kamery():
    """Płytka przykręcana od środka do filarów; język wchodzi między rzędy pinów i przez piankę trzyma kamerę."""
    x0, x1 = FILAR_X[0] - 4, FILAR_X[1] + 4
    d = blok(x0, x1, FILAR_Y - DOCISK_GR, FILAR_Y, FILAR_Z - 4.5, FILAR_Z + 4.5)
    d += blok(XIAO_BOK - 5.5, XIAO_BOK + 5.5, FILAR_Y - 1, TYL_XIAO - PIANKA, FILAR_Z - 4.5, FILAR_Z + 4.5)
    for fx in FILAR_X:
        d -= walec(OTWOR_M3, -9, 9).rotate((-90, 0, 0)).translate((fx, FILAR_Y, FILAR_Z))
    return d


# Głowica: z = 0 to spód jej talerza, oś obrotu w (0, 0).
TALERZ = 6.0
GLOWICA_Z = CZUBEK - GR_MOCOWANIA + 0.4 - RAMIE_GR  # nad pokrywą
OS_PIONU_Z = TALERZ + 3 + (KORPUS_X1 + SERWO_USZY / 2 - SERWO_DL / 2)  # wysokość osi strzałki nad spodem talerza
UCHO_X = 3.0  # wierzch uszu górnego serwa
STRZALKA_X = UCHO_X + CZUBEK + 0.4 - RAMIE_GR  # wewnętrzna strona strzałki


def na_bok(m):
    """Przekłada część z układu serwa do głowicy: oś w prawo (+X), korpus w dół."""
    obrot = np.array([[0, 0, 1.0, UCHO_X], [0, 1, 0, 0], [-1, 0, 0, OS_PIONU_Z]])
    return m.transform(obrot)


def glowica():
    b = SERWO_SZER / 2 + 5.5
    gora = OS_PIONU_Z + SERWO_OS + (SERWO_USZY - SERWO_DL) / 2 + 1.5
    przod = walec(RAMIE_KONIEC + 7, 0, TALERZ, 0, RAMIE_DL - RAMIE_PIASTA / 2 - RAMIE_KONIEC / 2)
    g = Manifold.batch_hull([walec(31, 0, TALERZ), przod]) + blok(UCHO_X, UCHO_X + GR_MOCOWANIA, -b, b, 0, gora)
    for s in (-1, 1):  # żebra
        g += Manifold.batch_hull([blok(-9, UCHO_X + 1, s * (b - 1.5) - 1.5, s * (b - 1.5) + 1.5, 0, TALERZ),
                                  blok(UCHO_X, UCHO_X + 1, s * (b - 1.5) - 1.5, s * (b - 1.5) + 1.5, 0, TALERZ + 18)])
    g -= na_bok(otwory_serwa())
    # Ramię do przodu, wtedy przy obrocie nie zahacza o kabel wychodzący z tyłu pokrywy.
    # Otwór na śrubokręt jest pod górnym serwem, więc głowicę przykręca się przed nim.
    return g - gniazdo_ramienia(TALERZ).rotate((0, 0, 90))


UCHWYT_DL = RAMIE_DL - RAMIE_PIASTA / 2 + 2.5  # od osi do przodu
OPOR_X = UCHWYT_DL - STRZALKA_PROSTA  # tu kończy się prosta część strzałki
PRET_Z = RAMIE_GR + 0.2 + 2.4 + (STRZALKA_SR + LUZ) / 2  # nad łbem wkręta, który trzyma ramię na osi
UCHWYT_WYS = PRET_Z + STRZALKA_SR / 2 + 3.4


def uchwyt_strzalki():
    """Tuleja przykręcana do ramienia serwa. Oś w (0, 0), przód w +X, z = 0 to strona serwa.

    Strzałkę wsuwa się od przodu, aż oprze się o zwężenie; cienka część wychodzi z tyłu.
    """
    szer = STRZALKA_SR + LUZ + 6
    u = zaokraglony(2 * UCHWYT_DL, szer, 2, 0, UCHWYT_WYS) + walec(szer + 2, 0, PRET_Z - 1)
    otwor = (walec(STRZALKA_SR + LUZ, OPOR_X, DUZO) + walec(WYJSCIE_SR, -DUZO, OPOR_X)
             + walec(WYJSCIE_SR, OPOR_X - ZWEZENIE, OPOR_X + 0.01, sr2=STRZALKA_SR + LUZ))
    u -= otwor.rotate((0, 90, 0)).translate((0, 0, PRET_Z))
    u -= walec(WKRET_M3, PRET_Z, UCHWYT_WYS + 1, OPOR_X + STRZALKA_PROSTA / 2)  # śruba M3 dociskająca strzałkę
    return u - gniazdo_ramienia(UCHWYT_WYS)


def strzalka():
    walce = (walec(STRZALKA_SR, OPOR_X, UCHWYT_DL) + walec(WYJSCIE_SR - 0.6, -UCHWYT_DL - 5, OPOR_X)
             + walec(WYJSCIE_SR - 0.6, OPOR_X - ZWEZENIE, OPOR_X, sr2=STRZALKA_SR))
    return walce.rotate((0, 90, 0)).translate((0, 0, PRET_Z))


def strzalka_na_glowicy(poziom=0.0, pion=0.0):
    """Strzałka w układzie całości; kąty w stopniach, plus = w prawo i w górę."""
    m = (uchwyt_strzalki() + strzalka()).rotate((0, 0, pion))
    m = m.transform(np.array([[0, 0, 1.0, STRZALKA_X], [1, 0, 0, 0], [0, 1, 0, OS_PIONU_Z]]))
    return na_pokrywie(m, poziom)


def na_pokrywie(m, poziom=0.0):
    return m.rotate((0, 0, -poziom)).translate((0, OS_Y, GLOWICA_Z))


def do_druku():
    """Każda część obrócona tak, jak ma leżeć na stole drukarki."""
    return {
        "1_pudelko": pudelko(),
        "2_pokrywa": pokrywa().rotate((180, 0, 0)),
        "3_glowica": glowica(),
        "4_uchwyt_strzalki": uchwyt_strzalki(),
        "5_docisk_kamery": docisk_kamery().rotate((90, 0, 0)),
    }


def zapisz(m, plik):
    x0, y0, z0, x1, y1, _ = m.bounding_box()
    siatka = m.translate((-(x0 + x1) / 2, -(y0 + y1) / 2, -z0)).to_mesh()
    t = trimesh.Trimesh(siatka.vert_properties[:, :3], siatka.tri_verts)
    t.export(plik)
    return t


if __name__ == "__main__":
    folder = Path(__file__).parent
    for nazwa, m in do_druku().items():
        t = zapisz(m, folder / f"{nazwa}.stl")
        print(f"{nazwa}.stl  {' x '.join(f'{w:.1f}' for w in t.extents)} mm, ok. {t.volume / 1000 * 1.24:.0f} g przy pełnym wypełnieniu")
