# Obudowa strzalki na dwoch serwach

Kamera XIAO ESP32S3 Sense stoi nieruchomo w pudelku i patrzy przez okienko z przodu. Plytka ESP32 lezy na dnie.
Na pokrywie obraca sie glowica (dolne serwo, lewo-prawo), a na niej strzalka (gorne serwo, gora-dol).

![Podglad](podglad.png)

Wymiary czesci sa na poczatku `obudowa.py`, litery przy nich zgadzaja sie z [rysunkiem](co_zmierzyc.png).
Po zmianie liczb trzeba wygenerowac pliki od nowa:

```
.venv/bin/pip install manifold3d trimesh
.venv/bin/python strzalka_esp32/obudowa/obudowa.py
```

## Czesci do druku
| Plik | Jak drukowac |
|---|---|
| `1_pudelko.stl` | dnem do dolu |
| `2_pokrywa.stl` | gladka strona do dolu |
| `3_glowica.stl` | talerzem do dolu |
| `4_uchwyt_strzalki.stl` | kieszenia na ramie serwa do dolu |
| `5_docisk_kamery.stl` | plaska strona do dolu, jezykiem do gory |

PLA albo PETG, warstwa 0,2 mm, 3 obrysy, wypelnienie 20%. Pliki sa juz dobrze ulozone.
Najpierw wydrukuj `4_uchwyt_strzalki.stl`: jest maly, a od razu widac, czy pasuje ramie serwa i strzalka 6 mm.

## Co jeszcze jest potrzebne
- 6 wkretow M3x10 (4 do pokrywy, 2 do docisku kamery z lbem nie wyzszym niz 2,5 mm) i 1 sruba M3x8 do strzalki
- wkrety i jednostronne ramiona z zestawu serw (wkrety za uszy serwa: 2x8 mm)
- 2 opaski zaciskowe do 3,5 mm szerokosci, pianka samoprzylepna 1-2 mm, kropelka
- strzalka: 6 mm srednicy, wchodzi w uchwyt na 1 cm, z tylu zwezona do mniej niz 3 mm; przed uchwyt wystaje najwyzej 29 mm

## Skladanie
1. Wgraj program, podlacz oba serwa i w aplikacji nacisnij "Prosto". Serwa stana na srodku. Potem odlacz prad.
2. Kamere wloz miedzy filary, obiektywem w okienko i gniazdem USB-C w dol
   (obraz jest wtedy do gory nogami, prostuje go opcja `--obroc-plytke`). Naklej pianke na koniec jezyka docisku,
   wsun jezyk miedzy rzedy pinow i przykrec docisk. Srubokret wchodzi przez dwa okragle otwory z tylu.
3. Antene kamery przyklej od srodka do sciany. Kabel kamery wyprowadz przez okienko po lewej (patrzac od tylu).
4. Plytke ESP32 przypnij opaskami do dna, gniazdem USB do prawej sciany.
5. Dolne serwo wloz od spodu pokrywy i przykrec za uszy.
6. Wklej ramiona serw w kieszenie glowicy i uchwytu strzalki.
7. Zaloz glowice na dolne serwo tak, zeby os gornego serwa celowala w prawo. Przykrec ja od gory przez otwor.
8. Przykrec gorne serwo do glowicy, a kabel przeloz przez owalny otwor w pokrywie. Zostaw luzna petle.
9. Zaloz uchwyt na gorne serwo tak, zeby strzalka byla pozioma. Przykrec go przez otwor, potem wsun strzalke
   od przodu (od strony, w ktora celuje), cienka czescia do tylu, az sie oprze. Docisnij ja z boku sruba M3.
10. Przykrec pokrywe i zrob kalibracje w aplikacji ("Kalibruj z balonem").

Program ogranicza ruch: 80 stopni w lewo i w prawo, 60 w gore i 25 w dol.
