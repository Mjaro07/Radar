# Radar
projekt ma na celu opracowac system wykrywania i identyfikacji obiektow i rozrozniac je

Oznaczanie obiektow laserem: na razie pomijamy, moze dodamy pozniej.

## Format danych z ESP32 do laptopa
Przez USB, jeden JSON w jednej linii na kazdy pomiar:

```json
{"t_ms": 1234, "zrodlo": "radar", "kat": -15.0, "odleglosc_cm": 230, "wykryto": true}
```

- `t_ms` - czas od startu programu w milisekundach
- `zrodlo` - `"radar"` (kamera.py wypisuje `"kamera"`)
- `kat` - stopnie: 0 = na wprost, minus = w lewo, plus = w prawo
- `odleglosc_cm` - odleglosc w cm, `null` gdy nic nie wykryto
- `wykryto` - `true` albo `false`

## Dane z kamer
`kamera.py` wypisuje jedna linie na kazdy obiekt, osobno dla kazdej kamery:

```json
{"t_ms": 1234, "zrodlo": "kamera", "kamera": "plytka", "typ": "balon", "kolor": "zielony", "kat": 12.5, "wykryto": true}
```

- `kamera` - `"plytka"` (XIAO) albo `"laptop"`
- `typ` - `"czlowiek"`, `"balon"` albo `"inny"`, `null` gdy nic nie wykryto
- `kolor` - tylko dla balonu, inaczej `null`
- `kat` - liczony od srodka obrazu tej kamery, nie od radaru

### Aplikacja w przegladarce
```
.venv/bin/python kamera.py --zrodlo wifi laptop --aplikacja --bez-okna
```

Otwiera sie sama na laptopie. Na telefonie lub innym komputerze w tym samym WiFi trzeba wpisac adres,
ktory jest na dole strony. Uzytkownik: `kamera`, haslo: w pliku `haslo_kamery.txt` na laptopie.

"Oznaczaj balony": po wybraniu koloru pasujace balony dostaja na obrazie celownik, a reszta jest przygaszona.
Obok widac, ile ich jest na kazdej kamerze i pod jakim katem.

Ekran radaru dziala po dodaniu `--radar PORT_USB` (np. `--radar /dev/cu.usbserial-10`).
Czyta format opisany wyzej, 115200 baud. Jeden port USB moze czytac tylko jeden program naraz.

### Dziennik wykryc
Kazde pojawienie sie obiektu to jeden wiersz w `dziennik.csv` (data, godzina, kamera, typ, kolor, kat).
Pomijane sa migniecia krotsze niz 0,5 s. Obiekt, ktory zniknal na ponad 3 s, liczy sie jako nowy.
Plik zostaje na laptopie, nie trafia na GitHuba.

### Strzalka na dwoch serwach
Strzalka obraca sie w poziomie i w pionie w strone balonu koloru wybranego w "Oznaczaj balony".
Kamera stoi nieruchomo w tej samej obudowie, rusza sie tylko strzalka.
Obudowa do druku 3D: [strzalka_esp32/obudowa](strzalka_esp32/obudowa/README.md).

Podlaczenie dwoch serw MG90S do ESP32:

![Podlaczenie serwa](podlaczenie_serwa.png)

| Kabel serwa | ESP32 |
|---|---|
| brazowe z obu serw | GND |
| czerwone z obu serw | 5V (na niektorych plytkach VIN), nie 3V3 |
| pomaranczowy z dolnego serwa (poziom) | GPIO18 (napis 18, D18 albo IO18) |
| pomaranczowy z gornego serwa (pion) | GPIO21 (napis 21, D21 albo IO21) |

Zasilanie: kabel USB i ladowarka co najmniej 2 A. Jesli plytka sie restartuje, gdy serwa ruszaja,
dodaj kondensator 470 uF miedzy 5V a GND (pasek "minus" do GND) albo mocniejsza ladowarke.

1. Program na plytke: `strzalka_esp32/strzalka_esp32.ino`, plytka "ESP32 Dev Module".
   Dziala tez na ESP32-S3: plytka "ESP32S3 Dev Module", kabel w wejsciu UART, nie USB.
2. WiFi: plytka na kablu USB, potem `.venv/bin/python ustaw_wifi.py --strzalka`
3. Uruchomienie: `.venv/bin/python kamera.py --zrodlo wifi laptop --aplikacja --bez-okna --strzalka wifi --obroc-plytke`
   `--obroc-plytke` obraca obraz, bo w obudowie kabel kamery idzie od dolu. Bez obudowy, z kablem od gory, pomin to.
4. W aplikacji: karta "Strzalka" -> "Ustawianie strzalki" -> "Kalibruj z balonem".
   Strzalka staje w trzech pozycjach (takze wyzej i nizej), a balon trzeba trzymac tam, gdzie pokazuje.
   Program sam liczy srodek, kierunek i skale obu serw i zapisuje je w `ustawienia_strzalki.json` (tylko na laptopie).

Bez WiFi, na kablu do laptopa: `--strzalka usb`. Gdy strzalka stoi przy laptopie: `--strzalka-kamera laptop`.
