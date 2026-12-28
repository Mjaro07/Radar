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
