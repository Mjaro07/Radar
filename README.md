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

Obie kamery naraz, z podgladem w przegladarce:

```
.venv/bin/python kamera.py --zrodlo wifi laptop --strona
```
