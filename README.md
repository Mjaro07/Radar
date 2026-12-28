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
