# Prototyp aplikacji

Klikalna wersja probna wygladu. **Dane sa udawane**: nie laczy sie z radarem, kamerami ani Telegramem.
Dzialajaca aplikacja to nadal `aplikacja.py` i `aplikacja.html` w glownym folderze.

Otworz `index.html` w przegladarce. Przyciski na gorze wywoluja sytuacje: czerwony balon, czlowiek, awaria kamery.

## Zalozenia
- Kamera wykrywa balony i ich kolor. Alarm jest tylko dla czerwonego.
- Radar wykrywa ludzi, a kamera potwierdza, ze to czlowiek. Bez potwierdzenia: "Nierozpoznany ruch".
- Radar i kamery stoja w roznych miejscach, wiec porownujemy czas wykrycia, a nie katy.
- Nazwe "Balon" zmienia sie w jednym miejscu: `RODZAJ` w `index.html`.

## Do zrobienia w prawdziwej aplikacji
- [ ] status strefy i stan sprzetu
- [ ] potwierdzanie czlowieka przez kamere
- [ ] alarm dla czerwonego balonu, wyciszenie, falszywy alarm
- [ ] zdjecia w dzienniku
- [ ] powiadomienia Telegram
