// Radar LD2410 na serwie MG90S.
// Serwo staje na kolejnych katach, radar mierzy tylko na postoju.
// Radar: 3V3 -> 3V3, GND -> GND, D2 -> GPIO25, D3 -> GPIO26
// Serwo: brazowy -> GND, czerwony -> 5V/VIN, pomaranczowy -> GPIO27
#include <Arduino.h>
#include <ESP32Servo.h>

const bool TYLKO_SERWO = false;  // true = test samego serwa, false = serwo + radar
const bool RADAR_STOI = false;    // true = bez serwa, szybkie pomiary na wprost, false = z serwem

const int RADAR_RX_PIN = 25;     // tu wchodzi D2 radaru
const int RADAR_TX_PIN = 26;     // stad do D3 radaru
const uint32_t RADAR_BAUD = 256000;

const int SERWO_PIN = 27;
const int KAT_MAX = 45;          // na start 45, w obudowie najwyzej 75
const int KROK = 15;
const int KIERUNEK = -1;         // zmien na 1, jesli minus nie jest w lewo
const uint32_t MS_NA_STOPIEN = 40;  // predkosc obrotu: wiecej = wolniej
const uint32_t USPOKOJENIE_MS = 400;
const uint32_t POMIAR_MS = 700;
const uint32_t SZYBKI_POMIAR_MS = 200;  // gdy radar stoi: 5 wynikow na sekunde

Servo serwo;
uint8_t ramka[23];
int kat = -KAT_MAX;
int pozycja = 0;                 // gdzie serwo jest teraz
int kierunekSkanu = 1;

void ustawSerwo(float k) {
  k = constrain(k, (float)-KAT_MAX, (float)KAT_MAX);
  serwo.writeMicroseconds(1450 + KIERUNEK * k * 1900 / 180);  // 1450 us = srodek zakresu 500-2400
}

// Plynny ruch: serwo powoli rusza, przyspiesza i lagodnie hamuje.
void jedzDo(int k) {
  k = constrain(k, -KAT_MAX, KAT_MAX);
  int droga = k - pozycja;
  uint32_t czas = abs(droga) * MS_NA_STOPIEN;
  uint32_t start = millis();
  while (millis() - start < czas) {
    float t = (float)(millis() - start) / czas;            // od 0 do 1
    ustawSerwo(pozycja + droga * t * t * (3 - 2 * t));
    delay(10);
  }
  ustawSerwo(k);
  pozycja = k;
}

// Zwraca true, gdy z radaru przyszla cala poprawna ramka.
bool czytajRamke() {
  while (Serial2.available()) {
    memmove(ramka, ramka + 1, 22);
    ramka[22] = Serial2.read();
    if (ramka[0] == 0xF4 && ramka[1] == 0xF3 && ramka[2] == 0xF2 && ramka[3] == 0xF1 &&
        ramka[6] == 0x02 && ramka[7] == 0xAA && ramka[19] == 0xF8 && ramka[22] == 0xF5) {
      return true;
    }
  }
  return false;
}

void wyczyscRadar() {
  while (Serial2.available()) Serial2.read();
  memset(ramka, 0, sizeof(ramka));
}

void wypiszJson(int k, bool wykryto, int cm) {
  Serial.printf("{\"t_ms\": %lu, \"zrodlo\": \"radar\", \"kat\": %.1f, \"odleglosc_cm\": ",
                (unsigned long)millis(), (float)k);
  if (wykryto) Serial.print(cm);
  else Serial.print("null");
  Serial.printf(", \"wykryto\": %s}\n", wykryto ? "true" : "false");
}

void zmierz(int k, uint32_t czas) {
  if (!RADAR_STOI) wyczyscRadar();  // stare ramki z czasu obrotu sie nie licza
  bool byloCokolwiek = false;
  int stan = 0, cm = 0;
  uint32_t start = millis();
  while (millis() - start < czas) {
    if (czytajRamke()) {         // zostaje ostatnia, najswiezsza ramka
      byloCokolwiek = true;
      stan = ramka[8];           // 0 = nic, 1 = ruch, 2 = nieruchomy, 3 = oba
      cm = (stan == 2) ? (ramka[12] | ramka[13] << 8) : (ramka[9] | ramka[10] << 8);
    }
    delay(1);
  }
  if (!byloCokolwiek) {
    Serial.println("# brak danych z radaru - sprawdz D2 -> GPIO25 i zasilanie");
    return;
  }
  wypiszJson(k, stan >= 1 && stan <= 3, cm);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  if (RADAR_STOI) {
    Serial.println("# start, radar stoi, serwo wylaczone");
    return;
  }
  serwo.setPeriodHertz(50);
  serwo.attach(SERWO_PIN, 500, 2400);
  serwo.setTimerWidth(16);       // dokladniejszy sygnal; musi byc po attach()
  ustawSerwo(0);                 // srodek: teraz mozna zalozyc orczyk
  Serial.println("# start, serwo na srodku");
  delay(3000);
}

void loop() {
  if (RADAR_STOI) {
    zmierz(0, SZYBKI_POMIAR_MS);
    return;
  }
  jedzDo(kat);
  delay(USPOKOJENIE_MS);
  if (TYLKO_SERWO) {
    Serial.printf("# kat=%d\n", kat);
    delay(POMIAR_MS);
  } else {
    zmierz(kat, POMIAR_MS);
  }
  if (kat + kierunekSkanu * KROK > KAT_MAX || kat + kierunekSkanu * KROK < -KAT_MAX) {
    kierunekSkanu = -kierunekSkanu;
  }
  kat += kierunekSkanu * KROK;
}
