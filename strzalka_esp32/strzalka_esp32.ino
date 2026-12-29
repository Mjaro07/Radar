// Strzałka na dwóch serwach MG90S (poziom i pion), która pokazuje balon wybranego koloru. Sterowanie z laptopa.
//
// WiFi - POST http://strzalka1.local/kat?k=12.5&p=5 z nagłówkiem X-Haslo obraca strzałkę, odpowiedź "OK 12.5 5.0".
//        k = poziom: 0 = prosto, od -80 do 80 stopni
//        p = pion: 0 = poziomo, plus = w górę, od -25 do 60 stopni; można pominąć
// USB - laptop wysyła jeden bajt:
//   'A'  potem kąty i koniec linii, np. "A12.5 5"; odpowiedź "OK 12.5 5.0"
//   'w'  ustawienie WiFi, potem 3 linie: nazwa sieci, hasło sieci, hasło kamery
//   's'  szukanie sieci: linie "SIEC <siła w dBm> <nazwa>", na końcu "KONIEC"
//   'n'  płytka odsyła linię "STRZALKA", po tym laptop odróżnia ją od kamery
//   '?'  płytka odsyła linię "WIFI <1 lub 0> <adres IP>"
// Dioda na płytce: miga = szuka WiFi, świeci = połączona.
// Podłączenie jest opisane w README.md. Ustawienia płytki: ESP32 Dev Module.
// Działa też na ESP32-S3 (ESP32S3 Dev Module, kabel w wejściu UART, nie USB).
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

const int BITY = 14;  // ESP32-S3 nie obsługuje więcej
const float SZYBKOSC = 150;  // stopnie na sekundę

struct Serwo {
  int pin;
  float minKat, maksKat;  // niżej niż -25 stopni w pionie strzałka mogłaby zahaczyć o obudowę
  float cel, kat;
  bool dziala;
  unsigned long ostatniKrok, ostatniRuch;

  void impuls() {
    float us = 1500 + kat * 1000 / 90;  // 1500 us = środek
    ledcWrite(pin, (uint32_t)(us * (1 << BITY) / 20000));
  }

  void ustaw(float nowy) {
    cel = constrain(nowy, minKat, maksKat);
    if (dziala) return;
    ledcAttach(pin, 50, BITY);  // dopiero teraz, żeby serwo nie szarpnęło przy włączeniu prądu
    dziala = true;
    ostatniRuch = millis();
    impuls();
  }

  void krok() {
    unsigned long teraz = millis();
    if (!dziala || teraz - ostatniKrok < 20) return;
    float krok = SZYBKOSC * min(teraz - ostatniKrok, 50UL) / 1000;
    ostatniKrok = teraz;
    if (kat != cel) {
      kat += constrain(cel - kat, -krok, krok);
      impuls();
      ostatniRuch = teraz;
    } else if (teraz - ostatniRuch > 1000) {
      ledcWrite(pin, 0);  // stoi: bez sygnału serwo nie brzęczy i się nie grzeje
    }
  }
};

Serwo poziom = {18, -80, 80};
Serwo pion = {21, -25, 60};

Preferences pamiec;
String haslo;
WebServer serwer(80);
bool serwerDziala = false;
unsigned long ostatnioPolaczona = 0;
int stanDiody = -1;

void dioda(int stan) {  // 0 = zgaszona, 1 = niebieska, 2 = zielona
  if (stan == stanDiody) return;
  stanDiody = stan;
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, 0, stan == 2 ? 20 : 0, stan == 1 ? 20 : 0);
#else
  pinMode(2, OUTPUT);  // zwykły ESP32 ma jedną niebieską diodę
  digitalWrite(2, stan > 0);
#endif
}

// "poziom" albo "poziom pion". Zwraca false, gdy to nie są liczby.
bool ustawKaty(const String &tekst) {
  float k, p;
  int ile = sscanf(tekst.c_str(), "%f %f", &k, &p);
  if (ile < 1 || !isfinite(k) || (ile == 2 && !isfinite(p))) return false;
  poziom.ustaw(k);
  if (ile == 2) pion.ustaw(p);
  return true;
}

void katHttp() {
  if (haslo.length() == 0 || serwer.header("X-Haslo") != haslo) {
    serwer.send(403, "text/plain", "zle haslo");
  } else if (!ustawKaty(serwer.arg("k") + " " + serwer.arg("p"))) {
    serwer.send(400, "text/plain", "zly kat");
  } else {
    serwer.send(200, "text/plain", "OK " + String(poziom.cel, 1) + " " + String(pion.cel, 1));
  }
}

void polaczWiFi() {
  String siec = pamiec.getString("siec", "");
  haslo = pamiec.getString("kamera", "");
  if (siec.length() == 0) return;
  WiFi.disconnect();
  WiFi.begin(siec.c_str(), pamiec.getString("haslo", "").c_str());
}

void setup() {
  Serial.begin(115200);
  pamiec.begin("strzalka");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  const char *naglowki[] = {"X-Haslo"};
  serwer.collectHeaders(naglowki, 1);
  serwer.on("/kat", HTTP_POST, katHttp);
  polaczWiFi();
}

void obsluzWiFi() {
  if (WiFi.status() != WL_CONNECTED) {
    dioda((millis() / 300) % 2);
    if (millis() - ostatnioPolaczona > 20000) {  // samo się nie połączyło, próbujemy od nowa
      ostatnioPolaczona = millis();
      polaczWiFi();
    }
    return;
  }
  ostatnioPolaczona = millis();
  dioda(2);
  if (!serwerDziala) {
    MDNS.begin("strzalka1");  // strzalka1.local
    serwer.begin();
    serwerDziala = true;
  }
  serwer.handleClient();
}

String linia() {
  String s = Serial.readStringUntil('\n');
  s.replace("\r", "");
  return s;
}

void szukajSieci() {
  WiFi.disconnect();
  delay(100);
  int ile = WiFi.scanNetworks();
  for (int i = 0; i < ile; i++) {
    Serial.printf("SIEC %d %s\n", (int)WiFi.RSSI(i), WiFi.SSID(i).c_str());
  }
  Serial.println("KONIEC");
  WiFi.scanDelete();
  polaczWiFi();
}

void obsluzUSB() {
  int polecenie = Serial.read();
  if (polecenie == 'A') {
    if (ustawKaty(linia())) Serial.printf("OK %.1f %.1f\n", poziom.cel, pion.cel);
  } else if (polecenie == 'w') {
    String siec = linia(), hasloSieci = linia(), hasloKamery = linia();
    pamiec.putString("siec", siec);
    pamiec.putString("haslo", hasloSieci);
    pamiec.putString("kamera", hasloKamery);
    polaczWiFi();
  } else if (polecenie == 's') {
    szukajSieci();
  } else if (polecenie == 'n') {
    Serial.println("STRZALKA");
  } else if (polecenie == '?') {
    Serial.printf("WIFI %d %s\n", WiFi.status() == WL_CONNECTED, WiFi.localIP().toString().c_str());
  }
}

void loop() {
  obsluzUSB();
  obsluzWiFi();
  poziom.krok();
  pion.krok();
  delay(1);
}
