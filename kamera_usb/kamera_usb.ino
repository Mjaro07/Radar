// Kamera XIAO ESP32S3 Sense przez kabel USB i przez WiFi.
//
// USB - laptop wysyła jeden bajt:
//   'k'  płytka odsyła klatkę: "JPG0", 4 bajty długości (little endian), dane JPEG
//   'w'  ustawienie WiFi, potem 3 linie: nazwa sieci, hasło sieci, hasło kamery
//   's'  szukanie sieci: linie "SIEC <siła w dBm> <nazwa>", na końcu "KONIEC"
//   '?'  płytka odsyła linię "WIFI <1 lub 0> <adres IP>"
// WiFi - GET http://kamera1.local/strumien z nagłówkiem X-Haslo zwraca kolejne klatki JPEG,
//        X-Jakosc (8-40) ustawia kompresję: więcej = mniejsze klatki.
// Dioda: miga = szuka WiFi, świeci = połączona.
// Po pierwszym wgraniu przez USB kolejne wersje można wgrywać przez WiFi (ArduinoOTA).
// Ustawienia WiFi są w pamięci płytki, nie w tym pliku (wpisuje je ustaw_wifi.py).
// Ustawienia płytki: XIAO_ESP32S3, PSRAM: OPI PSRAM.
#include "esp_camera.h"
#include "esp_http_server.h"
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>

Preferences pamiec;
String hasloKamery;
bool otaDziala = false;
unsigned long ostatnioPolaczona = 0;

// Strumień: kolejne klatki bez czekania na zapytania, każda z siłą sygnału WiFi.
esp_err_t strumienHttp(httpd_req_t *req) {
  char wartosc[65] = "";
  httpd_req_get_hdr_value_str(req, "X-Haslo", wartosc, sizeof(wartosc));
  if (hasloKamery.length() == 0 || hasloKamery != wartosc) {
    httpd_resp_set_status(req, "403 Forbidden");
    return httpd_resp_sendstr(req, "zle haslo");
  }
  if (httpd_req_get_hdr_value_str(req, "X-Jakosc", wartosc, sizeof(wartosc)) == ESP_OK) {
    sensor_t *s = esp_camera_sensor_get();
    s->set_quality(s, constrain(atoi(wartosc), 8, 40));
  }
  httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=klatka");
  esp_err_t wynik = ESP_OK;
  while (wynik == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return ESP_FAIL;
    char naglowek[120];
    int n = snprintf(naglowek, sizeof(naglowek),
                     "\r\n--klatka\r\nX-Sygnal: %d\r\nContent-Length: %u\r\n\r\n",
                     (int)WiFi.RSSI(), (unsigned)fb->len);
    wynik = httpd_resp_send_chunk(req, naglowek, n);
    if (wynik == ESP_OK) wynik = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
  }
  return wynik;
}

void polaczWiFi() {
  String siec = pamiec.getString("siec", "");
  hasloKamery = pamiec.getString("kamera", "");
  if (siec.length() == 0) return;
  WiFi.disconnect();
  WiFi.begin(siec.c_str(), pamiec.getString("haslo", "").c_str());
}

void uruchomSerwer() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // bez usypiania obraz idzie płynniej
  WiFi.setAutoReconnect(true);
  httpd_handle_t serwer = NULL;
  httpd_config_t ustawienia = HTTPD_DEFAULT_CONFIG();
  ustawienia.lru_purge_enable = true;
  if (httpd_start(&serwer, &ustawienia) != ESP_OK) return;
  httpd_uri_t adres = {};
  adres.uri = "/strumien";
  adres.method = HTTP_GET;
  adres.handler = strumienHttp;
  httpd_register_uri_handler(serwer, &adres);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);  // LOW = świeci
  Serial.setTxBufferSize(16384);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(500);

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_pwdn = -1;
  c.pin_reset = -1;
  c.pin_xclk = 10;
  c.pin_sccb_sda = 40;
  c.pin_sccb_scl = 39;
  c.pin_d7 = 48;
  c.pin_d6 = 11;
  c.pin_d5 = 12;
  c.pin_d4 = 14;
  c.pin_d3 = 16;
  c.pin_d2 = 18;
  c.pin_d1 = 17;
  c.pin_d0 = 15;
  c.pin_vsync = 38;
  c.pin_href = 47;
  c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;  // 640x480
  c.jpeg_quality = 12;           // mniej = lepsza jakość, większe klatki
  c.fb_count = 3;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t blad = esp_camera_init(&c);
  while (blad != ESP_OK) {
    Serial.printf("BLAD kamery 0x%x - sprawdz tasme kamery\n", blad);
    delay(1000);
    blad = esp_camera_init(&c);
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) s->set_vflip(s, 1);  // ten czujnik jest zamontowany odwrotnie

  pamiec.begin("kamera");
  uruchomSerwer();
  polaczWiFi();
}

void wyslij(const uint8_t *dane, size_t ile) {
  while (ile > 0) {
    size_t n = Serial.write(dane, ile);
    if (n == 0) return;  // laptop przestał odbierać
    dane += n;
    ile -= n;
  }
}

void wyslijKlatkeUSB() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  uint32_t dlugosc = fb->len;
  wyslij((const uint8_t *)"JPG0", 4);
  wyslij((const uint8_t *)&dlugosc, 4);
  wyslij(fb->buf, fb->len);
  Serial.flush();
  esp_camera_fb_return(fb);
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

void loop() {
  if (WiFi.status() == WL_CONNECTED) {
    ostatnioPolaczona = millis();
    digitalWrite(LED_BUILTIN, LOW);
    if (!otaDziala && hasloKamery.length() > 0) {
      ArduinoOTA.setHostname("kamera1");  // daje też nazwę kamera1.local
      ArduinoOTA.setPassword(hasloKamery.c_str());
      ArduinoOTA.begin();
      otaDziala = true;
    }
    if (otaDziala) ArduinoOTA.handle();
  } else {
    digitalWrite(LED_BUILTIN, (millis() / 300) % 2);
    if (millis() - ostatnioPolaczona > 20000) {  // samo się nie połączyło, próbujemy od nowa
      ostatnioPolaczona = millis();
      polaczWiFi();
    }
  }

  int polecenie = Serial.read();
  if (polecenie == 'k') {
    wyslijKlatkeUSB();
  } else if (polecenie == 'w') {
    String siec = linia(), haslo = linia(), kamera = linia();
    pamiec.putString("siec", siec);
    pamiec.putString("haslo", haslo);
    pamiec.putString("kamera", kamera);
    polaczWiFi();
  } else if (polecenie == 's') {
    szukajSieci();
  } else if (polecenie == '?') {
    Serial.printf("WIFI %d %s\n", WiFi.status() == WL_CONNECTED, WiFi.localIP().toString().c_str());
  } else {
    delay(1);
  }
}
