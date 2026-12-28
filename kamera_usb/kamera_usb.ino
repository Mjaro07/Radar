// Kamera XIAO ESP32S3 Sense przez kabel USB.
// Laptop wysyła bajt 'k', płytka odsyła jedną klatkę:
//   4 bajty "JPG0", 4 bajty długości (little endian), dane JPEG.
// Ustawienia płytki: XIAO_ESP32S3, PSRAM: OPI PSRAM.
#include "esp_camera.h"

void setup() {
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
  c.fb_count = 2;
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
}

void wyslij(const uint8_t *dane, size_t ile) {
  while (ile > 0) {
    size_t n = Serial.write(dane, ile);
    if (n == 0) return;  // laptop przestał odbierać
    dane += n;
    ile -= n;
  }
}

void loop() {
  if (Serial.read() != 'k') {
    delay(1);
    return;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  uint32_t dlugosc = fb->len;
  wyslij((const uint8_t *)"JPG0", 4);
  wyslij((const uint8_t *)&dlugosc, 4);
  wyslij(fb->buf, fb->len);
  Serial.flush();
  esp_camera_fb_return(fb);
}
