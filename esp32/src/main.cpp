// Test radaru Seeed 24GHz mmWave for XIAO (LD2410)
// Radar 3V3 -> 3V3, GND -> GND, D2 -> GPIO25 (nie GPIO16/17: w ESP32-WROVER zajmuje je PSRAM)
#include <Arduino.h>

const int RADAR_RX_PIN = 25;
const uint32_t RADAR_BAUD = 256000;

uint8_t b[23];

void setup() {
  Serial.begin(115200);
  Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, -1);
  Serial.println("Start");
}

void loop() {
  while (Serial2.available()) {
    memmove(b, b + 1, 22);
    b[22] = Serial2.read();
    if (b[0] == 0xF4 && b[1] == 0xF3 && b[2] == 0xF2 && b[3] == 0xF1 &&
        b[6] == 0x02 && b[7] == 0xAA && b[19] == 0xF8 && b[22] == 0xF5) {
      // stan: 0 = nic, 1 = ruch, 2 = nieruchomy, 3 = oba
      Serial.printf("stan=%d  ruch=%d cm (sila %d)  nieruchomy=%d cm (sila %d)\n",
                    b[8], b[9] | b[10] << 8, b[11], b[12] | b[13] << 8, b[14]);
    }
  }
}
