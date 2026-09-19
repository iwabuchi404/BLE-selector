// Phase 1最小切り分け: begin(1,2) + Serial + blink のみ
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);
  delay(500);
  Serial.println("P1MIN boot");
  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
  Serial.println("before begin(1,2)");
  Bluefruit.begin(1, 2);
  Serial.println("after begin(1,2)");
}

void loop()
{
  static uint32_t n = 0;
  static uint32_t last = 0;
  digitalWrite(LED_BUILTIN, LOW);
  delay(100);
  digitalWrite(LED_BUILTIN, HIGH);
  if (millis() - last >= 2000) {
    last = millis();
    Serial.printf("P1MIN alive %lu\n", n++);
  }
}
