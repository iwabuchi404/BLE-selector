// Phase 1切り分け2: P1MIN + BLEClientHidAdafruit 1個のbegin
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

BLEClientHidAdafruit inputHid;

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);
  delay(500);
  Serial.println("P1TWO boot");
  Serial.flush();
  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
  Serial.println("before begin(1,2)");
  Serial.flush();
  Bluefruit.begin(1, 2);
  Serial.println("after begin(1,2)");
  Serial.flush();
  Serial.println("before inputHid.begin");
  Serial.flush();
  inputHid.begin();
  Serial.println("after inputHid.begin");
  Serial.flush();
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
    Serial.printf("P1TWO alive %lu\n", n++);
  }
}
