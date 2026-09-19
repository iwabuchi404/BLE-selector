#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

    Serial.begin(115200);

    // Wait for CDC enumeration with timeout
    uint32_t start = millis();
    while (!Serial && (millis() - start < 3000)) {
        delay(10);
    }

    delay(500);

    Serial.println("BOOT");
    Serial.flush();
}

void loop()
{
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.println("alive");
    Serial.flush();
    delay(1000);
}
