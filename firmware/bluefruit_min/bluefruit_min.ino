#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);

    Serial.begin(115200);

    // ここで while (!Serial) は入れない
    Serial.println("BOOT");
}

void loop()
{
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.println("alive");
    delay(1000);
}
