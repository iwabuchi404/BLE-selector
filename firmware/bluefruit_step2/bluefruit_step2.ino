#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    // LED off (HIGH = off on XIAO)
    digitalWrite(LED_BUILTIN, HIGH);

    Serial.begin(115200);
    delay(500);

    Serial.println("1: setup entered");

    // 1 blink = setup entered
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);

    Serial.println("2: before Bluefruit.begin");

    // 2 blinks = before Bluefruit.begin
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);

    Bluefruit.begin(1, 1);

    Serial.println("3: after Bluefruit.begin");

    // 3 blinks = Bluefruit.begin passed
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);
    digitalWrite(LED_BUILTIN, LOW);
    delay(300);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(300);
}

void loop()
{
    static uint32_t last = 0;

    if (millis() - last >= 1000) {
        last = millis();

        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        Serial.println("alive");
    }
}
