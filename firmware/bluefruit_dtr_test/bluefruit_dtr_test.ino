#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    // LED off (HIGH = off on XIAO)
    digitalWrite(LED_BUILTIN, HIGH);

    Serial.begin(115200);
}

void loop()
{
    bool connected = Serial.dtr();

    // DTR=ON → LED点灯 (LOW)
    // DTR=OFF → LED消灯 (HIGH)
    digitalWrite(LED_BUILTIN, connected ? LOW : HIGH);

    if (connected) {
        size_t written = Serial.write(
            reinterpret_cast<const uint8_t *>("alive\r\n"),
            7
        );
        Serial.flush();

        // written=7 → 2回点滅
        // written=0 → 1回点滅
        // ただしDTR=ONでLED点灯中なので、一時的に消してからパターン表示
        digitalWrite(LED_BUILTIN, HIGH);
        delay(500);

        int blinks = (written == 7) ? 2 : 1;
        for (int i = 0; i < blinks; i++) {
            digitalWrite(LED_BUILTIN, LOW);
            delay(200);
            digitalWrite(LED_BUILTIN, HIGH);
            delay(200);
        }
        delay(1000);
    }

    delay(500);
}
