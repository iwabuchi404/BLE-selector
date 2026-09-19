/*********************************************************************
 * BLE HID Mouse Relay PoC - Peripheral Only Test
 *
 * Tests if PC can pair with XIAO as BLE HID Mouse (no Central input).
 * Moves the mouse cursor in a circle automatically to verify HID output.
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

BLEHidAdafruit outputHid;
BLEDis bledis;

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);

  Serial.println("BLE HID Mouse - Peripheral Only Test");
  Serial.println("-------------------------------------\n");
  Serial.println("Pair with PC as 'BLE Mouse Relay'");
  Serial.println("Mouse cursor will move in a circle\n");

  // Peripheral only (1 Prph, 0 Central)
  Bluefruit.begin(1, 0);

  Bluefruit.setName("BLE Mouse Relay");

  Bluefruit.Periph.setConnInterval(9, 16);
  Bluefruit.setTxPower(4);

  // Just Works pairing (no display, no yes/no, no keyboard)
  Bluefruit.Security.setIOCaps(false, false, false);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  startAdv();
}

void startAdv(void)
{
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_MOUSE);
  Bluefruit.Advertising.addService(outputHid);
  Bluefruit.Advertising.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  Serial.println("Advertising started");
}

void loop()
{
  static uint32_t last = 0;
  static int angle = 0;

  if (Bluefruit.connected() && (millis() - last >= 50))
  {
    last = millis();

    // Move mouse in a circle
    int8_t x = (int8_t)(5 * cos(angle * 3.14159 / 180.0));
    int8_t y = (int8_t)(5 * sin(angle * 3.14159 / 180.0));

    outputHid.mouseMove(x, y);

    angle += 10;
    if (angle >= 360) angle = 0;

    // Blink LED while connected
    digitalWrite(LED_BUILTIN, (angle / 10) % 2 ? LOW : HIGH);
  }
  else if (!Bluefruit.connected())
  {
    // Slow blink while advertising
    static uint32_t blink = 0;
    if (millis() - blink >= 1000)
    {
      blink = millis();
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
  }
}
