// Phase 1切り分け3: P1MIN + Peripheral advertise + Scanner start
// begin(1,2)とBLE動作の組み合わせを検証
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

BLEClientHidAdafruit inputHid;
BLEHidAdafruit outputHid;
BLEDis bledis;

void scan_callback(ble_gap_evt_adv_report_t* report)
{
  (void) report;
  Serial.println("SCAN cb");
  Bluefruit.Scanner.resume();
}

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);
  delay(500);
  Serial.println("P1THREE boot");
  Serial.flush();
  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.begin(1, 2);
  Serial.println("after begin(1,2)");
  Serial.flush();

  Bluefruit.setName("BLE Mouse Relay");
  Bluefruit.Periph.setConnInterval(6, 12);
  Bluefruit.Periph.setConnSlaveLatency(0);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(10000);
  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();
  outputHid.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_MOUSE);
  Bluefruit.Advertising.addService(outputHid);
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
  Serial.println("adv started");
  Serial.flush();

  inputHid.begin();
  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);
  Serial.println("scan started");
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
    Serial.printf("P1THREE alive %lu\n", n++);
  }
}
