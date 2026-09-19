/*********************************************************************
 * BLE HID Mouse Relay PoC
 *
 * Logi POP mouse --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *
 * Receives Boot Mouse reports from the input mouse via BLEClientHidAdafruit
 * and forwards them to the host PC via BLEHidAdafruit.
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// --- Central (input) ---
BLEClientHidAdafruit inputHid;

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// Last mouse report from input device
hid_mouse_report_t last_mse_report = { 0 };

// Forward declarations
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void startAdv(void);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);

  Serial.println("BLE HID Mouse Relay PoC");
  Serial.println("------------------------\n");

  // Initialize Bluefruit with 1 Peripheral + 1 Central
  Bluefruit.begin(1, 1);

  Bluefruit.setName("BLE Mouse Relay");

  // --- Peripheral (output) setup ---
  Bluefruit.Periph.setConnInterval(9, 16);
  Bluefruit.setTxPower(4);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  startAdv();

  // --- Central (input) setup ---
  inputHid.begin();

  Bluefruit.Central.setConnectCallback(connect_callback);
  Bluefruit.Central.setDisconnectCallback(disconnect_callback);
  Bluefruit.Security.setSecuredCallback(connection_secured_callback);

  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  Bluefruit.Scanner.filterService(inputHid);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  Serial.println("Advertising as HID mouse to PC");
  Serial.println("Scanning for input HID device...\n");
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
}

// --- Central callbacks ---

void scan_callback(ble_gap_evt_adv_report_t* report)
{
  Bluefruit.Central.connect(report);
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);

  Serial.println("Input: Connected");

  Serial.print("Discovering HID Service ... ");

  if (inputHid.discover(conn_handle))
  {
    Serial.println("Found it");
    conn->requestPairing();
  }
  else
  {
    Serial.println("Found NONE");
    conn->disconnect();
  }
}

void connection_secured_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);

  if (!conn->secured())
  {
    conn->requestPairing();
  }
  else
  {
    Serial.println("Input: Secured");

    uint8_t hidInfo[4];
    inputHid.getHidInfo(hidInfo);
    Serial.printf("HID version: %d.%d\n", hidInfo[0], hidInfo[1]);

    inputHid.setBootMode(true);

    if (inputHid.keyboardPresent()) inputHid.enableKeyboard();
    if (inputHid.mousePresent()) inputHid.enableMouse();

    Serial.println("Input: Ready to receive mouse reports\n");
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.print("Input: Disconnected, reason = 0x");
  Serial.println(reason, HEX);
}

// --- Main loop: poll input mouse, forward to output ---

void loop()
{
  if (!inputHid.discovered()) {
    delay(10);
    return;
  }

  hid_mouse_report_t mse_report;
  inputHid.getMouseReport(&mse_report);

  // Forward if report changed
  if (memcmp(&last_mse_report, &mse_report, sizeof(hid_mouse_report_t)))
  {
    // Log
    Serial.printf("Relay: btn=0x%02X x=%d y=%d wheel=%d pan=%d\n",
                  mse_report.buttons, mse_report.x, mse_report.y,
                  mse_report.wheel, mse_report.pan);

    // Forward to PC via Peripheral HID
    outputHid.mouseReport(&mse_report);

    memcpy(&last_mse_report, &mse_report, sizeof(hid_mouse_report_t));
  }

  delay(5);
}
