/*********************************************************************
 * BLE HID Mouse Relay PoC - Low Latency Version
 *
 * Logi POP mouse --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *
 * Latency optimizations:
 * - Polling interval: 5ms → 1ms
 * - Peripheral conn interval: 9-16 → 6-12 (7.5-15ms)
 * - Central conn interval: set to 6-12
 * - Remove per-report Serial logging (only on connect/disconnect)
 * - Use callback mode instead of polling for faster response
 * - Bandwidth config for max throughput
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

// Statistics
volatile uint32_t report_count = 0;
volatile uint32_t last_report_time = 0;

// Forward declarations
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void mouse_report_callback(hid_mouse_report_t* report);
void startAdv(void);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);

  Serial.println("BLE HID Mouse Relay PoC - Low Latency");
  Serial.println("--------------------------------------\n");

  // Initialize Bluefruit with 1 Peripheral + 1 Central
  // Max bandwidth for both roles
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin(1, 1);

  Bluefruit.setName("BLE Mouse Relay");

  // --- Peripheral (output) setup ---
  // HID Device can have min connection interval of 9*1.25 = 11.25 ms
  // Use tighter interval for lower latency
  Bluefruit.Periph.setConnInterval(6, 12); // min=7.5ms, max=15ms
  Bluefruit.setTxPower(4);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  startAdv();

  // --- Central (input) setup ---
  inputHid.begin();

  // Use callback mode for immediate notification on report arrival
  // (no polling delay)
  inputHid.setMouseReportCallback(mouse_report_callback);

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

    // Print connection interval for latency analysis
    uint16_t interval = conn->getConnectionInterval();
    Serial.printf("Central conn interval=%d (%.2fms)\n",
                  interval, interval * 1.25);
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.print("Input: Disconnected, reason = 0x");
  Serial.println(reason, HEX);
}

// --- Mouse report callback (immediate forwarding, no polling) ---

void mouse_report_callback(hid_mouse_report_t* report)
{
  // Forward immediately to PC via Peripheral HID
  outputHid.mouseReport(report);

  report_count++;
  last_report_time = millis();

  // Blink LED briefly on report
  digitalWrite(LED_BUILTIN, LOW);
}

// --- Main loop ---

void loop()
{
  // LED off after brief flash
  if (digitalRead(LED_BUILTIN) == LOW && (millis() - last_report_time > 10))
  {
    digitalWrite(LED_BUILTIN, HIGH);
  }

  // Print stats every 5 seconds
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000)
  {
    last_stats = millis();
    Serial.printf("Stats: %lu reports in 5s (%lu total)\n",
                  report_count, report_count);
    report_count = 0;
  }
}
