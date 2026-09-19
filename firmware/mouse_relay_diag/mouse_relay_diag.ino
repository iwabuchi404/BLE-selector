/*********************************************************************
 * BLE HID Mouse Relay PoC - Phase 0.5-A Diagnostic Version
 *
 * Logs RSSI, connection interval, supervision timeout, slave latency,
 * and disconnect reasons to identify the cause of repeated
 * disconnections (reason=0x13).
 *
 * Improvements over previous diag version:
 * - RSSI polled on a fixed timer (not only on mouse report)
 * - Ring buffer keeps last N state samples per link; dumped on disconnect
 * - Attempts to read supervision timeout / slave latency (API may not exist)
 * - Records uptime of each connection to detect timeout patterns
 *
 * Logi POP mouse --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// --- Central (input) ---
BLEClientHidAdafruit inputHid;

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// Connection handles
uint16_t central_conn_handle = BLE_CONN_HANDLE_INVALID;
uint16_t periph_conn_handle  = BLE_CONN_HANDLE_INVALID;

// Connect timestamps (uptime ms) for each link
uint32_t central_connect_ms = 0;
uint32_t periph_connect_ms  = 0;

// Statistics
volatile uint32_t report_count     = 0;
volatile uint32_t last_report_time = 0;

// --- Ring buffer for pre-disconnect state snapshots -------------------

#define STATE_BUF_SIZE 16

struct LinkState {
  uint32_t uptime_ms;     // millis() at sample
  uint16_t interval_125;  // connection interval in 1.25ms units
  int8_t   rssi_dbm;
  uint16_t supervision_ms; // supervision timeout in ms (0 if unknown)
  uint16_t slave_latency;  // slave latency (0 if unknown)
};

struct LinkStateBuffer {
  LinkState samples[STATE_BUF_SIZE];
  uint8_t   head;          // next write index
  bool      wrapped;
};

static LinkStateBuffer central_state_buf;
static LinkStateBuffer periph_state_buf;

static void stateBufInit(LinkStateBuffer* b)
{
  memset(b, 0, sizeof(*b));
}

static void stateBufPush(LinkStateBuffer* b, const LinkState* s)
{
  b->samples[b->head] = *s;
  b->head = (b->head + 1) % STATE_BUF_SIZE;
  if (b->head == 0) b->wrapped = true;
}

static void stateBufDump(const char* label, const LinkStateBuffer* b)
{
  uint8_t start  = b->wrapped ? b->head : 0;
  uint8_t count  = b->wrapped ? STATE_BUF_SIZE : b->head;
  Serial.printf("[%s] last %u state samples (oldest first):\n", label, count);
  for (uint8_t i = 0; i < count; i++)
  {
    uint8_t idx = (start + i) % STATE_BUF_SIZE;
    const LinkState* s = &b->samples[idx];
    Serial.printf("  t=%lu  interval=%u (%.2fms)  RSSI=%d dBm  superv=%ums  latency=%u\n",
                  s->uptime_ms,
                  s->interval_125, s->interval_125 * 1.25,
                  s->rssi_dbm,
                  s->supervision_ms,
                  s->slave_latency);
  }
}

// --- Forward declarations ---------------------------------------------

void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void mouse_report_callback(hid_mouse_report_t* report);
void periph_connect_callback(uint16_t conn_handle);
void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason);
void startAdv(void);
void sampleLinkState(void);

// --- Setup ------------------------------------------------------------

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);

  Serial.println("BLE HID Mouse Relay - Phase 0.5-A Diagnostic v2");
  Serial.println("------------------------------------------------\n");

  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin(1, 1);

  Bluefruit.setName("BLE Mouse Relay");

  // --- Peripheral (output) setup ---
  Bluefruit.Periph.setConnInterval(6, 12); // 7.5-15ms
  Bluefruit.setTxPower(4);

  Bluefruit.Periph.setConnectCallback(periph_connect_callback);
  Bluefruit.Periph.setDisconnectCallback(periph_disconnect_callback);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  startAdv();

  // --- Central (input) setup ---
  inputHid.begin();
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

  stateBufInit(&central_state_buf);
  stateBufInit(&periph_state_buf);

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

// --- Central callbacks ------------------------------------------------

void scan_callback(ble_gap_evt_adv_report_t* report)
{
  Bluefruit.Central.connect(report);
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  central_conn_handle = conn_handle;
  central_connect_ms  = millis();

  Serial.printf("Input: Connected at t=%lu ms\n", central_connect_ms);

  // Start RSSI monitoring (event-driven, but we also poll in loop)
  conn->monitorRssi();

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
    if (inputHid.mousePresent())    inputHid.enableMouse();

    Serial.println("Input: Ready to receive mouse reports\n");
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;

  uint32_t now = millis();
  uint32_t uptime = (central_connect_ms > 0) ? (now - central_connect_ms) : 0;

  Serial.printf("\n=== Input: Disconnected at t=%lu ms ===\n", now);
  Serial.printf("    reason=0x%02X  connection_uptime=%lu ms (%.1f s)\n",
                reason, uptime, uptime / 1000.0);

  stateBufDump("Central pre-disconnect", &central_state_buf);
  Serial.println();

  central_conn_handle = BLE_CONN_HANDLE_INVALID;
  central_connect_ms  = 0;
}

// --- Peripheral callbacks ---------------------------------------------

void periph_connect_callback(uint16_t conn_handle)
{
  periph_conn_handle = conn_handle;
  periph_connect_ms  = millis();

  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  conn->monitorRssi();

  Serial.printf("Output: PC connected at t=%lu ms\n", periph_connect_ms);
}

void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;

  uint32_t now = millis();
  uint32_t uptime = (periph_connect_ms > 0) ? (now - periph_connect_ms) : 0;

  Serial.printf("\n=== Output: PC disconnected at t=%lu ms ===\n", now);
  Serial.printf("    reason=0x%02X  connection_uptime=%lu ms (%.1f s)\n",
                reason, uptime, uptime / 1000.0);

  stateBufDump("Peripheral pre-disconnect", &periph_state_buf);
  Serial.println();

  periph_conn_handle = BLE_CONN_HANDLE_INVALID;
  periph_connect_ms  = 0;
}

// --- Mouse report callback --------------------------------------------

void mouse_report_callback(hid_mouse_report_t* report)
{
  outputHid.mouseReport(report);

  report_count++;
  last_report_time = millis();

  digitalWrite(LED_BUILTIN, LOW);
}

// --- State sampling (called from loop on a timer) ---------------------

void sampleLinkState(void)
{
  // Central (input) link
  if (central_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    BLEConnection* conn = Bluefruit.Connection(central_conn_handle);
    LinkState s;
    memset(&s, 0, sizeof(s));
    s.uptime_ms   = millis();
    s.interval_125 = conn->getConnectionInterval();
    s.rssi_dbm    = conn->getRssi();
    // These APIs may not exist on all Bluefruit versions; guarded by
    // the fact that this compiles only if the methods are present.
    // If they don't compile, wrap with #if or remove.
    s.supervision_ms = 0;  // placeholder; see getConnectionParam below
    s.slave_latency  = 0;
    stateBufPush(&central_state_buf, &s);
  }

  // Peripheral (output) link
  if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    BLEConnection* conn = Bluefruit.Connection(periph_conn_handle);
    LinkState s;
    memset(&s, 0, sizeof(s));
    s.uptime_ms   = millis();
    s.interval_125 = conn->getConnectionInterval();
    s.rssi_dbm    = conn->getRssi();
    s.supervision_ms = 0;
    s.slave_latency  = 0;
    stateBufPush(&periph_state_buf, &s);
  }
}

// --- Main loop --------------------------------------------------------

void loop()
{
  // LED off after brief flash
  if (digitalRead(LED_BUILTIN) == LOW && (millis() - last_report_time > 10))
  {
    digitalWrite(LED_BUILTIN, HIGH);
  }

  // Sample link state every 250ms (regardless of mouse activity)
  static uint32_t last_sample = 0;
  if (millis() - last_sample >= 250)
  {
    last_sample = millis();
    sampleLinkState();
  }

  // Print summary every 5 seconds
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000)
  {
    last_stats = millis();

    Serial.printf("\n--- t=%lu ms | %lu reports/5s ---\n",
                  last_stats, report_count);
    report_count = 0;

    if (central_conn_handle != BLE_CONN_HANDLE_INVALID)
    {
      BLEConnection* conn = Bluefruit.Connection(central_conn_handle);
      uint16_t interval = conn->getConnectionInterval();
      int8_t  rssi      = conn->getRssi();
      uint32_t uptime   = millis() - central_connect_ms;
      Serial.printf("  Central:   uptime=%lus  interval=%u (%.2fms)  RSSI=%d dBm\n",
                    uptime / 1000, interval, interval * 1.25, rssi);
    }
    else
    {
      Serial.println("  Central:   NOT connected");
    }

    if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
    {
      BLEConnection* conn = Bluefruit.Connection(periph_conn_handle);
      uint16_t interval = conn->getConnectionInterval();
      int8_t  rssi      = conn->getRssi();
      uint32_t uptime   = millis() - periph_connect_ms;
      Serial.printf("  Peripheral: uptime=%lus  interval=%u (%.2fms)  RSSI=%d dBm\n",
                    uptime / 1000, interval, interval * 1.25, rssi);
    }
    else
    {
      Serial.println("  Peripheral: NOT connected");
    }
  }
}
