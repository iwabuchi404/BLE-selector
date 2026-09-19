/*********************************************************************
 * BLE HID Keyboard Relay PoC - Phase 0.6 (v3: link stabilization)
 *
 * Keyboard --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *
 * v3 changes (GPT link stabilization phase):
 *   - BANDWIDTH_NORMAL for both Central and Peripheral (no MAX)
 *   - Connection interval unified to 20ms on both links
 *   - Scanner stops after Central connects (radio scheduler load reduction)
 *   - Advertising stops after PC connects
 *   - Enhanced logging: timestamp + connection params + event timeline
 *   - Test A/B/C/D mode for systematic link stability isolation
 *
 * Based on v2 which achieved:
 *   - Report Map read + parse (4 Report IDs)
 *   - CCCD enable (5 Report chars)
 *   - NKRO bitmap decode
 *   - PC relay (TX_OK confirmed)
 *
 * No physical button required. Serial commands:
 *   p = PC pairing mode
 *   c = clear Central bonds
 *   r = restart scan
 *   d = toggle Peripheral
 *   s = stats
 *   ? = help
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// === Configuration ===
// BANDWIDTH_NORMAL: MTU=23, default event_len, HVN queue=1
// HID keyboard reports are tiny — no need for MAX bandwidth.
// Short connection events are better for multi-link scheduling.
#define BW_PRPH    BANDWIDTH_NORMAL
#define BW_CENTRAL BANDWIDTH_NORMAL

// --- MITM / Passkey authentication ---
// Default: OFF (Just Works). Most BLE HID keyboards pair with Just Works.
// If the keyboard requires MITM protection and Just Works fails, enable this
// to use Passkey Entry (XIAO displays a 6-digit code on Serial, user types it
// on the keyboard) or Numeric Comparison (XIAO displays the code and
// auto-confirms the match).
//
// Leave OFF for the first attempt. Enable only if pairing fails with the
// keyboard requesting MITM.
// #define ENABLE_MITM

// --- Central (input) ---
BLEClientHidAdafruit inputHid;

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// --- Connection handles ---
uint16_t central_conn_handle = BLE_CONN_HANDLE_INVALID;
uint16_t periph_conn_handle  = BLE_CONN_HANDLE_INVALID;

// --- Pairing state ---
volatile bool fresh_pairing_in_progress = false;  // set on SEC_PARAMS_REQUEST
volatile bool need_reconnect_after_cccd = false;  // MT750S-style quirk: fresh pair needs reconnect

// --- Peripheral enable flag (Test A: can disable to isolate Central) ---
bool periph_enabled = true;  // Normal: Peripheral ON for PC relay

// --- Test mode (GPT link stabilization phase) ---
// Controls what happens after Central connects:
//   TEST_IDLE    = no GATT, no relay (Test A/C: just hold the link)
//   TEST_READ    = 1 small READ only (Test B: is GATT the trigger?)
//   TEST_FULL    = Report Map + CCCD + relay (Test D: full pipeline)
enum TestMode {
  TEST_IDLE,   // connect only, no GATT
  TEST_READ,   // 1 small read (Device Name or HID Info)
  TEST_FULL,   // full HOGP setup + relay
};
TestMode test_mode = TEST_FULL;  // default: full pipeline

// --- GPT Test: encryption timing control ---
// Bluefruit's auto-encrypt on CONNECTED is disabled in BLECentral.cpp.
// Application controls encryption timing instead.
//   ENCRYPT_IMMEDIATE  = encrypt immediately (replicate original behavior)
//   ENCRYPT_DELAYED    = encrypt after encrypt_delay_ms (Test 2: 300ms delay)
//   ENCRYPT_WAIT_REQ   = wait for SEC_REQUEST from peer, then encrypt (Test 1)
//   ENCRYPT_NONE       = never encrypt (observe if SEC_REQUEST comes)
enum EncryptMode {
  ENCRYPT_IMMEDIATE,
  ENCRYPT_DELAYED,
  ENCRYPT_WAIT_REQ,
  ENCRYPT_NONE,
};
EncryptMode encrypt_mode = ENCRYPT_IMMEDIATE;  // original behavior
bool send_exit_suspend = false;
uint32_t encrypt_delay_ms = 300;

// State for delayed encryption
volatile bool pending_encrypt = false;
uint32_t connect_time_ms = 0;
uint16_t pending_encrypt_conn_hdl = BLE_CONN_HANDLE_INVALID;

// --- HID service handle range (set after primary service discovery) ---
uint16_t hid_svc_start = 0;
uint16_t hid_svc_end   = 0;

// --- Report Map (0x2A4B) dump state ---
uint16_t report_map_handle = 0;
uint16_t report_map_offset = 0;
bool     report_map_read_started = false;
uint8_t  report_map_buf[512];
uint16_t report_map_len = 0;

// --- Discovered report characteristics ---
// Each notify-capable Report characteristic (0x2A4D) is tracked with its
// value handle, CCCD handle, and the Report ID/Type learned from its
// Report Reference descriptor (0x2908).
#define MAX_REPORT_CHARS 8
struct ReportChar {
  uint16_t value_handle;   // Report characteristic value handle
  uint16_t cccd_handle;    // CCCD (0x2902) handle, 0 if unknown
  uint16_t ref_handle;     // Report Reference (0x2908) handle, 0 if none
  uint8_t  report_id;      // from Report Reference (0 = unknown)
  uint8_t  report_type;    // 1=Input, 2=Output, 3=Feature (0 = unknown)
  bool     cccd_enabled;   // notifications confirmed enabled
  bool     cccd_read_done; // CCCD read issued (avoid duplicate reads)
  bool     ref_read_done;  // Report Reference read issued
};
ReportChar report_chars[MAX_REPORT_CHARS];
uint8_t report_char_count = 0;

// --- GATT procedure serialization state machine ---
// SoftDevice only allows one outstanding GATT client procedure at a time.
// Issuing a second sd_ble_gattc_* call before the first completes returns
// NRF_ERROR_BUSY. We serialize: descriptor discovery per Report char, then
// CCCD reads, then Report Reference reads, then Report Map read.
//
// States advance in the ble_event_callback as each procedure's response arrives.
enum GattState {
  GATT_IDLE,
  GATT_DESC_DISCOVER,   // running sd_ble_gattc_descriptors_discover for report_chars[desc_index]
  GATT_CCCD_READ,       // running sd_ble_gattc_read for CCCD of report_chars[cccd_index]
  GATT_REF_READ,        // running sd_ble_gattc_read for Report Reference of report_chars[ref_index]
  GATT_REPORT_MAP_READ, // running chunked sd_ble_gattc_read for Report Map
  GATT_DONE
};
GattState gatt_state = GATT_IDLE;
uint8_t   gatt_index = 0;  // index into report_chars[] for the current phase

// --- Report Map parse result: Report ID -> (Usage Page, Usage) ---
// Built by parseReportMap(). Used to classify HVX by Report ID.
#define MAX_REPORT_IDS 8
struct ReportIdInfo {
  uint8_t  report_id;
  uint16_t usage_page;  // 0x01=Generic Desktop, 0x0C=Consumer, 0x07=Keyboard/Keypad, 0x08=LEDs
  uint16_t usage;       // 0x06=Keyboard, 0x02=Mouse, 0x01=Consumer Control, ...
  bool     is_keyboard;
  bool     is_consumer;
  bool     is_system;   // System Control (Generic Desktop, Usage 0x80-0x8C range)
};
ReportIdInfo report_ids[MAX_REPORT_IDS];
uint8_t report_id_count = 0;

// --- Counters ---
volatile uint32_t central_rx_count   = 0;  // HVX notifications received
volatile uint32_t periph_tx_ok       = 0;  // keyboardReport/consumerReport returned true
volatile uint32_t periph_tx_fail     = 0;  // returned false
volatile uint32_t kb_rx_count        = 0;  // keyboard reports decoded
volatile uint32_t consumer_rx_count  = 0;  // consumer reports decoded
volatile uint32_t unknown_rx_count   = 0;  // HVX that didn't match a known report

uint16_t hvx_log_count = 0;  // limit verbose HVX logging

// --- Last relayed keyboard state (for debug) ---
static uint8_t last_modifier = 0;
static uint8_t last_keycodes[6] = {0};

// --- Forward declarations ---
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status);
void startHogpSetup(uint16_t conn_handle);
void discoverCharacteristics(uint16_t conn_handle);
void startReportMapRead(uint16_t conn_handle);
void parseReportMap(void);
void ble_event_callback(ble_evt_t* evt);
void keyboard_report_callback(hid_keyboard_report_t* report);
void periph_connect_callback(uint16_t conn_handle);
void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason);
void startAdv(void);
void printStats(void);
void handleHvx(uint16_t conn_handle, ble_gattc_evt_hvx_t* hvx);
void relayKeyboardReport(uint8_t modifier, const uint8_t keycodes[6]);
void relayConsumerReport(uint16_t usage);
ReportChar* findReportCharByValueHandle(uint16_t handle);
ReportChar* findReportCharByCccdHandle(uint16_t handle);
ReportIdInfo* findReportIdInfo(uint8_t report_id);
void startGattPipeline(uint16_t conn_handle);
void advanceGattPipeline(uint16_t conn_handle);

// --- Timestamped log helpers (GPT link stabilization phase) ---
// Returns milliseconds since boot. Used for event timeline logging.
uint32_t logMillis()
{
  return millis();
}

// Print a timestamped event line: [t=12345] EVT: <msg>
void logEvt(const char* msg)
{
  Serial.printf("[t=%lu] EVT: %s\n", logMillis(), msg);
}

// Print full connection parameters for a given handle.
// role is "Central" or "Peripheral" for log readability.
void logConnParams(uint16_t conn_handle, const char* role)
{
  if (conn_handle == BLE_CONN_HANDLE_INVALID) {
    Serial.printf("[t=%lu] %s: NOT connected\n", logMillis(), role);
    return;
  }
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) {
    Serial.printf("[t=%lu] %s: no BLEConnection object\n", logMillis(), role);
    return;
  }
  Serial.printf("[t=%lu] %s: interval=%u (%.2fms) latency=%u timeout=%u (%.1fs) "
                "bonded=%d secured=%d PHY=%u RSSI=%d\n",
                logMillis(), role,
                conn->getConnectionInterval(),
                conn->getConnectionInterval() * 1.25f,
                conn->getSlaveLatency(),
                conn->getSupervisionTimeout(),
                conn->getSupervisionTimeout() * 0.01f,
                conn->bonded() ? 1 : 0,
                conn->secured() ? 1 : 0,
                conn->getPHY(),
                conn->getRssi());
}

#ifdef ENABLE_MITM
// Passkey display / Numeric Comparison callback.
// match_request == false  -> Passkey Entry: display the 6-digit code on Serial,
//                            user types it on the keyboard. Return true (shown).
// match_request == true   -> Numeric Comparison: display the 6-digit code,
//                            auto-confirm the match. Return true (matched).
bool passkeyDisplayCallback(uint16_t conn_hdl, uint8_t const passkey[6], bool match_request);
#endif

// =========================================================================
// Setup
// =========================================================================

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);  // LED off (active LOW)

  Serial.begin(115200);
  Serial.println("BLE HID Keyboard Relay - Phase 0.6 (v3: link stabilization)");
  Serial.println("------------------------------------------------");
  Serial.println("GPT link stabilization phase:");
  Serial.println("  BANDWIDTH_NORMAL (both roles)");
  Serial.println("  Interval 20-30ms (both links, common-factor)");
  Serial.println("  Scanner stops after Central connect");
  Serial.println("  Advertising stops after PC connect");
  Serial.println("  Test modes: 0=IDLE 1=READ 2=FULL");
  Serial.println("  Encrypt modes: e=cycle (IMMEDIATE/DELAYED/WAIT_REQ/NONE)");
  Serial.println("  Exit Suspend: x=toggle (HID Control Point)");
  Serial.printf("  Default test_mode=%s encrypt_mode=%s\n",
                test_mode == TEST_IDLE ? "IDLE" :
                test_mode == TEST_READ ? "READ" : "FULL",
                encrypt_mode == ENCRYPT_IMMEDIATE ? "IMMEDIATE" :
                encrypt_mode == ENCRYPT_DELAYED ? "DELAYED" :
                encrypt_mode == ENCRYPT_WAIT_REQ ? "WAIT_REQ" : "NONE");
  Serial.println("------------------------------------------------\n");

  // BANDWIDTH_NORMAL for both roles (GPT recommendation).
  // HID reports are tiny — MAX bandwidth (MTU=247, event_len=100) is unnecessary
  // and worsens multi-link scheduling. NORMAL = MTU=23, default event, HVN queue=1.
  Bluefruit.configPrphBandwidth(BW_PRPH);
  Bluefruit.configCentralBandwidth(BW_CENTRAL);
  Bluefruit.begin(1, 1);  // 1 Peripheral (PC) + 1 Central (keyboard)

  // GPT Test: Log BLE address for identity verification
  {
    uint8_t addr[6];
    ble_gap_addr_t gap_addr;
    sd_ble_gap_addr_get(&gap_addr);
    memcpy(addr, gap_addr.addr, 6);
    Serial.printf("[t=%lu] BLE Address: %02X:%02X:%02X:%02X:%02X:%02X type=%d\n",
                  logMillis(),
                  addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                  gap_addr.addr_type);
  }

  // Bond clearing disabled — keep bonds for reconnection stability.
  // (PC re-pairing is handled via the D7 long-press button below.)

  // Enable BLE_GAP_OPT_COMPAT_MODE_1 for old BLE peripherals (e.g. Rapoo MT750S)
  // that cannot handle CONNECT_IND with WinOffset=0. Harmless for modern devices.
  ble_opt_t opt = {};
  opt.gap_opt.compat_mode_1.enable = 1;
  uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
  Serial.printf("compat_mode_1: %lu (0=NRF_SUCCESS)\n", err);

  Bluefruit.setName("BLE KB Relay");

#ifdef ENABLE_MITM
  // MITM protection: set IO Capability to DisplayOnly so the SoftDevice can
  // use Passkey Entry (we display the code, user types it on the keyboard)
  // or Numeric Comparison (we display and auto-confirm). Without this, a
  // keyboard that requires MITM will reject Just Works pairing.
  Bluefruit.Security.setIOCaps(true /*display*/, false /*yes_no*/, false /*keyboard*/);
  Bluefruit.Security.setMITM(true);
  Bluefruit.Security.setPairPasskeyCallback(passkeyDisplayCallback);
  Serial.println("MITM: enabled (DisplayOnly + Passkey/Numeric Comparison)");
#else
  Serial.println("MITM: disabled (Just Works)");
#endif

  // --- Peripheral (output) setup ---
  // GPT: unify connection interval to 20ms for multi-link scheduling.
  // Nordic recommends common-factor intervals across links.
  // 16 units = 20ms. Accept 16-24 (20-30ms) if PC rejects exact 20ms.
  Bluefruit.Periph.setConnInterval(16, 24);             // 20-30ms
  Bluefruit.Periph.setConnSlaveLatency(0);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(10000);  // 10s
  Bluefruit.setTxPower(4);

  // --- Central (input) connection params ---
  // Also target 20ms to match Peripheral link (common-factor scheduling).
  // 16 units = 20ms, 24 units = 30ms.
  Bluefruit.Central.setConnInterval(16, 24);            // 20-30ms

  Bluefruit.Periph.setConnectCallback(periph_connect_callback);
  Bluefruit.Periph.setDisconnectCallback(periph_disconnect_callback);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  if (periph_enabled)
  {
    startAdv();
  }
  else
  {
    Serial.println("Peripheral DISABLED (Test A mode — Central only)");
  }

  // --- Central (input) setup ---
  inputHid.begin();
  inputHid.setKeyboardReportCallback(keyboard_report_callback);

  Bluefruit.Central.setConnectCallback(connect_callback);
  Bluefruit.Central.setDisconnectCallback(disconnect_callback);
  Bluefruit.Security.setSecuredCallback(connection_secured_callback);
  Bluefruit.Security.setPairCompleteCallback(pair_complete_callback);
  Bluefruit.setEventCallback(ble_event_callback);

  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  // Active scan: request Scan Response so devices that put their name/HID UUID
  // in the Scan Response (not the advertising packet) are still discovered.
  Bluefruit.Scanner.useActiveScan(true);
  Bluefruit.Scanner.start(0);

  Serial.println("Advertising as HID keyboard to PC");
  Serial.println("Scanning for BLE HID keyboard...");
  Serial.println("Type 'p' + Enter for PC pairing, 'd' + Enter to toggle Peripheral.\n");
}

void startAdv(void)
{
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_KEYBOARD);
  Bluefruit.Advertising.addService(outputHid);
  Bluefruit.Advertising.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// =========================================================================
// Central (input) callbacks
// =========================================================================

void scan_callback(ble_gap_evt_adv_report_t* report)
{
  // Parse advertising data for name and HID UUID 0x1812
  uint8_t* data = report->data.p_data;
  uint8_t  len  = report->data.len;
  uint8_t  i    = 0;
  bool has_hid = false;
  char name[64] = "";

  while (i < len)
  {
    uint8_t field_len = data[i];
    if (field_len == 0) break;
    uint8_t field_type = data[i + 1];

    if (field_type == 0x02 || field_type == 0x03)
    {
      for (uint8_t j = 0; j < field_len - 1; j += 2)
      {
        uint16_t uuid = data[i + 2 + j] | (data[i + 2 + j + 1] << 8);
        if (uuid == 0x1812) has_hid = true;
      }
    }
    else if (field_type == 0x06 || field_type == 0x07)
    {
      // 128-bit UUID — HID service UUID 00001812-... (LE: 12 18 ...)
      if (field_len >= 17)
      {
        uint8_t* u = &data[i + 2];
        if (u[0] == 0x12 && u[1] == 0x18) has_hid = true;
      }
    }
    else if (field_type == 0x08 || field_type == 0x09)
    {
      uint8_t name_len = field_len - 1;
      if (name_len > 63) name_len = 63;
      memcpy(name, &data[i + 2], name_len);
      name[name_len] = 0;
    }

    i += field_len + 1;
  }

  // Log ALL advertisements for debugging
  {
    uint8_t* addr = report->peer_addr.addr;
    Serial.printf("ADV %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d hid=%d name=\"%s\"\n",
                  addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                  report->rssi, has_hid ? 1 : 0, name);
  }

  // Only connect to ThinkBook KB Pro (filter by name to avoid other HID devices)
  if (has_hid && strstr(name, "ThinkBook"))
  {
    Serial.println("-> Connecting to ThinkBook KB Pro");
    Bluefruit.Central.connect(report);
  }
  else
  {
    Bluefruit.Scanner.resume();
  }
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  central_conn_handle = conn_handle;

  logEvt("Central CONNECTED");
  conn->monitorRssi();

  // Full connection parameter dump (GPT: verify timeout/interval/PHY)
  logConnParams(conn_handle, "Central");

  // GPT: Stop scanner after Central connects to reduce radio scheduler load.
  Bluefruit.Scanner.stop();
  logEvt("Scanner stopped (Central connected)");

  // GPT Test: Application-controlled encryption
  // Bluefruit's auto-encrypt is disabled in BLECentral.cpp.
  // We handle encryption here based on encrypt_mode.
  bond_keys_t ltkey;
  bool has_bond = conn->loadBondKey(&ltkey);

  if (has_bond)
  {
    logEvt("Existing bond found");

    // GPT Test: LTK fingerprint (CRC32 of LTK)
    // Compare across reboots to verify bond persistence
    {
      ble_gap_enc_key_t const* enc_key = ltkey.own_enc.enc_info.lesc ? &ltkey.own_enc : &ltkey.peer_enc;
      uint32_t ltk_crc = 0;
      const uint8_t* ltk = enc_key->enc_info.ltk;
      uint8_t ltk_len = enc_key->enc_info.ltk_len;
      for (uint8_t i = 0; i < ltk_len; i++)
      {
        ltk_crc = ((ltk_crc << 8) ^ ltk[i]) ^ (ltk_crc >> 24);
      }
      Serial.printf("[t=%lu] LTK fingerprint: lesc=%d len=%u ediv=0x%04X rand=0x%08X ltk_crc=0x%08lX\n",
                    logMillis(),
                    enc_key->enc_info.lesc,
                    ltk_len,
                    enc_key->master_id.ediv,
                    (uint32_t)(enc_key->master_id.rand[0] | (enc_key->master_id.rand[1] << 8) | (enc_key->master_id.rand[2] << 16) | (enc_key->master_id.rand[3] << 24)),
                    ltk_crc);
    }

    switch (encrypt_mode)
    {
      case ENCRYPT_IMMEDIATE:
        logEvt("ENCRYPT_IMMEDIATE: encrypting now");
        Bluefruit.Security._encrypt(conn_handle, &ltkey);
        break;
      case ENCRYPT_DELAYED:
        logEvt("ENCRYPT_DELAYED: will encrypt after delay");
        pending_encrypt = true;
        connect_time_ms = millis();
        pending_encrypt_conn_hdl = conn_handle;
        break;
      case ENCRYPT_WAIT_REQ:
        logEvt("ENCRYPT_WAIT_REQ: waiting for SEC_REQUEST from peer");
        // Store for later use when SEC_REQUEST arrives
        pending_encrypt_conn_hdl = conn_handle;
        break;
      case ENCRYPT_NONE:
        logEvt("ENCRYPT_NONE: not encrypting, observing peer behavior");
        break;
    }
  }
  else
  {
    // No existing bond — request fresh pairing
    logEvt("Requesting pairing (pair-first)");
    if (!conn->requestPairing())
    {
      logEvt("requestPairing() returned false (may already be secured)");
    }
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.printf("[t=%lu] EVT: Central DISCONNECTED reason=0x%02X\n", logMillis(), reason);
  central_conn_handle = BLE_CONN_HANDLE_INVALID;

  // Reset discovery state so the next connection rediscovers cleanly.
  report_char_count = 0;
  memset(report_chars, 0, sizeof(report_chars));
  report_id_count = 0;
  memset(report_ids, 0, sizeof(report_ids));
  report_map_handle = 0;
  report_map_offset = 0;
  report_map_read_started = false;
  report_map_len = 0;
  hid_svc_start = 0;
  hid_svc_end = 0;
  gatt_state = GATT_IDLE;
  gatt_index = 0;

  // Restart scanning to reconnect
  Bluefruit.Scanner.start(0);
  logEvt("Scanner restarted (Central disconnected)");
}

void startHogpSetup(uint16_t conn_handle)
{
  Serial.println("Input: Starting HOGP setup (hardcoded handle mode)");

  // Reset state
  report_char_count = 0;
  memset(report_chars, 0, sizeof(report_chars));
  report_id_count = 0;
  memset(report_ids, 0, sizeof(report_ids));
  hvx_log_count = 0;
  central_rx_count = 0;
  periph_tx_ok = 0;
  periph_tx_fail = 0;
  kb_rx_count = 0;
  consumer_rx_count = 0;
  unknown_rx_count = 0;
  gatt_state = GATT_IDLE;
  gatt_index = 0;

  // ThinkBook KB Pro GATT table is already known from prior discovery:
  //   HID Service: handle 21-60
  //   Report char (NOTIFY): value handles 28, 32, 36, 40, 47
  //   Report Map: handle 51
  // CCCD is typically at value_handle + 1.
  // We hardcode all 5 Report chars and enable CCCD on each.
  // This skips all GATT discovery, minimizing transactions.
  const uint16_t known_report_handles[] = {28, 32, 36, 40, 47};
  const uint8_t  known_report_count = 5;

  for (uint8_t i = 0; i < known_report_count && i < MAX_REPORT_CHARS; i++)
  {
    report_chars[i].value_handle = known_report_handles[i];
    report_chars[i].cccd_handle  = known_report_handles[i] + 1;  // CCCD = value+1
    report_chars[i].ref_handle   = 0;  // unknown yet
    // Hardcoded Report ID mapping (from Report Map analysis):
    //   handle 28 -> Report ID 1  (6KRO Keyboard, len=8)
    //   handle 32 -> Report ID 16 (Consumer Control, len=2)
    //   handle 36 -> Report ID 5  (System Control, len=1)
    //   handle 40 -> Report ID 8  (NKRO Keyboard, len=20)
    //   handle 47 -> Report ID 7  (Vendor, len=19)
    switch (known_report_handles[i])
    {
      case 28: report_chars[i].report_id = 1;  break;
      case 32: report_chars[i].report_id = 16; break;
      case 36: report_chars[i].report_id = 5;  break;
      case 40: report_chars[i].report_id = 8;  break;
      case 47: report_chars[i].report_id = 7;  break;
      default: report_chars[i].report_id = 0;  break;
    }
    report_chars[i].report_type  = 1;  // Input
    report_chars[i].cccd_enabled = false;
    report_chars[i].cccd_read_done = false;
    report_chars[i].ref_read_done  = false;
  }
  report_char_count = known_report_count;
  report_map_handle = 51;

  Serial.println("Known Report chars:");
  for (uint8_t i = 0; i < report_char_count; i++)
  {
    Serial.printf("  [%u] value_h=%u cccd_h=%u\n",
                  i, report_chars[i].value_handle, report_chars[i].cccd_handle);
  }

  // ThinkBook KB Pro defaults to 2-second supervision timeout, which is
  // too short for GATT writes. Request a longer timeout (10s) now that
  // the link is encrypted. Keep the same interval (30ms) to avoid
  // disrupting the link.
  ble_gap_conn_params_t params = {};
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  params.min_conn_interval = conn->getConnectionInterval();
  params.max_conn_interval = conn->getConnectionInterval();
  params.slave_latency = conn->getSlaveLatency();
  params.conn_sup_timeout = 1000;  // 10 seconds (10ms units)
  uint32_t perr = sd_ble_gap_conn_param_update(conn_handle, &params);
  Serial.printf("Conn param update (timeout=10s, same interval) err=%lu\n", perr);

  // Wait for param update to settle before issuing GATT writes.
  delay(200);

  // Test: first try a simple READ to verify GATT communication works.
  // Read Report_map handle=51 to check if GATT is responsive.
  Serial.println("GATT test: reading Report Map (handle=51)...");
  uint32_t rerr = sd_ble_gattc_read(central_conn_handle, 51, 0);
  Serial.printf("Read Report Map err=%lu\n", rerr);
  // The READ_RSP handler will trigger parseReportMap() and then
  // start CCCD writes.
}

void discoverCharacteristics(uint16_t conn_handle)
{
  // Characteristic discovery within the HID service handle range only.
  // hid_svc_start/end are set from BLE_GATTC_EVT_PRIM_SRVC_DISC_RSP.
  if (hid_svc_start == 0 || hid_svc_end == 0)
  {
    Serial.println("discoverCharacteristics: HID service range not set!");
    return;
  }
  ble_gattc_handle_range_t range = {};
  range.start_handle = hid_svc_start;
  range.end_handle = hid_svc_end;
  uint32_t err = sd_ble_gattc_characteristics_discover(conn_handle, &range);
  Serial.printf("Characteristic discover (%u-%u) err=%lu\n",
                range.start_handle, range.end_handle, err);
}

void connection_secured_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);

  // Only handle Central (input) connections
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL)
  {
    return;
  }

  if (!conn->secured())
  {
    logEvt("Secured callback but not secured, retrying pairing");
    conn->requestPairing();
    return;
  }

  // Log full params at security establishment
  logConnParams(conn_handle, "Central (secured)");

  // If fresh pairing is in progress, wait for AUTH_STATUS before HOGP setup.
  if (fresh_pairing_in_progress)
  {
    logEvt("Secured (fresh pairing), waiting for AUTH_STATUS...");
    return;
  }

  // Existing bond reconnection
  logEvt("Secured (existing bond)");

  // GPT Test 3: Send HID Control Point = Exit Suspend (0x01) immediately
  // ThinkBook may enter Suspend state on bond reconnect. Exit Suspend may
  // keep the Link Layer active. HID Control Point handle is typically
  // the last characteristic in HID service. For ThinkBook it's handle 53
  // (value handle), based on GATT table: handle 52 = HID Control Point.
  if (send_exit_suspend)
  {
    logEvt("Sending HID Control Point = Exit Suspend (0x01)");
    // HID Control Point is a Write Without Response characteristic
    // ThinkBook GATT: handle 52 = HID Control Point value handle
    uint8_t suspend_cmd = 0x01;  // Exit Suspend
    ble_gattc_write_params_t wp = {};
    wp.handle = 52;  // HID Control Point
    wp.len = 1;
    wp.p_value = &suspend_cmd;
    wp.write_op = BLE_GATT_OP_WRITE_CMD;  // Write Without Response
    uint32_t eerr = sd_ble_gattc_write(conn_handle, &wp);
    Serial.printf("[t=%lu] HID Control Point write err=%lu\n", logMillis(), eerr);
  }

  // GPT Test A/B/C/D: branch by test_mode
  switch (test_mode)
  {
    case TEST_IDLE:
      logEvt("TEST_IDLE: no GATT, holding link only");
      break;
    case TEST_READ:
      logEvt("TEST_READ: issuing 1 small READ (Device Name)");
      sd_ble_gattc_read(conn_handle, 2, 0);
      break;
    case TEST_FULL:
      logEvt("TEST_FULL: starting HOGP setup");
      startHogpSetup(conn_handle);
      break;
  }
}

void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return;

  Serial.printf("Pair complete: handle=%u role=%u status=0x%02X secured=%d bonded=%d\n",
                conn_handle,
                conn->getRole(),
                auth_status,
                conn->secured() ? 1 : 0,
                conn->bonded() ? 1 : 0);

  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL)
  {
    return;
  }

  fresh_pairing_in_progress = false;

  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded())
  {
    logEvt("AUTH_STATUS success, bonded");
    logConnParams(conn_handle, "Central (after auth)");

    // GPT Test: LTK fingerprint after fresh pairing
    {
      bond_keys_t ltkey;
      if (conn->loadBondKey(&ltkey))
      {
        ble_gap_enc_key_t const* enc_key = ltkey.own_enc.enc_info.lesc ? &ltkey.own_enc : &ltkey.peer_enc;
        uint32_t ltk_crc = 0;
        const uint8_t* ltk = enc_key->enc_info.ltk;
        uint8_t ltk_len = enc_key->enc_info.ltk_len;
        for (uint8_t i = 0; i < ltk_len; i++)
        {
          ltk_crc = ((ltk_crc << 8) ^ ltk[i]) ^ (ltk_crc >> 24);
        }
        Serial.printf("[t=%lu] LTK fingerprint (fresh pair): lesc=%d len=%u ediv=0x%04X rand=0x%08X ltk_crc=0x%08lX\n",
                      logMillis(),
                      enc_key->enc_info.lesc,
                      ltk_len,
                      enc_key->master_id.ediv,
                      (uint32_t)(enc_key->master_id.rand[0] | (enc_key->master_id.rand[1] << 8) | (enc_key->master_id.rand[2] << 16) | (enc_key->master_id.rand[3] << 24)),
                      ltk_crc);
      }
    }

    // GPT Test A/B/C/D: branch by test_mode
    switch (test_mode)
    {
      case TEST_IDLE:
        logEvt("TEST_IDLE: no GATT, holding link only");
        break;
      case TEST_READ:
        logEvt("TEST_READ: issuing 1 small READ (Device Name)");
        sd_ble_gattc_read(conn_handle, 2, 0);
        break;
      case TEST_FULL:
        logEvt("TEST_FULL: starting HOGP setup after event-pump delay");
        // Pump SoftDevice events for ~100ms instead of blocking delay().
        uint32_t start = millis();
        while (millis() - start < 100) {
          sd_app_evt_wait();
        }
        need_reconnect_after_cccd = true;
        startHogpSetup(conn_handle);
        break;
    }
  }
  else
  {
    Serial.printf("[t=%lu] EVT: AUTH_STATUS failed or not bonded (status=0x%02X)\n",
                  logMillis(), auth_status);
  }
}

// =========================================================================
// SoftDevice event callback
// =========================================================================

void ble_event_callback(ble_evt_t* evt)
{
  uint16_t evt_id = evt->header.evt_id;

  switch (evt_id)
  {
    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      logEvt("SEC_PARAMS_REQUEST (fresh pairing)");
      fresh_pairing_in_progress = true;
      break;

    case BLE_GAP_EVT_SEC_REQUEST:
      logEvt("SEC_REQUEST (peer requests security)");
      // GPT Test 1: if waiting for SEC_REQUEST, encrypt now
      if (encrypt_mode == ENCRYPT_WAIT_REQ && pending_encrypt_conn_hdl != BLE_CONN_HANDLE_INVALID)
      {
        BLEConnection* conn = Bluefruit.Connection(pending_encrypt_conn_hdl);
        if (conn)
        {
          bond_keys_t ltkey;
          if (conn->loadBondKey(&ltkey))
          {
            logEvt("ENCRYPT_WAIT_REQ: encrypting in response to SEC_REQUEST");
            Bluefruit.Security._encrypt(pending_encrypt_conn_hdl, &ltkey);
          }
          else
          {
            logEvt("ENCRYPT_WAIT_REQ: no bond key, requesting pairing");
            conn->requestPairing();
          }
        }
      }
      break;

    case BLE_GAP_EVT_SEC_INFO_REQUEST:
      logEvt("SEC_INFO_REQUEST (existing bond key restore)");
      break;

    case BLE_GAP_EVT_AUTH_STATUS:
    {
      ble_gap_evt_auth_status_t* s = &evt->evt.gap_evt.params.auth_status;
      Serial.printf("[t=%lu] EVT: AUTH_STATUS auth_status=0x%02X error_src=%u bonded=%d lesc=%d\n",
                    logMillis(), s->auth_status, s->error_src, s->bonded, s->lesc);
      break;
    }

    case BLE_GAP_EVT_CONN_SEC_UPDATE:
    {
      ble_gap_conn_sec_t* sec = &evt->evt.gap_evt.params.conn_sec_update.conn_sec;
      Serial.printf("[t=%lu] EVT: CONN_SEC_UPDATE sec_mode=%d%d enc_size=%u\n",
                    logMillis(), sec->sec_mode.sm, sec->sec_mode.lv, sec->encr_key_size);
      break;
    }

    case BLE_GAP_EVT_CONN_PARAM_UPDATE_REQUEST:
    {
      ble_gap_evt_conn_param_update_request_t* p =
        &evt->evt.gap_evt.params.conn_param_update_request;
      Serial.printf("[t=%lu] EVT: CONN_PARAM_UPDATE_REQUEST min=%u max=%u latency=%u timeout=%u\n",
                    logMillis(),
                    p->conn_params.min_conn_interval,
                    p->conn_params.max_conn_interval,
                    p->conn_params.slave_latency,
                    p->conn_params.conn_sup_timeout);
      break;
    }

    case BLE_GAP_EVT_CONN_PARAM_UPDATE:
    {
      ble_gap_conn_params_t* p = &evt->evt.gap_evt.params.conn_param_update.conn_params;
      Serial.printf("[t=%lu] EVT: CONN_PARAM_UPDATE min=%u max=%u latency=%u timeout=%u\n",
                    logMillis(),
                    p->min_conn_interval, p->max_conn_interval,
                    p->slave_latency, p->conn_sup_timeout);
      break;
    }

    case BLE_GATTC_EVT_PRIM_SRVC_DISC_RSP:
    {
      ble_gattc_evt_prim_srvc_disc_rsp_t* rsp =
        &evt->evt.gattc_evt.params.prim_srvc_disc_rsp;
      Serial.printf("EVT: PRIM_SRVC_DISC_RSP count=%u\n", rsp->count);
      for (uint16_t i = 0; i < rsp->count; i++)
      {
        uint16_t uuid = rsp->services[i].uuid.uuid;
        uint8_t  type = rsp->services[i].uuid.type;
        uint16_t start = rsp->services[i].handle_range.start_handle;
        uint16_t end   = rsp->services[i].handle_range.end_handle;
        Serial.printf("  svc[%u] uuid=0x%04X type=%u range=%u-%u\n",
                      i, uuid, type, start, end);
        // HID service = 0x1812 (standard 16-bit UUID)
        if (type == BLE_UUID_TYPE_BLE && uuid == 0x1812)
        {
          hid_svc_start = start;
          hid_svc_end = end;
          Serial.printf("    -> HID service found: %u-%u\n", start, end);
        }
      }
      // If we found the HID service, just record it. Char discovery is
      // handled by inputHid.discover() or our pipeline — not here.
      if (rsp->count == 0 && hid_svc_start == 0)
      {
        Serial.println("  No HID service found in primary service discovery!");
      }
      break;
    }

    case BLE_GATTC_EVT_CHAR_DISC_RSP:
    {
      ble_gattc_evt_char_disc_rsp_t* rsp = &evt->evt.gattc_evt.params.char_disc_rsp;
      Serial.printf("EVT: CHAR_DISC_RSP count=%u\n", rsp->count);
      for (uint16_t i = 0; i < rsp->count; i++)
      {
        uint16_t uuid = rsp->chars[i].uuid.uuid;
        uint8_t  type = rsp->chars[i].uuid.type;
        uint16_t vh   = rsp->chars[i].handle_value;
        uint8_t  props = 0;
        if (rsp->chars[i].char_props.notify)  props |= 0x10;
        if (rsp->chars[i].char_props.read)    props |= 0x02;
        if (rsp->chars[i].char_props.write)   props |= 0x08;
        if (rsp->chars[i].char_props.write_wo_resp) props |= 0x04;

        Serial.printf("  char[%u] handle=%u uuid=0x%04X type=%u props=0x%02X\n",
                      i, vh, uuid, type, props);

        // Track Report characteristic (0x2A4D) that supports Notify.
        // type==BLE_UUID_TYPE_BLE (1) means standard 16-bit UUID.
        if (type == BLE_UUID_TYPE_BLE && uuid == 0x2A4D &&
            rsp->chars[i].char_props.notify &&
            report_char_count < MAX_REPORT_CHARS)
        {
          ReportChar* rc = &report_chars[report_char_count];
          rc->value_handle = vh;
          rc->cccd_handle = 0;
          rc->ref_handle  = 0;
          rc->report_id   = 0;
          rc->report_type = 0;
          rc->cccd_enabled = false;
          rc->cccd_read_done = false;
          rc->ref_read_done = false;
          report_char_count++;
          Serial.printf("    -> Report char #%u tracked (value_handle=%u)\n",
                        report_char_count - 1, vh);
        }

        // Track Report Map (0x2A4B) handle for later chunked read.
        if (type == BLE_UUID_TYPE_BLE && uuid == 0x2A4B &&
            rsp->chars[i].char_props.read)
        {
          report_map_handle = vh;
          Serial.printf("    -> Report Map handle=%u\n", vh);
        }
      }

      // After characteristic discovery completes (count==0 means end of range
      // or no more chars), start the serialized GATT pipeline.
      if (rsp->count == 0)
      {
        Serial.println("  Char discovery complete.");
        if (central_conn_handle != BLE_CONN_HANDLE_INVALID)
        {
          startGattPipeline(central_conn_handle);
        }
      }
      break;
    }

    case BLE_GATTC_EVT_DESC_DISC_RSP:
    {
      ble_gattc_evt_desc_disc_rsp_t* rsp =
        &evt->evt.gattc_evt.params.desc_disc_rsp;
      Serial.printf("EVT: DESC_DISC_RSP count=%u (gatt_index=%u)\n",
                    rsp->count, gatt_index);
      for (uint16_t i = 0; i < rsp->count; i++)
      {
        uint16_t dh   = rsp->descs[i].handle;
        uint16_t uuid = rsp->descs[i].uuid.uuid;
        uint8_t  type = rsp->descs[i].uuid.type;
        Serial.printf("  desc[%u] handle=%u uuid=0x%04X type=%u\n",
                      i, dh, uuid, type);

        if (type != BLE_UUID_TYPE_BLE) continue;

        // CCCD (0x2902) — belongs to the Report char whose value_handle
        // is dh-1. Record the handle; the read is issued later in the
        // serialized pipeline (GATT_CCCD_READ phase).
        if (uuid == 0x2902)
        {
          ReportChar* rc = findReportCharByValueHandle(dh - 1);
          if (rc && rc->cccd_handle == 0)
          {
            rc->cccd_handle = dh;
            Serial.printf("    -> CCCD for value_handle=%u: cccd_handle=%u\n",
                          rc->value_handle, dh);
          }
        }

        // Report Reference (0x2908) — gives (Report ID, Report Type).
        // Record the handle; the read is issued later in the serialized
        // pipeline (GATT_REF_READ phase).
        if (uuid == 0x2908)
        {
          ReportChar* rc = findReportCharByValueHandle(dh - 1);
          if (!rc)
          {
            for (uint8_t j = 0; j < report_char_count; j++)
            {
              if (report_chars[j].ref_handle == 0 &&
                  dh > report_chars[j].value_handle &&
                  dh <= report_chars[j].value_handle + 5)
              {
                rc = &report_chars[j];
                break;
              }
            }
          }
          if (rc && rc->ref_handle == 0)
          {
            rc->ref_handle = dh;
            Serial.printf("    -> Report Reference for value_handle=%u: ref_handle=%u\n",
                          rc->value_handle, dh);
          }
        }
      }
      // Advance to the next Report char's descriptor discovery
      advanceGattPipeline(central_conn_handle);
      break;
    }

    case BLE_GATTC_EVT_TIMEOUT:
      logEvt("GATTC_TIMEOUT");
      break;

    case BLE_GAP_EVT_PHY_UPDATE:
    {
      ble_gap_evt_phy_update_t* p = &evt->evt.gap_evt.params.phy_update;
      Serial.printf("[t=%lu] EVT: PHY_UPDATE tx=%u rx=%u status=%u\n",
                    logMillis(), p->tx_phy, p->rx_phy, p->status);
      break;
    }

    case BLE_GATTS_EVT_HVN_TX_COMPLETE:
      // Suppress — this is a normal notification send-complete event.
      // It fires after every keyboardReport() and is just log noise.
      break;

    case BLE_GATTC_EVT_WRITE_RSP:
    {
      ble_gattc_evt_write_rsp_t* rsp = &evt->evt.gattc_evt.params.write_rsp;
      Serial.printf("[t=%lu] EVT: WRITE_RSP handle=%u len=%u\n",
                    logMillis(), rsp->handle, rsp->len);

      // CCCD write confirmed for current Report char.
      // Mark enabled and advance to next Report char.
      if (gatt_state == GATT_CCCD_READ &&
          gatt_index < report_char_count &&
          rsp->handle == report_chars[gatt_index].cccd_handle)
      {
        report_chars[gatt_index].cccd_enabled = true;
        Serial.printf("  CCCD [%u] enabled OK (value_h=%u)\n",
                      gatt_index, report_chars[gatt_index].value_handle);

        gatt_index++;
        if (gatt_index < report_char_count)
        {
          // Write next CCCD
          uint16_t cccd_value = 0x0001;
          ble_gattc_write_params_t wp = {};
          wp.handle = report_chars[gatt_index].cccd_handle;
          wp.len = 2;
          wp.p_value = (uint8_t*)&cccd_value;
          wp.write_op = BLE_GATT_OP_WRITE_REQ;
          wp.flags = 0;
          uint32_t e = sd_ble_gattc_write(central_conn_handle, &wp);
          Serial.printf("CCCD write [%u] handle=%u err=%lu\n",
                        gatt_index, report_chars[gatt_index].cccd_handle, e);
        }
        else
        {
          // All CCCDs enabled!
          gatt_state = GATT_DONE;
          logEvt("All CCCDs enabled — ready for notifications!");
        }
      }
      break;
    }

    case BLE_GATTC_EVT_READ_RSP:
    {
      ble_gattc_evt_read_rsp_t* rsp = &evt->evt.gattc_evt.params.read_rsp;
      Serial.printf("[t=%lu] EVT: READ_RSP handle=%u offset=%u len=%u data=",
                    logMillis(), rsp->handle, rsp->offset, rsp->len);
      for (uint16_t i = 0; i < rsp->len && i < 16; i++) {
        Serial.printf("%02X ", rsp->data[i]);
      }
      Serial.println();

      // --- Report Map chunked read ---
      if (report_map_handle != 0 && rsp->handle == report_map_handle)
      {
        uint16_t copy = rsp->len;
        if (report_map_len + copy > sizeof(report_map_buf)) {
          copy = sizeof(report_map_buf) - report_map_len;
        }
        if (copy > 0) {
          memcpy(&report_map_buf[report_map_len], rsp->data, copy);
          report_map_len += copy;
        }
        report_map_offset += rsp->len;

        // If we got a full read response, try the next chunk.
        if (rsp->len >= 20 && report_map_len < sizeof(report_map_buf))
        {
          sd_ble_gattc_read(central_conn_handle, report_map_handle, report_map_offset);
        }
        else
        {
          Serial.printf("  Report Map read complete: %u bytes\n", report_map_len);
          Serial.println("  Report Map:");
          for (uint16_t k = 0; k < report_map_len; k += 16)
          {
            Serial.printf("    %04X: ", k);
            for (uint16_t m = 0; m < 16 && k + m < report_map_len; m++) {
              Serial.printf("%02X ", report_map_buf[k + m]);
            }
            Serial.println();
          }
          parseReportMap();

          // Report Map read complete — now start CCCD writes.
          Serial.println("Starting CCCD enable pipeline...");
          gatt_state = GATT_CCCD_READ;
          gatt_index = 0;
          uint16_t cccd_value = 0x0001;
          ble_gattc_write_params_t wp = {};
          wp.handle = report_chars[0].cccd_handle;
          wp.len = 2;
          wp.p_value = (uint8_t*)&cccd_value;
          wp.write_op = BLE_GATT_OP_WRITE_REQ;
          wp.flags = 0;
          uint32_t we = sd_ble_gattc_write(central_conn_handle, &wp);
          Serial.printf("CCCD write [0] handle=%u err=%lu\n",
                        report_chars[0].cccd_handle, we);
        }
        break;
      }

      // --- Report Reference read (GATT_REF_READ phase) ---
      if (gatt_state == GATT_REF_READ &&
          gatt_index < report_char_count &&
          rsp->handle == report_chars[gatt_index].ref_handle && rsp->len >= 2)
      {
        report_chars[gatt_index].report_id   = rsp->data[0];
        report_chars[gatt_index].report_type = rsp->data[1];
        Serial.printf("  Report Reference: value_handle=%u -> Report ID=%u Type=%u\n",
                      report_chars[gatt_index].value_handle,
                      report_chars[gatt_index].report_id,
                      report_chars[gatt_index].report_type);
        advanceGattPipeline(central_conn_handle);
        break;
      }

      // --- CCCD read (GATT_CCCD_READ phase, or read-back after WRITE_REQ) ---
      if (gatt_state == GATT_CCCD_READ &&
          gatt_index < report_char_count &&
          rsp->handle == report_chars[gatt_index].cccd_handle && rsp->len == 2)
      {
        if (rsp->data[0] == 0x00 && rsp->data[1] == 0x00)
        {
          // CCCD disabled — enable notifications with WRITE_REQ.
          // The WRITE_RSP handler will read back to confirm.
          Serial.printf("  CCCD=0x0000 for value_handle=%u, enabling with WRITE_REQ...\n",
                        report_chars[gatt_index].value_handle);
          uint16_t cccd_val = 0x0001;
          ble_gattc_write_params_t wp = {};
          wp.handle = report_chars[gatt_index].cccd_handle;
          wp.len = 2;
          wp.p_value = (uint8_t*)&cccd_val;
          wp.write_op = BLE_GATT_OP_WRITE_REQ;
          uint32_t e = sd_ble_gattc_write(central_conn_handle, &wp);
          Serial.printf("  CCCD WRITE_REQ err=%lu\n", e);
          // Stay in GATT_CCCD_READ; the WRITE_RSP will trigger a read-back,
          // and the read-back READ_RSP will come back here to advance.
        }
        else if (rsp->data[0] == 0x01 && rsp->data[1] == 0x00)
        {
          report_chars[gatt_index].cccd_enabled = true;
          Serial.printf("  CCCD=0x0001 for value_handle=%u (already enabled)\n",
                        report_chars[gatt_index].value_handle);
          advanceGattPipeline(central_conn_handle);
        }
        else
        {
          advanceGattPipeline(central_conn_handle);
        }
        break;
      }

      // --- CCCD read-back after WRITE_REQ (still in GATT_CCCD_READ) ---
      if (gatt_state == GATT_CCCD_READ &&
          gatt_index < report_char_count &&
          rsp->handle == report_chars[gatt_index].cccd_handle)
      {
        // This is the read-back after a WRITE_REQ. Confirm enabled.
        if (rsp->len == 2 && rsp->data[0] == 0x01)
        {
          report_chars[gatt_index].cccd_enabled = true;
          Serial.printf("  CCCD read-back=0x0001 for value_handle=%u (enabled)\n",
                        report_chars[gatt_index].value_handle);
        }
        advanceGattPipeline(central_conn_handle);
        break;
      }
      break;
    }

    case BLE_GATTC_EVT_HVX:
    {
      ble_gattc_evt_hvx_t* hvx = &evt->evt.gattc_evt.params.hvx;
      handleHvx(central_conn_handle, hvx);
      break;
    }

    default:
      // Only log non-common events to reduce noise.
      // Suppress: ADV_REPORT, GATTS_WRITE, RSSI_CHANGED, HVN_TX_COMPLETE (0x0057)
      if (evt_id != BLE_GAP_EVT_ADV_REPORT &&
          evt_id != BLE_GATTS_EVT_WRITE &&
          evt_id != BLE_GAP_EVT_RSSI_CHANGED &&
          evt_id != BLE_GATTS_EVT_HVN_TX_COMPLETE)
      {
        Serial.printf("[t=%lu] EVT: 0x%04X\n", logMillis(), evt_id);
      }
      break;
  }
}

// =========================================================================
// Report Map read + parse
// =========================================================================

void startReportMapRead(uint16_t conn_handle)
{
  report_map_read_started = true;
  report_map_offset = 0;
  report_map_len = 0;
  Serial.printf("Reading Report Map (handle=%u) ...\n", report_map_handle);
  uint32_t err = sd_ble_gattc_read(conn_handle, report_map_handle, 0);
  Serial.printf("  read err=%lu\n", err);
}

// Minimal HID Report map parser.
// Walks the item stream and tracks, per Report ID, the Usage Page and the
// top-level Usage of the Application collection that contains it. This is
// enough to classify a notification's Report ID as Keyboard / Consumer /
// System Control for routing.
//
// HID items:
//   Short item: [bSize(2) bType(2) bTag(4)] [data...]
//     bSize: 0=0bytes,1=1,2=2,3=4
//     bType: 0=Main,1=Global,2=Local,3=Reserved
//   Long item: prefix 0xFE, then length byte, then tag, then data.
//
// We care about:
//   Global Usage Page (0x05, 0x06 long)
//   Local  Usage      (0x09, 0x0A long)
//   Main  Report ID   (0x85, type=Global actually — Report ID is Global)
//   Main  Collection  (0xA1) / End Collection (0xC0)
void parseReportMap(void)
{
  report_id_count = 0;
  if (report_map_len == 0) return;

  uint16_t cur_usage_page = 0;     // current Global Usage Page
  uint16_t cur_usage      = 0;     // last Local Usage seen (top-level)
  uint8_t  cur_report_id  = 0;     // current Report ID (0 = default/no ID)
  int      collection_depth = 0;   // Application collection nesting
  // Remember the Usage Page + Usage at the top-level Application collection
  // open, so each Report ID declared inside inherits that classification.
  uint16_t app_usage_page = 0;
  uint16_t app_usage      = 0;

  uint16_t p = 0;
  while (p < report_map_len)
  {
    uint8_t prefix = report_map_buf[p];
    if (prefix == 0xFE)
    {
      // Long item: next byte = data size, then tag byte, then data.
      if (p + 1 >= report_map_len) break;
      uint8_t lsize = report_map_buf[p + 1];
      p += 3 + lsize;  // prefix + size + tag + data
      continue;
    }

    uint8_t bSize = prefix & 0x03;
    uint8_t bType = (prefix >> 2) & 0x03;
    uint8_t bTag  = (prefix >> 4) & 0x0F;
    uint8_t data_size = (bSize == 3) ? 4 : bSize;

    if (p + 1 + data_size > report_map_len) break;
    uint8_t* dp = &report_map_buf[p + 1];

    // Read data value (little-endian, up to 4 bytes)
    uint32_t value = 0;
    for (uint8_t b = 0; b < data_size; b++) value |= ((uint32_t)dp[b]) << (8 * b);

    if (bType == 0x01)  // Global
    {
      switch (bTag)
      {
        case 0x00:  // Usage Page (0x05)
          cur_usage_page = (uint16_t)value;
          break;
        case 0x07:  // Report ID (0x85) — Global item
          cur_report_id = (uint8_t)value;
          // Record this Report ID's classification if inside an Application
          // collection. If not yet inside one, we still record with whatever
          // usage_page/usage we have so far (some maps declare Report ID
          // before the Application collection).
          {
            bool found = false;
            for (uint8_t k = 0; k < report_id_count; k++)
            {
              if (report_ids[k].report_id == cur_report_id) { found = true; break; }
            }
            if (!found && report_id_count < MAX_REPORT_IDS)
            {
              ReportIdInfo* ri = &report_ids[report_id_count++];
              ri->report_id = cur_report_id;
              ri->usage_page = (collection_depth > 0) ? app_usage_page : cur_usage_page;
              ri->usage      = (collection_depth > 0) ? app_usage      : cur_usage;
              ri->is_keyboard = (ri->usage_page == 0x01 && ri->usage == 0x06) ||
                                (ri->usage_page == 0x07);
              ri->is_consumer = (ri->usage_page == 0x0C);
              ri->is_system   = (ri->usage_page == 0x01 && ri->usage >= 0x80 && ri->usage <= 0x8C);
            }
          }
          break;
      }
    }
    else if (bType == 0x02)  // Local
    {
      switch (bTag)
      {
        case 0x00:  // Usage (0x09)
          cur_usage = (uint16_t)value;
          break;
      }
    }
    else if (bType == 0x00)  // Main
    {
      switch (bTag)
      {
        case 0x0A:  // Collection (0xA1)
          if (collection_depth == 0)
          {
            // Top-level Application collection — capture its Usage Page/Usage
            // as the classification for any Report IDs declared inside.
            app_usage_page = cur_usage_page;
            app_usage      = cur_usage;
            // Update already-recorded Report IDs that were declared before
            // this collection opened (no app_* was known at declare time).
            for (uint8_t k = 0; k < report_id_count; k++)
            {
              if (report_ids[k].usage_page == 0 && report_ids[k].usage == 0)
              {
                report_ids[k].usage_page = app_usage_page;
                report_ids[k].usage      = app_usage;
                report_ids[k].is_keyboard = (app_usage_page == 0x01 && app_usage == 0x06) ||
                                            (app_usage_page == 0x07);
                report_ids[k].is_consumer = (app_usage_page == 0x0C);
                report_ids[k].is_system   = (app_usage_page == 0x01 && app_usage >= 0x80 && app_usage <= 0x8C);
              }
            }
          }
          collection_depth++;
          break;
        case 0x0C:  // End Collection (0xC0)
          if (collection_depth > 0) collection_depth--;
          break;
      }
    }

    p += 1 + data_size;
  }

  // Print the parsed Report ID table
  Serial.printf("  Parsed %u Report ID(s):\n", report_id_count);
  for (uint8_t k = 0; k < report_id_count; k++)
  {
    const char* kind = "other";
    if (report_ids[k].is_keyboard) kind = "KEYBOARD";
    else if (report_ids[k].is_consumer) kind = "CONSUMER";
    else if (report_ids[k].is_system)   kind = "SYSTEM";
    Serial.printf("    ID=%u  usage_page=0x%02X usage=0x%02X  %s\n",
                  report_ids[k].report_id,
                  report_ids[k].usage_page,
                  report_ids[k].usage,
                  kind);
  }
}

// =========================================================================
// HVX handling: route by handle -> Report ID -> Usage Page
// =========================================================================

void handleHvx(uint16_t conn_handle, ble_gattc_evt_hvx_t* hvx)
{
  (void) conn_handle;

  // Verbose log for the first few notifications
  if (hvx_log_count < 30)
  {
    Serial.printf("EVT: HVX handle=%u type=%u len=%u data=",
                  hvx->handle, hvx->type, hvx->len);
    for (uint16_t i = 0; i < hvx->len && i < 16; i++) {
      Serial.printf("%02X ", hvx->data[i]);
    }
    Serial.println();
    hvx_log_count++;
  }

  if (hvx->type != BLE_GATT_HVX_NOTIFICATION) return;

  central_rx_count++;
  digitalWrite(LED_BUILTIN, LOW);

  // Find which Report char this handle belongs to
  ReportChar* rc = findReportCharByValueHandle(hvx->handle);
  if (!rc)
  {
    // Unknown handle — could be a Boot Keyboard report delivered via the
    // library's own characteristic. Log and ignore (the Boot path is
    // handled by keyboard_report_callback).
    unknown_rx_count++;
    return;
  }

  uint8_t report_id = rc->report_id;
  // If the characteristic has no Report Reference, the payload may still
  // carry a Report ID as its first byte if the Report Map uses Report IDs.
  // Heuristic: if Report Map declared Report IDs but this char has none,
  // treat byte 0 as Report ID.
  bool id_in_payload = (report_id == 0 && report_id_count > 0);

  // Look up classification
  ReportIdInfo* ri = findReportIdInfo(id_in_payload ? hvx->data[0] : report_id);

  // --- Keyboard report ---
  // Two forms supported:
  //   6KRO (Report ID 1): modifier(1) + reserved(1) + keycode(6) = 8 bytes
  //   NKRO (Report ID 8): modifier(1) + bitmap(19) = 20 bytes
  //     bitmap: bit N set = keycode N pressed (HID usage 0x07)
  //     bytes 0-0:   modifier (0x01=LCtrl ... 0x80=RGUI)
  //     bytes 1-18:  keycode bitmap (bit 0 = keycode 0, bit 7 = keycode 7, etc.)
  //     Actually NKRO layout from Report Map:
  //       modifier(1byte, 8 bits) + LED output(1byte) + NKRO bitmap(18bytes, 144 bits)
  //     Wait — the Report Map says Report ID 8 has:
  //       modifier 8 bits (0xE0-0xE7) + bitmap 152 bits = 20 bytes total
  //     Let's decode: byte 0 = modifier, bytes 1-19 = keycode bitmap
  bool is_kb = ri ? ri->is_keyboard : false;
  // Fallback: if no Report Map info but length matches keyboard report,
  // treat as keyboard (covers Boot-style Report Protocol without IDs).
  if (!ri && (hvx->len == 8 || (id_in_payload && hvx->len == 9))) is_kb = true;

  if (is_kb)
  {
    // NKRO bitmap form (Report ID 8, len=20)
    if (hvx->len == 20)
    {
      uint8_t modifier = hvx->data[0];
      // Decode bitmap: bytes 1-19, each bit = one keycode
      // Bit position N in the bitmap = keycode N
      // We extract up to 6 pressed keycodes for the 6KRO output report
      uint8_t keycodes[6] = {0};
      uint8_t kc_count = 0;
      for (uint16_t byte_idx = 1; byte_idx < hvx->len && kc_count < 6; byte_idx++)
      {
        for (uint8_t bit = 0; bit < 8; bit++)
        {
          if (hvx->data[byte_idx] & (1 << bit))
          {
            uint8_t keycode = (uint8_t)((byte_idx - 1) * 8 + bit);
            if (keycode > 0 && keycode <= 0xFF)  // skip keycode 0
            {
              keycodes[kc_count++] = keycode;
              if (kc_count >= 6) break;
            }
          }
        }
      }

      kb_rx_count++;
      if (kb_rx_count <= 20)
      {
        Serial.printf("  KB(NKRO): mod=0x%02X keys=", modifier);
        for (uint8_t k = 0; k < 6; k++) {
          if (keycodes[k]) Serial.printf("%02X ", keycodes[k]);
          else Serial.print("-- ");
        }
        Serial.println();
      }
      relayKeyboardReport(modifier, keycodes);
      return;
    }

    // 6KRO form (Report ID 1, len=8)
    uint8_t  modifier = 0;
    uint8_t  keycodes[6] = {0};
    if (id_in_payload && hvx->len >= 9)
    {
      modifier = hvx->data[1];
      // data[2] is reserved
      uint8_t n = (hvx->len - 3 < 6) ? (hvx->len - 3) : 6;
      memcpy(keycodes, &hvx->data[3], n);
    }
    else if (hvx->len >= 8)
    {
      modifier = hvx->data[0];
      uint8_t n = (hvx->len - 2 < 6) ? (hvx->len - 2) : 6;
      memcpy(keycodes, &hvx->data[2], n);
    }
    else
    {
      unknown_rx_count++;
      return;
    }

    kb_rx_count++;
    if (kb_rx_count <= 20)
    {
      Serial.printf("  KB: mod=0x%02X keys=", modifier);
      for (uint8_t k = 0; k < 6; k++) {
        if (keycodes[k]) Serial.printf("%02X ", keycodes[k]);
        else Serial.print("-- ");
      }
      Serial.println();
    }
    relayKeyboardReport(modifier, keycodes);
    return;
  }

  // --- Consumer Control report ---
  // Common forms:
  //   16-bit Usage value:   [id] lo hi   (len 3 with ID, 2 without)
  //   Bitmap of usages:     [id] byte... (len 2 with ID for 8-bit bitmap)
  // We relay the 16-bit Usage value via consumerReport(). For bitmap forms,
  // we scan bits and emit each set usage; release is implied by sending 0.
  bool is_cc = ri ? ri->is_consumer : false;
  if (!is_cc)
  {
    unknown_rx_count++;
    return;
  }

  consumer_rx_count++;

  // Determine payload offset and length
  uint8_t  off = id_in_payload ? 1 : 0;
  uint16_t plen = hvx->len - off;

  if (plen >= 2)
  {
    // 16-bit Usage value (most common for Consumer Control)
    uint16_t usage = (uint16_t)hvx->data[off] | ((uint16_t)hvx->data[off + 1] << 8);
    if (consumer_rx_count <= 20) {
      Serial.printf("  CONSUMER: usage=0x%04X\n", usage);
    }
    if (usage == 0) {
      // Release
      outputHid.consumerKeyRelease();
    } else {
      relayConsumerReport(usage);
    }
  }
  else if (plen == 1)
  {
    // 8-bit Usage value or single-byte bitmap
    uint8_t v = hvx->data[off];
    if (consumer_rx_count <= 20) {
      Serial.printf("  CONSUMER: usage=0x%02X\n", v);
    }
    if (v == 0) {
      outputHid.consumerKeyRelease();
    } else {
      relayConsumerReport((uint16_t)v);
    }
  }
}

void relayKeyboardReport(uint8_t modifier, const uint8_t keycodes[6])
{
  if (periph_conn_handle == BLE_CONN_HANDLE_INVALID) return;

  hid_keyboard_report_t kr = {};
  kr.modifier = modifier;
  memcpy(kr.keycode, keycodes, 6);

  bool ok = outputHid.keyboardReport(&kr);
  if (ok) periph_tx_ok++;
  else     periph_tx_fail++;

  last_modifier = modifier;
  memcpy(last_keycodes, keycodes, 6);
}

void relayConsumerReport(uint16_t usage)
{
  if (periph_conn_handle == BLE_CONN_HANDLE_INVALID) return;

  // BLEHidAdafruit.consumerReport() sends a Consumer Control report with
  // the given 16-bit Usage code. Pass 0 to release.
  bool ok = outputHid.consumerReport(usage);
  if (ok) periph_tx_ok++;
  else     periph_tx_fail++;
}

// =========================================================================
// Boot Keyboard callback (library path for Boot Protocol devices)
// =========================================================================

void keyboard_report_callback(hid_keyboard_report_t* report)
{
  // Boot Protocol keyboard reports come through the library callback.
  // This is the easy path: 8-byte standard report, no Report ID.
  central_rx_count++;
  kb_rx_count++;
  digitalWrite(LED_BUILTIN, LOW);

  if (kb_rx_count <= 20)
  {
    Serial.printf("  KB CB: mod=0x%02X keys=", report->modifier);
    for (uint8_t k = 0; k < 6; k++) {
      if (report->keycode[k]) Serial.printf("%02X ", report->keycode[k]);
      else Serial.print("-- ");
    }
    Serial.println();
  }

  relayKeyboardReport(report->modifier, report->keycode);
}

// =========================================================================
// Peripheral (output) callbacks
// =========================================================================

void periph_connect_callback(uint16_t conn_handle)
{
  periph_conn_handle = conn_handle;
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  conn->monitorRssi();
  logEvt("Peripheral CONNECTED (PC)");
  logConnParams(conn_handle, "Peripheral");

  // GPT: Stop advertising after PC connects to reduce radio scheduler load.
  // Advertising competes with connection events for radio time.
  Bluefruit.Advertising.stop();
  logEvt("Advertising stopped (PC connected)");
}

void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.printf("[t=%lu] EVT: Peripheral DISCONNECTED (PC) reason=0x%02X\n",
                logMillis(), reason);
  periph_conn_handle = BLE_CONN_HANDLE_INVALID;

  // Restart advertising so PC can reconnect
  if (periph_enabled)
  {
    startAdv();
    logEvt("Advertising restarted (PC disconnected)");
  }
}

// =========================================================================
// Lookup helpers
// =========================================================================

ReportChar* findReportCharByValueHandle(uint16_t handle)
{
  for (uint8_t i = 0; i < report_char_count; i++)
    if (report_chars[i].value_handle == handle) return &report_chars[i];
  return nullptr;
}

ReportChar* findReportCharByCccdHandle(uint16_t handle)
{
  for (uint8_t i = 0; i < report_char_count; i++)
    if (report_chars[i].cccd_handle == handle) return &report_chars[i];
  return nullptr;
}

ReportIdInfo* findReportIdInfo(uint8_t report_id)
{
  for (uint8_t i = 0; i < report_id_count; i++)
    if (report_ids[i].report_id == report_id) return &report_ids[i];
  return nullptr;
}

// =========================================================================
// GATT procedure serialization pipeline
// =========================================================================

// Start the pipeline: descriptor discovery for all Report chars, then
// CCCD reads, then Report Reference reads, then Report Map read.
void startGattPipeline(uint16_t conn_handle)
{
  if (report_char_count == 0 && report_map_handle == 0)
  {
    Serial.println("GATT: nothing to discover");
    gatt_state = GATT_DONE;
    return;
  }

  // Phase 1: descriptor discovery for each Report char, serialized.
  gatt_state = GATT_DESC_DISCOVER;
  gatt_index = 0;
  if (report_char_count > 0)
  {
    ble_gattc_handle_range_t dr = {};
    dr.start_handle = report_chars[0].value_handle + 1;
    dr.end_handle   = report_chars[0].value_handle + 5;
    if (dr.end_handle > 0xFFFF) dr.end_handle = 0xFFFF;
    uint32_t e = sd_ble_gattc_descriptors_discover(conn_handle, &dr);
    Serial.printf("GATT: desc discover [0] h=%u..%u err=%lu\n",
                  dr.start_handle, dr.end_handle, e);
  }
  else
  {
    // No Report chars — skip to Report Map read
    gatt_state = GATT_REPORT_MAP_READ;
    if (report_map_handle != 0) startReportMapRead(conn_handle);
    else gatt_state = GATT_DONE;
  }
}

// Advance to the next step in the pipeline. Called from event handlers
// after each GATT procedure response arrives.
void advanceGattPipeline(uint16_t conn_handle)
{
  switch (gatt_state)
  {
    case GATT_DESC_DISCOVER:
      gatt_index++;
      if (gatt_index < report_char_count)
      {
        ble_gattc_handle_range_t dr = {};
        dr.start_handle = report_chars[gatt_index].value_handle + 1;
        dr.end_handle   = report_chars[gatt_index].value_handle + 5;
        if (dr.end_handle > 0xFFFF) dr.end_handle = 0xFFFF;
        uint32_t e = sd_ble_gattc_descriptors_discover(conn_handle, &dr);
        Serial.printf("GATT: desc discover [%u] h=%u..%u err=%lu\n",
                      gatt_index, dr.start_handle, dr.end_handle, e);
      }
      else
      {
        // All descriptor discoveries done. Phase 2: CCCD reads.
        gatt_state = GATT_CCCD_READ;
        gatt_index = 0;
        if (report_char_count > 0 && report_chars[0].cccd_handle != 0)
        {
          Serial.printf("GATT: CCCD read [0] h=%u\n", report_chars[0].cccd_handle);
          sd_ble_gattc_read(conn_handle, report_chars[0].cccd_handle, 0);
        }
        else
        {
          // No CCCD on this char — skip to next
          advanceGattPipeline(conn_handle);
        }
      }
      break;

    case GATT_CCCD_READ:
      gatt_index++;
      if (gatt_index < report_char_count)
      {
        if (report_chars[gatt_index].cccd_handle != 0)
        {
          Serial.printf("GATT: CCCD read [%u] h=%u\n",
                        gatt_index, report_chars[gatt_index].cccd_handle);
          sd_ble_gattc_read(conn_handle, report_chars[gatt_index].cccd_handle, 0);
        }
        else
        {
          advanceGattPipeline(conn_handle);
        }
      }
      else
      {
        // All CCCD reads done. Phase 3: Report Reference reads.
        gatt_state = GATT_REF_READ;
        gatt_index = 0;
        if (report_char_count > 0 && report_chars[0].ref_handle != 0)
        {
          Serial.printf("GATT: Ref read [0] h=%u\n", report_chars[0].ref_handle);
          sd_ble_gattc_read(conn_handle, report_chars[0].ref_handle, 0);
        }
        else
        {
          advanceGattPipeline(conn_handle);
        }
      }
      break;

    case GATT_REF_READ:
      gatt_index++;
      if (gatt_index < report_char_count)
      {
        if (report_chars[gatt_index].ref_handle != 0)
        {
          Serial.printf("GATT: Ref read [%u] h=%u\n",
                        gatt_index, report_chars[gatt_index].ref_handle);
          sd_ble_gattc_read(conn_handle, report_chars[gatt_index].ref_handle, 0);
        }
        else
        {
          advanceGattPipeline(conn_handle);
        }
      }
      else
      {
        // All Report Reference reads done. Phase 4: Report Map read.
        gatt_state = GATT_REPORT_MAP_READ;
        if (report_map_handle != 0 && !report_map_read_started)
        {
          startReportMapRead(conn_handle);
        }
        else
        {
          gatt_state = GATT_DONE;
          Serial.println("GATT: pipeline complete (no Report Map)");
          // MT750S-style quirk check after pipeline
          if (need_reconnect_after_cccd)
          {
            bool all_enabled = true;
            for (uint8_t k = 0; k < report_char_count; k++)
            {
              if (!report_chars[k].cccd_enabled) { all_enabled = false; break; }
            }
            if (all_enabled && report_char_count > 0)
            {
              need_reconnect_after_cccd = false;
              Serial.println("  Quirk workaround: all CCCDs enabled, disconnecting for reconnect...");
              Bluefruit.disconnect(conn_handle);
            }
          }
        }
      }
      break;

    case GATT_REPORT_MAP_READ:
      // Report Map read completed in READ_RSP handler (sets GATT_DONE).
      // Check quirk workaround.
      gatt_state = GATT_DONE;
      Serial.println("GATT: pipeline complete");
      if (need_reconnect_after_cccd)
      {
        bool all_enabled = true;
        for (uint8_t k = 0; k < report_char_count; k++)
        {
          if (!report_chars[k].cccd_enabled) { all_enabled = false; break; }
        }
        if (all_enabled && report_char_count > 0)
        {
          need_reconnect_after_cccd = false;
          Serial.println("  Quirk workaround: all CCCDs enabled, disconnecting for reconnect...");
          Bluefruit.disconnect(conn_handle);
        }
      }
      break;

    default:
      break;
  }
}

// =========================================================================
// Passkey / Numeric Comparison callback (ENABLE_MITM only)
// =========================================================================

#ifdef ENABLE_MITM
bool passkeyDisplayCallback(uint16_t conn_hdl, uint8_t const passkey[6], bool match_request)
{
  (void) conn_hdl;

  // Print the 6-digit code (passkey bytes are ASCII '0'-'9')
  Serial.printf("PASSKEY: %.6s", (char const*)passkey);

  if (match_request)
  {
    // Numeric Comparison: the peer displayed the same code and asks us to
    // confirm the match. We have no Yes/No button, so auto-confirm for the
    // PoC. In a production device this should require explicit user action.
    Serial.println("  (Numeric Comparison: auto-confirming match)");
    return true;  // confirm the numbers match
  }
  else
  {
    // Passkey Entry: we displayed the code, the user must now type it on
    // the keyboard. Return true to indicate we successfully displayed it.
    Serial.println("  (Passkey Entry: type this on the keyboard)");
    return true;
  }
}
#endif

// =========================================================================
// Main loop
// =========================================================================

void loop()
{
  // GPT Test 2: Delayed encryption
  if (pending_encrypt && central_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    if (millis() - connect_time_ms >= encrypt_delay_ms)
    {
      BLEConnection* conn = Bluefruit.Connection(central_conn_handle);
      if (conn)
      {
        bond_keys_t ltkey;
        if (conn->loadBondKey(&ltkey))
        {
          Serial.printf("[t=%lu] EVT: ENCRYPT_DELAYED: encrypting now (after %lums)\n",
                        logMillis(), encrypt_delay_ms);
          Bluefruit.Security._encrypt(central_conn_handle, &ltkey);
        }
      }
      pending_encrypt = false;
    }
  }

  // --- Serial command: 'p' + Enter to enter PC pairing mode ---
  // Replaces the D7 physical button so no hardware is required.
  // Clears Peripheral bonds and restarts advertising for PC re-pairing.
  if (Serial.available())
  {
    int c = Serial.read();
    if (c == 'p' || c == 'P')
    {
      Serial.println("Serial 'p': entering PC pairing mode...");
      Bluefruit.Advertising.stop();
      delay(100);
      Bluefruit.Periph.clearBonds();
      Serial.println("Peripheral bonds cleared. Restarting advertising.");
      startAdv();
      Serial.println("Pairing mode active. Pair from PC now.");
    }
    else if (c == 'c' || c == 'C')
    {
      // Clear Central (input) bonds — useful when switching keyboards.
      Serial.println("Serial 'c': clearing Central (input) bonds...");
      Bluefruit.Central.clearBonds();
      Serial.println("Central bonds cleared.");
    }
    else if (c == 's' || c == 'S')
    {
      // Print stats immediately.
      printStats();
    }
    else if (c == 'r' || c == 'R')
    {
      // Restart the scanner manually (in case it stopped).
      Serial.println("Serial 'r': restarting scanner...");
      Bluefruit.Scanner.stop();
      delay(100);
      Bluefruit.Scanner.start(0);
      Serial.println("Scanner restarted.");
    }
    // GPT Test: same-boot reconnect — disconnect Central then rescan
    else if (c == 'q' || c == 'Q')
    {
      if (central_conn_handle != BLE_CONN_HANDLE_INVALID)
      {
        logEvt("Same-boot reconnect: disconnecting Central...");
        Bluefruit.disconnect(central_conn_handle);
        // disconnect_callback will restart scanning
      }
      else
      {
        logEvt("Same-boot reconnect: Central not connected, starting scan");
        Bluefruit.Scanner.stop();
        delay(100);
        Bluefruit.Scanner.start(0);
      }
    }
    else if (c == 'd' || c == 'D')
    {
      // Toggle Peripheral advertising (Test A: isolate Central)
      periph_enabled = !periph_enabled;
      if (periph_enabled)
      {
        Serial.println("Serial 'd': Peripheral ENABLED — starting advertising");
        startAdv();
      }
      else
      {
        Serial.println("Serial 'd': Peripheral DISABLED — stopping advertising (Test A)");
        Bluefruit.Advertising.stop();
      }
    }
    else if (c == '0')
    {
      test_mode = TEST_IDLE;
      logEvt("Test mode set to TEST_IDLE (no GATT, link hold only)");
    }
    else if (c == '1')
    {
      test_mode = TEST_READ;
      logEvt("Test mode set to TEST_READ (1 small READ on next connect)");
    }
    else if (c == '2')
    {
      test_mode = TEST_FULL;
      logEvt("Test mode set to TEST_FULL (HOGP setup + relay)");
    }
    // GPT Test: encryption timing control
    else if (c == 'e')
    {
      // Cycle encrypt mode: IMMEDIATE -> DELAYED -> WAIT_REQ -> NONE -> IMMEDIATE
      switch (encrypt_mode)
      {
        case ENCRYPT_IMMEDIATE:
          encrypt_mode = ENCRYPT_DELAYED;
          logEvt("Encrypt mode = DELAYED (300ms)");
          break;
        case ENCRYPT_DELAYED:
          encrypt_mode = ENCRYPT_WAIT_REQ;
          logEvt("Encrypt mode = WAIT_REQ (wait for SEC_REQUEST)");
          break;
        case ENCRYPT_WAIT_REQ:
          encrypt_mode = ENCRYPT_NONE;
          logEvt("Encrypt mode = NONE (no encryption)");
          break;
        case ENCRYPT_NONE:
          encrypt_mode = ENCRYPT_IMMEDIATE;
          logEvt("Encrypt mode = IMMEDIATE (original behavior)");
          break;
      }
    }
    else if (c == 'x')
    {
      send_exit_suspend = !send_exit_suspend;
      Serial.printf("[t=%lu] EVT: Exit Suspend %s\n", logMillis(),
                    send_exit_suspend ? "ENABLED" : "DISABLED");
    }
    else if (c == '?' || c == 'h' || c == 'H')
    {
      Serial.println("Commands:");
      Serial.println("  p = PC pairing mode");
      Serial.println("  c = clear Central (input) bonds");
      Serial.println("  r = restart scan");
      Serial.println("  q = same-boot reconnect (disconnect Central + rescan)");
      Serial.println("  s = stats");
      Serial.println("  d = toggle Peripheral advertising");
      Serial.println("  0 = TEST_IDLE (no GATT)");
      Serial.println("  1 = TEST_READ (1 small READ)");
      Serial.println("  2 = TEST_FULL (HOGP + relay)");
      Serial.println("  e = cycle encrypt mode (IMMEDIATE/DELAYED/WAIT_REQ/NONE)");
      Serial.println("  x = toggle HID Control Point Exit Suspend");
      Serial.println("  ? = help");
      Serial.print  ("  Current test_mode=");
      Serial.print  (test_mode == TEST_IDLE ? "IDLE" :
                     test_mode == TEST_READ ? "READ" : "FULL");
      Serial.print  ("  encrypt_mode=");
      Serial.print  (encrypt_mode == ENCRYPT_IMMEDIATE ? "IMMEDIATE" :
                     encrypt_mode == ENCRYPT_DELAYED ? "DELAYED" :
                     encrypt_mode == ENCRYPT_WAIT_REQ ? "WAIT_REQ" : "NONE");
      Serial.print  ("  exit_suspend=");
      Serial.println(send_exit_suspend ? "ON" : "OFF");
    }
  }

  // LED off after brief flash
  static uint32_t last_led = 0;
  if (digitalRead(LED_BUILTIN) == LOW && (millis() - last_led > 10)) {
    digitalWrite(LED_BUILTIN, HIGH);
  }
  if (digitalRead(LED_BUILTIN) == LOW) last_led = millis();

  // Print stats every 5 seconds
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000) {
    last_stats = millis();
    printStats();
  }
}

void printStats(void)
{
  Serial.printf("\n--- t=%lu ms ---\n", millis());
  Serial.printf("  RX=%lu  KB=%lu  CONSUMER=%lu  UNKNOWN=%lu  TX_OK=%lu  TX_FAIL=%lu\n",
                central_rx_count, kb_rx_count, consumer_rx_count, unknown_rx_count,
                periph_tx_ok, periph_tx_fail);

  Serial.printf("  Report chars: %u discovered\n", report_char_count);
  for (uint8_t i = 0; i < report_char_count; i++) {
    Serial.printf("    [%u] value_h=%u cccd_h=%u ref_h=%u id=%u type=%u enabled=%d\n",
                  i,
                  report_chars[i].value_handle,
                  report_chars[i].cccd_handle,
                  report_chars[i].ref_handle,
                  report_chars[i].report_id,
                  report_chars[i].report_type,
                  report_chars[i].cccd_enabled ? 1 : 0);
  }

  Serial.printf("  Report IDs: %u parsed\n", report_id_count);
  for (uint8_t i = 0; i < report_id_count; i++) {
    const char* kind = "other";
    if (report_ids[i].is_keyboard) kind = "KEYBOARD";
    else if (report_ids[i].is_consumer) kind = "CONSUMER";
    else if (report_ids[i].is_system)   kind = "SYSTEM";
    Serial.printf("    [%u] id=%u page=0x%02X usage=0x%02X %s\n",
                  i, report_ids[i].report_id,
                  report_ids[i].usage_page, report_ids[i].usage, kind);
  }

  if (central_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    BLEConnection* conn = Bluefruit.Connection(central_conn_handle);
    uint16_t interval = conn->getConnectionInterval();
    int8_t  rssi      = conn->getRssi();
    Serial.printf("  Central:    interval=%u (%.2fms)  RSSI=%d dBm\n",
                  interval, interval * 1.25, rssi);
  }
  else
  {
    Serial.println("  Central:    NOT connected");
  }

  if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    BLEConnection* conn = Bluefruit.Connection(periph_conn_handle);
    uint16_t interval = conn->getConnectionInterval();
    int8_t  rssi      = conn->getRssi();
    Serial.printf("  Peripheral: interval=%u (%.2fms)  RSSI=%d dBm\n",
                  interval, interval * 1.25, rssi);
  }
  else
  {
    Serial.println("  Peripheral: NOT connected");
  }
}
