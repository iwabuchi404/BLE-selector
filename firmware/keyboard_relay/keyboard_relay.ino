/*********************************************************************
 * BLE HID Keyboard Relay PoC - Phase 0.6
 *
 * Keyboard --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *
 * Goals:
 * - Connect to any BLE HID keyboard
 * - Discover HID service and Report Map
 * - Receive keyboard notifications (Report Protocol)
 * - Decode keyboard report (modifier + keycodes)
 * - Handle Report ID if present (Keyboard / Consumer Control)
 * - Relay to PC via BLEHidAdafruit keyboardReport()
 * - Verify Consumer Control keys (Volume/Media)
 *
 * Reuses connection/pairing/HOGP infrastructure from mouse_relay_jitter.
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

// Pairing state
volatile bool fresh_pairing_in_progress = false;
volatile bool need_reconnect_after_cccd = false;

// HVX logging
uint16_t hvx_log_count = 0;

// Report Map dump state
uint16_t report_map_handle = 0;
uint16_t report_map_offset = 0;
bool     report_map_done = false;
uint8_t  report_map_buf[1024];
uint16_t report_map_len = 0;

// Discovered characteristic handles
// Keyboard Report characteristic (value handle + CCCD handle)
uint16_t kb_report_handle = 0;
uint16_t kb_cccd_handle = 0;
// Consumer Control Report characteristic
uint16_t consumer_report_handle = 0;
uint16_t consumer_cccd_handle = 0;

// Track all discovered report characteristics for CCCD enable
#define MAX_REPORT_CHARS 8
struct ReportChar {
  uint16_t value_handle;
  uint16_t cccd_handle;
  bool     cccd_enabled;
  char     description[24];
};
ReportChar report_chars[MAX_REPORT_CHARS];
uint8_t report_char_count = 0;

// Counters
volatile uint32_t central_rx_count = 0;
volatile uint32_t periph_tx_ok = 0;
volatile uint32_t periph_tx_fail = 0;

// Last keyboard state for relay
static uint8_t last_modifier = 0;
static uint8_t last_keycodes[6] = {0};

// --- Forward declarations ---
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status);
void startHogpSetup(uint16_t conn_handle);
void ble_event_callback(ble_evt_t* evt);
void keyboard_report_callback(hid_keyboard_report_t* report);
void periph_connect_callback(uint16_t conn_handle);
void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason);
void startAdv(void);
void printStats(void);
void dumpReportMap(void);
void enableAllCccds(void);

// --- Setup ---

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);
  Serial.println("BLE HID Keyboard Relay - Phase 0.6");
  Serial.println("------------------------------------------------\n");

  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.begin(1, 1);

  // Enable BLE_GAP_OPT_COMPAT_MODE_1 for old BLE peripherals
  ble_opt_t opt = {};
  opt.gap_opt.compat_mode_1.enable = 1;
  uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
  Serial.printf("compat_mode_1: %lu (0=NRF_SUCCESS)\n", err);

  Bluefruit.setName("BLE KB Relay");

  // --- Peripheral (output) setup ---
  Bluefruit.Periph.setConnInterval(6, 12);
  Bluefruit.Periph.setConnSlaveLatency(0);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(10000);
  Bluefruit.setTxPower(4);

  Bluefruit.Periph.setConnectCallback(periph_connect_callback);
  Bluefruit.Periph.setDisconnectCallback(periph_disconnect_callback);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  // External pairing button on D7 (silkscreen "111" = P1.12)
  pinMode(D7, INPUT_PULLUP);

  startAdv();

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
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  Serial.println("Advertising as HID keyboard to PC");
  Serial.println("Scanning for BLE HID keyboard...");
  Serial.println("Hold D7 button for 3s to enter PC pairing mode.\n");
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

// --- Central callbacks ---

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

  // Only log and connect to HID devices
  if (has_hid)
  {
    uint8_t* addr = report->peer_addr.addr;
    Serial.printf("ADV %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\"\n",
                  addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                  report->rssi, name);
    Serial.println("-> Connecting to HID device");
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

  Serial.println("Input: Connected");
  conn->monitorRssi();

  // Pair-first: request pairing before HID service discovery
  Serial.println("Input: Requesting pairing (pair-first)");
  if (!conn->requestPairing())
  {
    Serial.println("Input: requestPairing() returned false");
  }
}

void startHogpSetup(uint16_t conn_handle)
{
  Serial.println("Input: Starting HOGP setup");

  // Reset report char tracking
  report_char_count = 0;
  memset(report_chars, 0, sizeof(report_chars));

  Serial.print("Discovering HID Service ... ");
  if (inputHid.discover(conn_handle))
  {
    Serial.println("Found it");

    // Discover descriptors for a wide range to find all CCCDs
    // HID service typically spans handles 20-50
    ble_gattc_handle_range_t range = {};
    range.start_handle = 1;
    range.end_handle = 0xFFFF;
    uint32_t err = sd_ble_gattc_descriptors_discover(conn_handle, &range);
    Serial.printf("Descriptor discover (full range) err=%lu\n", err);

    // Reset HVX log counter for new connection
    hvx_log_count = 0;
    central_rx_count = 0;
    periph_tx_ok = 0;
    periph_tx_fail = 0;
  }
  else
  {
    Serial.println("Found NONE after secured");
  }
}

void connection_secured_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);

  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL)
  {
    return;
  }

  if (!conn->secured())
  {
    Serial.println("Input: Secured callback but not secured, retrying pairing");
    conn->requestPairing();
    return;
  }

  if (fresh_pairing_in_progress)
  {
    Serial.println("Input: Secured (fresh pairing), waiting for AUTH_STATUS...");
    return;
  }

  Serial.println("Input: Secured (existing bond), starting HID discovery");
  startHogpSetup(conn_handle);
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
    Serial.println("Input: AUTH_STATUS success, bonded. Starting HOGP setup after event-pump delay...");
    uint32_t start = millis();
    while (millis() - start < 100) {
      sd_app_evt_wait();
    }
    need_reconnect_after_cccd = true;
    startHogpSetup(conn_handle);
  }
  else
  {
    Serial.printf("Input: AUTH_STATUS failed or not bonded (status=0x%02X)\n", auth_status);
  }
}

// SoftDevice event callback
void ble_event_callback(ble_evt_t* evt)
{
  uint16_t evt_id = evt->header.evt_id;

  switch (evt_id)
  {
    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      Serial.println("EVT: SEC_PARAMS_REQUEST");
      fresh_pairing_in_progress = true;
      break;

    case BLE_GAP_EVT_SEC_INFO_REQUEST:
      Serial.println("EVT: SEC_INFO_REQUEST");
      break;

    case BLE_GAP_EVT_AUTH_STATUS:
    {
      ble_gap_evt_auth_status_t* s = &evt->evt.gap_evt.params.auth_status;
      Serial.printf("EVT: AUTH_STATUS auth_status=0x%02X error_src=%u bonded=%d lesc=%d\n",
                    s->auth_status, s->error_src, s->bonded, s->lesc);
      break;
    }

    case BLE_GAP_EVT_CONN_SEC_UPDATE:
    {
      ble_gap_conn_sec_t* sec = &evt->evt.gap_evt.params.conn_sec_update.conn_sec;
      Serial.printf("EVT: CONN_SEC_UPDATE sec_mode=%d%d enc_size=%u\n",
                    sec->sec_mode.sm, sec->sec_mode.lv, sec->encr_key_size);
      break;
    }

    case BLE_GAP_EVT_CONN_PARAM_UPDATE_REQUEST:
    {
      ble_gap_evt_conn_param_update_request_t* p =
        &evt->evt.gap_evt.params.conn_param_update_request;
      Serial.printf("EVT: CONN_PARAM_UPDATE_REQUEST min=%u max=%u latency=%u timeout=%u\n",
                    p->conn_params.min_conn_interval,
                    p->conn_params.max_conn_interval,
                    p->conn_params.slave_latency,
                    p->conn_params.conn_sup_timeout);
      break;
    }

    case BLE_GAP_EVT_CONN_PARAM_UPDATE:
    {
      ble_gap_conn_params_t* p = &evt->evt.gap_evt.params.conn_param_update.conn_params;
      Serial.printf("EVT: CONN_PARAM_UPDATE min=%u max=%u latency=%u timeout=%u\n",
                    p->min_conn_interval, p->max_conn_interval,
                    p->slave_latency, p->conn_sup_timeout);
      break;
    }

    case BLE_GATTC_EVT_PRIM_SRVC_DISC_RSP:
      Serial.println("EVT: GATTC_PRIM_SRVC_DISC_RSP");
      break;

    case BLE_GATTC_EVT_CHAR_DISC_RSP:
    {
      ble_gattc_evt_char_disc_rsp_t* rsp = &evt->evt.gattc_evt.params.char_disc_rsp;
      Serial.printf("EVT: CHAR_DISC_RSP count=%u\n", rsp->count);
      for (uint16_t i = 0; i < rsp->count; i++) {
        Serial.printf("  char[%u] handle=%u uuid=0x%04X props=0x%02X\n",
                      i, rsp->chars[i].handle_value,
                      rsp->chars[i].uuid.uuid,
                      rsp->chars[i].char_props.notify ? 0x10 : 0);
        // Track notify-capable characteristics
        if (rsp->chars[i].char_props.notify && report_char_count < MAX_REPORT_CHARS) {
          // value handle is handle_value, CCCD is typically handle_value+1
          report_chars[report_char_count].value_handle = rsp->chars[i].handle_value;
          report_chars[report_char_count].cccd_handle = 0; // will be found in desc discovery
          report_chars[report_char_count].cccd_enabled = false;
          snprintf(report_chars[report_char_count].description, 24, "char_h=%u", rsp->chars[i].handle_value);
          report_char_count++;
        }
      }
      break;
    }

    case BLE_GATTC_EVT_DESC_DISC_RSP:
    {
      ble_gattc_evt_desc_disc_rsp_t* rsp =
        &evt->evt.gattc_evt.params.desc_disc_rsp;
      Serial.printf("EVT: DESC_DISC_RSP count=%u\n", rsp->count);
      for (uint16_t i = 0; i < rsp->count; i++) {
        Serial.printf("  desc[%u] handle=%u uuid=0x%04X type=%u\n",
                      i, rsp->descs[i].handle,
                      rsp->descs[i].uuid.uuid,
                      rsp->descs[i].uuid.type);
        // Track CCCD (0x2902) — read its current value
        if (rsp->descs[i].uuid.uuid == 0x2902 && rsp->descs[i].uuid.type == BLE_UUID_TYPE_BLE) {
          uint16_t cccd_h = rsp->descs[i].handle;
          Serial.printf("    -> CCCD handle=%u, reading...\n", cccd_h);
          sd_ble_gattc_read(central_conn_handle, cccd_h, 0);

          // Associate CCCD with its report characteristic (CCCD handle = value handle + 1)
          for (uint8_t j = 0; j < report_char_count; j++) {
            if (report_chars[j].cccd_handle == 0 &&
                report_chars[j].value_handle == cccd_h - 1) {
              report_chars[j].cccd_handle = cccd_h;
            }
          }
        }
        if (rsp->descs[i].uuid.uuid == 0x2908 && rsp->descs[i].uuid.type == BLE_UUID_TYPE_BLE) {
          Serial.printf("    -> Report Reference handle=%u, reading...\n", rsp->descs[i].handle);
          sd_ble_gattc_read(central_conn_handle, rsp->descs[i].handle, 0);
        }
      }
      break;
    }

    case BLE_GATTC_EVT_TIMEOUT:
      Serial.println("EVT: GATTC_TIMEOUT");
      break;

    case BLE_GATTC_EVT_WRITE_RSP:
    {
      ble_gattc_evt_write_rsp_t* rsp = &evt->evt.gattc_evt.params.write_rsp;
      Serial.printf("EVT: WRITE_RSP handle=%u len=%u\n", rsp->handle, rsp->len);

      // After CCCD write, read back to confirm
      for (uint8_t j = 0; j < report_char_count; j++) {
        if (rsp->handle == report_chars[j].cccd_handle) {
          Serial.printf("  CCCD write confirmed for %s, reading back...\n",
                        report_chars[j].description);
          sd_ble_gattc_read(central_conn_handle, report_chars[j].cccd_handle, 0);
        }
      }
      break;
    }

    case BLE_GATTC_EVT_READ_RSP:
    {
      ble_gattc_evt_read_rsp_t* rsp = &evt->evt.gattc_evt.params.read_rsp;
      Serial.printf("EVT: READ_RSP handle=%u offset=%u len=%u data=", rsp->handle, rsp->offset, rsp->len);
      for (uint16_t i = 0; i < rsp->len && i < 16; i++) {
        Serial.printf("%02X ", rsp->data[i]);
      }
      Serial.println();

      // Check if this is a CCCD read
      for (uint8_t j = 0; j < report_char_count; j++) {
        if (rsp->handle == report_chars[j].cccd_handle) {
          if (rsp->len == 2 && rsp->data[0] == 0x00 && rsp->data[1] == 0x00) {
            // CCCD disabled, enable notifications
            Serial.printf("  CCCD=0x0000 for %s, enabling notifications...\n",
                          report_chars[j].description);
            uint16_t cccd_val = 0x0001;
            ble_gattc_write_params_t wp = {};
            wp.handle = report_chars[j].cccd_handle;
            wp.len = 2;
            wp.p_value = (uint8_t*)&cccd_val;
            wp.write_op = BLE_GATT_OP_WRITE_REQ;
            uint32_t err = sd_ble_gattc_write(central_conn_handle, &wp);
            Serial.printf("  CCCD WRITE_REQ err=%lu\n", err);
          } else if (rsp->len == 2 && rsp->data[0] == 0x01 && rsp->data[1] == 0x00) {
            Serial.printf("  CCCD=0x0001 for %s (already enabled)\n",
                          report_chars[j].description);
            report_chars[j].cccd_enabled = true;

            // MT750S-style quirk workaround: if fresh pairing, reconnect
            if (need_reconnect_after_cccd) {
              // Check if ALL CCCDs are enabled before reconnecting
              bool all_enabled = true;
              for (uint8_t k = 0; k < report_char_count; k++) {
                if (!report_chars[k].cccd_enabled) {
                  all_enabled = false;
                  break;
                }
              }
              if (all_enabled) {
                need_reconnect_after_cccd = false;
                Serial.println("  Quirk workaround: all CCCDs enabled, disconnecting for reconnect...");
                Bluefruit.disconnect(central_conn_handle);
              }
            }
          }
        }
      }

      // Report Reference descriptor read — shows Report ID and Report Type
      // Report Type: 1=Input, 2=Output, 3=Feature
      // Report ID: the ID used in the report payload
      if (rsp->len >= 2) {
        // Check if this handle is a Report Reference (0x2908)
        // We logged it above; just display the values
        Serial.printf("  (if Report Reference: Report ID=%u, Report Type=%u)\n",
                      rsp->data[0], rsp->data[1]);
      }
      break;
    }

    case BLE_GATTC_EVT_HVX:
    {
      ble_gattc_evt_hvx_t* hvx = &evt->evt.gattc_evt.params.hvx;

      // Log first 30 notifications with full data
      if (hvx_log_count < 30) {
        Serial.printf("EVT: HVX handle=%u type=%u len=%u data=",
                      hvx->handle, hvx->type, hvx->len);
        for (uint16_t i = 0; i < hvx->len && i < 16; i++) {
          Serial.printf("%02X ", hvx->data[i]);
        }
        Serial.println();
        hvx_log_count++;
      }

      if (hvx->type == BLE_GATT_HVX_NOTIFICATION)
      {
        central_rx_count++;
        digitalWrite(LED_BUILTIN, LOW);

        // Try to decode as keyboard report
        // Standard HID Keyboard Report (no Report ID):
        //   byte 0: modifier (Ctrl/Shift/Alt/GUI bits)
        //   byte 1: reserved (0x00)
        //   bytes 2-7: keycodes (up to 6 keys)
        //
        // With Report ID:
        //   byte 0: Report ID
        //   byte 1: modifier
        //   byte 2: reserved
        //   bytes 3-8: keycodes

        uint8_t* data = hvx->data;
        uint8_t len = hvx->len;

        // Determine if Report ID is present based on length
        // Standard keyboard: 8 bytes without Report ID, 9 bytes with
        uint8_t report_id = 0;
        uint8_t modifier_offset = 0;
        uint8_t keycode_offset = 2;

        if (len == 8) {
          // No Report ID — standard 8-byte keyboard report
          modifier_offset = 0;
          keycode_offset = 2;
        } else if (len == 9) {
          // Report ID + 8-byte keyboard report
          report_id = data[0];
          modifier_offset = 1;
          keycode_offset = 3;
        } else if (len >= 3 && len <= 20) {
          // Could be Consumer Control or other report
          // Try to identify by handle or Report ID
          report_id = data[0];
          modifier_offset = 1;
          keycode_offset = 3;

          // Log as potential consumer control
          if (hvx_log_count <= 30) {
            Serial.printf("  -> Possible Consumer/System report (len=%u, id=%u)\n", len, report_id);
          }
        }

        // Decode and relay keyboard report
        if (len == 8 || (len == 9 && report_id == 1) || (len >= 9 && modifier_offset > 0))
        {
          uint8_t modifier = data[modifier_offset];
          uint8_t keycodes[6] = {0};
          uint8_t n_keys = (len - keycode_offset < 6) ? (len - keycode_offset) : 6;
          memcpy(keycodes, &data[keycode_offset], n_keys);

          // Log decoded keys (first 10 reports)
          if (hvx_log_count <= 10) {
            Serial.printf("  KB: mod=0x%02X keys=", modifier);
            for (uint8_t k = 0; k < 6; k++) {
              if (keycodes[k]) Serial.printf("%02X ", keycodes[k]);
              else Serial.print("-- ");
            }
            Serial.println();
          }

          // Relay to PC
          if (periph_conn_handle != BLE_CONN_HANDLE_INVALID) {
            hid_keyboard_report_t kr = {};
            kr.modifier = modifier;
            memcpy(kr.keycode, keycodes, 6);

            bool ok = outputHid.keyboardReport(&kr);
            if (ok) periph_tx_ok++;
            else    periph_tx_fail++;

            last_modifier = modifier;
            memcpy(last_keycodes, keycodes, 6);
          }
        }
      }
      break;
    }

    default:
      if (evt_id != BLE_GAP_EVT_ADV_REPORT &&
          evt_id != BLE_GATTS_EVT_WRITE &&
          evt_id != BLE_GAP_EVT_RSSI_CHANGED)
      {
        Serial.printf("EVT: 0x%04X\n", evt_id);
      }
      break;
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.printf("Input: Disconnected, reason=0x%02X\n", reason);
  central_conn_handle = BLE_CONN_HANDLE_INVALID;
}

// --- Peripheral callbacks ---

void periph_connect_callback(uint16_t conn_handle)
{
  periph_conn_handle = conn_handle;
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  conn->monitorRssi();
  Serial.println("Output: PC connected");
}

void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.printf("Output: PC disconnected, reason=0x%02X\n", reason);
  periph_conn_handle = BLE_CONN_HANDLE_INVALID;
}

// --- Keyboard report callback (Boot Protocol path) ---

void keyboard_report_callback(hid_keyboard_report_t* report)
{
  // Legacy callback path (Boot Protocol devices)
  central_rx_count++;
  digitalWrite(LED_BUILTIN, LOW);

  if (hvx_log_count < 10) {
    Serial.printf("KB CB: mod=0x%02X keys=", report->modifier);
    for (uint8_t k = 0; k < 6; k++) {
      if (report->keycode[k]) Serial.printf("%02X ", report->keycode[k]);
      else Serial.print("-- ");
    }
    Serial.println();
    hvx_log_count++;
  }

  // Relay to PC
  if (periph_conn_handle != BLE_CONN_HANDLE_INVALID) {
    bool ok = outputHid.keyboardReport(report);
    if (ok) periph_tx_ok++;
    else    periph_tx_fail++;
  }
}

// --- Main loop ---

void loop()
{
  // D7 pairing button: 3-second long press
  if (digitalRead(D7) == LOW) {
    uint32_t press_start = millis();
    while (digitalRead(D7) == LOW) {
      if (millis() - press_start >= 3000) {
        Serial.println("D7 long press: entering PC pairing mode...");
        Bluefruit.Advertising.stop();
        delay(100);
        Bluefruit.Periph.clearBonds();
        Serial.println("Peripheral bonds cleared. Restarting advertising.");
        startAdv();
        while (digitalRead(D7) == LOW) {
          sd_app_evt_wait();
        }
        Serial.println("Pairing mode active. Pair from PC now.");
        break;
      }
      sd_app_evt_wait();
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
  Serial.printf("  RX=%lu  TX_OK=%lu  TX_FAIL=%lu\n",
                central_rx_count, periph_tx_ok, periph_tx_fail);

  Serial.printf("  Report chars: %u discovered\n", report_char_count);
  for (uint8_t i = 0; i < report_char_count; i++) {
    Serial.printf("    [%u] %s: value_h=%u cccd_h=%u enabled=%d\n",
                  i, report_chars[i].description,
                  report_chars[i].value_handle,
                  report_chars[i].cccd_handle,
                  report_chars[i].cccd_enabled ? 1 : 0);
  }

  // Connection info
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
