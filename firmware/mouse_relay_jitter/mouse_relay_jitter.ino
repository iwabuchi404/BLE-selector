/*********************************************************************
 * BLE HID Mouse Relay PoC - Jitter & Drop Measurement
 *
 * Measures:
 * - Central receive count vs Peripheral send success count (drop detection)
 * - Report inter-arrival interval statistics (min/max/avg/p95/p99)
 * - Per-report forwarding latency (callback entry -> mouseReport return)
 *
 * BANDWIDTH setting is selectable via #define below.
 * Build twice (MAX and NORMAL) and compare logs.
 *
 * Logi POP mouse --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// === BANDWIDTH SETTING — change here and rebuild ===
// #define BW_SETTING BANDWIDTH_MAX
#define BW_SETTING BANDWIDTH_NORMAL

// --- Central (input) ---
BLEClientHidAdafruit inputHid;

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// Connection handles
uint16_t central_conn_handle = BLE_CONN_HANDLE_INVALID;
volatile bool fresh_pairing_in_progress = false;  // set on SEC_PARAMS_REQUEST, cleared after reconnect
volatile bool need_reconnect_after_cccd = false;  // MT750S quirk: fresh pair needs reconnect
uint16_t hvx_log_count = 0;  // for BLE_GATTC_EVT_HVX debug logging
uint16_t periph_conn_handle  = BLE_CONN_HANDLE_INVALID;

// Report Map dump state
uint16_t report_map_handle = 0;
uint16_t report_map_offset = 0;
bool     report_map_done = false;
bool     cccd_write_pending = false;
uint8_t  report_map_buf[512];
uint16_t report_map_len = 0;

// --- Counters ---
volatile uint32_t central_rx_count   = 0;  // reports received from mouse
volatile uint32_t periph_tx_ok       = 0;  // mouseReport() returned true
volatile uint32_t periph_tx_fail     = 0;  // mouseReport() returned false

// --- Inter-arrival interval statistics (Central side) ---
// Ring buffer of recent inter-arrival times in microseconds
#define INTERVAL_BUF_SIZE 256
static uint32_t interval_buf[INTERVAL_BUF_SIZE];
static uint8_t  interval_head = 0;
static bool     interval_wrapped = false;
static uint32_t last_rx_micros = 0;

// --- Per-report forwarding latency (microseconds) ---
// Now measures: callback entry -> mouseReport() return in loop()
#define LATENCY_BUF_SIZE 256
static uint32_t latency_buf[LATENCY_BUF_SIZE];
static uint8_t  latency_head = 0;
static bool     latency_wrapped = false;

// --- Asynchronous report queue (accumulator + single-slot) ---
// MT750S sends 12-bit X/Y, but hid_mouse_report_t is 8-bit.
// Accumulate 12-bit deltas, send in 8-bit chunks (-127..+127) per loop().
// Wheel/Pan are sent only on the first chunk to avoid multiplying.
static int32_t  pending_x = 0;
static int32_t  pending_y = 0;
static int32_t  pending_wheel = 0;
static int32_t  pending_pan = 0;
static uint8_t  current_buttons = 0;
static volatile bool      rq_valid = false;
static volatile uint32_t  rq_enqueue_count = 0;
static volatile uint32_t  rq_overwritten = 0;  // replaced before loop sent
static volatile uint32_t  rq_enqueue_time = 0;

static void rqEnqueueAccum(int16_t x12, int16_t y12, int8_t wheel, int8_t pan, uint8_t buttons, uint32_t ts)
{
  pending_x += x12;
  pending_y += y12;
  pending_wheel += wheel;
  pending_pan += pan;
  current_buttons = buttons;
  if (rq_valid) rq_overwritten++;
  rq_enqueue_time = ts;
  rq_valid = true;
  rq_enqueue_count++;
}

// --- Forward declarations ---
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status);
void startHogpSetup(uint16_t conn_handle);
void ble_event_callback(ble_evt_t* evt);
void mouse_report_callback(hid_mouse_report_t* report);
void periph_connect_callback(uint16_t conn_handle);
void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason);
void startAdv(void);
void printStats(void);

// --- Setup ---

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);

  Serial.println("BLE HID Mouse Relay - Jitter & Drop Measurement");
#if BW_SETTING == BANDWIDTH_MAX
  Serial.println("BANDWIDTH: MAX");
#else
  Serial.println("BANDWIDTH: NORMAL");
#endif
  Serial.println("------------------------------------------------\n");

  Bluefruit.configPrphBandwidth(BW_SETTING);
  Bluefruit.begin(1, 1);

  // Bond clearing disabled for CCCD persistence investigation.
  // Central (MT750S) bonds: keep for reconnection stability
  // Peripheral (PC) bonds: keep for PC reconnection
  // Bluefruit.Central.clearBonds();
  // Bluefruit.Periph.clearBonds();

  // Enable BLE_GAP_OPT_COMPAT_MODE_1 for old BLE peripherals (e.g. Rapoo MT750S)
  // that cannot handle CONNECT_IND with WinOffset=0.
  // Must be set before any connection is initiated.
  ble_opt_t opt = {};
  opt.gap_opt.compat_mode_1.enable = 1;
  uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
  Serial.printf("compat_mode_1: %lu (0=NRF_SUCCESS)\n", err);

  Bluefruit.setName("BLE Mouse Relay");

  // --- Peripheral (output) setup ---
  // Tight interval for low latency, longer supervision timeout for stability.
  // Default supervision timeout is often 6s (6000ms); bump to reduce 0x08 drops
  // when multi-role scheduling delays Peripheral connection events.
  Bluefruit.Periph.setConnInterval(6, 12);              // 7.5-15ms
  Bluefruit.Periph.setConnSlaveLatency(0);              // no latency (HID needs responsiveness)
  Bluefruit.Periph.setConnSupervisionTimeoutMS(10000);  // 10s — generous, avoids spurious 0x08
  Bluefruit.setTxPower(4);

  Bluefruit.Periph.setConnectCallback(periph_connect_callback);
  Bluefruit.Periph.setDisconnectCallback(periph_disconnect_callback);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();

  // External pairing button on D7 (silkscreen "111" = P1.12, active LOW with pullup).
  // 3-second long press clears Peripheral bonds and restarts advertising
  // for PC re-pairing. D7 is Serial1 RX but we use USB Serial, so it's available.
  pinMode(D7, INPUT_PULLUP);

  startAdv();

  // --- Central (input) setup ---
  inputHid.begin();
  inputHid.setMouseReportCallback(mouse_report_callback);

  Bluefruit.Central.setConnectCallback(connect_callback);
  Bluefruit.Central.setDisconnectCallback(disconnect_callback);
  Bluefruit.Security.setSecuredCallback(connection_secured_callback);
  Bluefruit.Security.setPairCompleteCallback(pair_complete_callback);
  Bluefruit.setEventCallback(ble_event_callback);

  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  // Filter removed — scan_callback checks for HID UUID 0x1812 manually
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  Serial.println("Advertising as HID mouse to PC");
  Serial.println("Scanning for input HID device...");
  Serial.println("Hold D3 button for 3s to enter PC pairing mode.\n");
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
      // 128-bit UUID — check for HID service UUID
      // HID UUID = 0x1812 expanded: 00001812-0000-1000-8000-00805F9B34FB
      // Little-endian bytes: 12 18 00 00 10 00 80 00 00 80 5F 9B 34 FB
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

  // Only log HID devices to reduce noise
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
  // compat_mode_1 keeps the link alive; now proceed with pairing
  Serial.println("Input: Requesting pairing (pair-first)");
  if (!conn->requestPairing())
  {
    Serial.println("Input: requestPairing() returned false");
  }
}

void startHogpSetup(uint16_t conn_handle)
{
  Serial.println("Input: Starting HOGP setup");

  // Now do HID service discovery after encryption is established
  Serial.print("Discovering HID Service ... ");
  if (inputHid.discover(conn_handle))
  {
    Serial.println("Found it");

    // --- Descriptor discovery for Report characteristic (handle=29) ---
    // Discover descriptors in a range after handle=29
    // to find CCCD (0x2902) and Report Reference (0x2908)
    {
      ble_gattc_handle_range_t range = {};
      range.start_handle = 30;   // after Report characteristic value
      range.end_handle = 42;     // cover several handles
      uint32_t err = sd_ble_gattc_descriptors_discover(conn_handle, &range);
      Serial.printf("Descriptor discover (30-42) err=%lu\n", err);
    }

    // Reset HVX log counter for new connection
    hvx_log_count = 0;

    Serial.println("Input: Waiting for descriptor discovery results...\n");

    // Reset stats on new secure connection
    central_rx_count = 0;
    periph_tx_ok     = 0;
    periph_tx_fail   = 0;
    interval_head    = 0;
    interval_wrapped = false;
    latency_head     = 0;
    latency_wrapped  = false;
    last_rx_micros   = 0;
  }
  else
  {
    Serial.println("Found NONE after secured");
    // Don't disconnect immediately — keep link for debugging
  }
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
    Serial.println("Input: Secured callback but not secured, retrying pairing");
    conn->requestPairing();
    return;
  }

  // If fresh pairing is in progress, wait for AUTH_STATUS before HOGP setup
  if (fresh_pairing_in_progress)
  {
    Serial.println("Input: Secured (fresh pairing), waiting for AUTH_STATUS before HOGP setup...");
    return;
  }

  // Existing bond reconnection — safe to start HOGP setup immediately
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

  // Only handle Central (input) connections
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL)
  {
    return;
  }

  fresh_pairing_in_progress = false;

  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded())
  {
    Serial.println("Input: AUTH_STATUS success, bonded. Starting HOGP setup after event-pump delay...");
    // Pump SoftDevice events for ~100ms instead of blocking delay()
    uint32_t start = millis();
    while (millis() - start < 100) {
      sd_app_evt_wait();
    }
    // Mark that we need a reconnect after CCCD setup (MT750S fresh-pair quirk)
    need_reconnect_after_cccd = true;
    startHogpSetup(conn_handle);
  }
  else
  {
    Serial.printf("Input: AUTH_STATUS failed or not bonded (status=0x%02X)\n", auth_status);
  }
}

// SoftDevice event callback for debugging MT750s connection issues
void ble_event_callback(ble_evt_t* evt)
{
  uint16_t evt_id = evt->header.evt_id;

  switch (evt_id)
  {
    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      Serial.println("EVT: SEC_PARAMS_REQUEST");
      fresh_pairing_in_progress = true;  // fresh pairing, wait for AUTH_STATUS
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
      Serial.println("EVT: GATTC_CHAR_DISC_RSP");
      break;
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
      Serial.printf("EVT: WRITE_RSP handle=%u len=%u data=", rsp->handle, rsp->len);
      for (uint16_t i = 0; i < rsp->len && i < 8; i++) {
        Serial.printf("%02X ", rsp->data[i]);
      }
      Serial.println();

      // If CCCD write succeeded, read back to confirm
      if (rsp->handle == 30) {
        Serial.println("  CCCD write confirmed, reading back...");
        sd_ble_gattc_read(central_conn_handle, 30, 0);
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

      // If CCCD read returned 0x0000, enable notifications with WRITE_REQ
      if (rsp->handle == 30 && rsp->len == 2 && rsp->data[0] == 0x00 && rsp->data[1] == 0x00) {
        Serial.println("  CCCD=0x0000, enabling notifications with WRITE_REQ...");
        uint16_t cccd_val = 0x0001;
        ble_gattc_write_params_t wp = {};
        wp.handle = 30;
        wp.len = 2;
        wp.p_value = (uint8_t*)&cccd_val;
        wp.write_op = BLE_GATT_OP_WRITE_REQ;
        uint32_t err = sd_ble_gattc_write(central_conn_handle, &wp);
        Serial.printf("  CCCD WRITE_REQ err=%lu\n", err);
      }

      // MT750S quirk workaround: after fresh pairing, CCCD=0x0001 (either persisted
      // or just-written) does NOT activate HVX notifications within the same session.
      // Reconnecting with the now-bonded CCCD=0x0001 restores HVX correctly.
      if (rsp->handle == 30 && rsp->len == 2 && rsp->data[0] == 0x01 && rsp->data[1] == 0x00) {
        if (need_reconnect_after_cccd) {
          need_reconnect_after_cccd = false;
          Serial.println("  MT750S quirk: fresh pair CCCD=0x0001 confirmed, disconnecting for reconnect...");
          Bluefruit.disconnect(central_conn_handle);
        }
      }
      break;
    }
    case BLE_GATTC_EVT_HVX:
    {
      ble_gattc_evt_hvx_t* hvx = &evt->evt.gattc_evt.params.hvx;

      // Log first 20 notifications with handle to see which characteristic sends data
      if (hvx_log_count < 20) {
        Serial.printf("EVT: HVX handle=%u type=%u len=%u data[0..5]=%02X %02X %02X %02X %02X %02X\n",
                      hvx->handle, hvx->type, hvx->len,
                      hvx->len > 0 ? hvx->data[0] : 0,
                      hvx->len > 1 ? hvx->data[1] : 0,
                      hvx->len > 2 ? hvx->data[2] : 0,
                      hvx->len > 3 ? hvx->data[3] : 0,
                      hvx->len > 4 ? hvx->data[4] : 0,
                      hvx->len > 5 ? hvx->data[5] : 0);
        hvx_log_count++;
      }

      // MT750s Report Protocol mouse data on handle=29 (6 bytes, no Report ID)
      // Format from Report Map:
      //   byte 0: buttons (5 bits) + padding (3 bits)
      //   bytes 1-3: X(12 bits) + Y(12 bits) packed little-endian
      //   byte 4: wheel (signed 8-bit)
      //   byte 5: AC Pan (signed 8-bit)
      if (hvx->handle == 29 && hvx->type == BLE_GATT_HVX_NOTIFICATION && hvx->len >= 6)
      {
        uint8_t buttons = hvx->data[0] & 0x1F;  // 5 buttons

        // X and Y are 12-bit signed, packed into 3 bytes LE
        uint32_t xy = (uint32_t)hvx->data[1] | ((uint32_t)hvx->data[2] << 8) | ((uint32_t)hvx->data[3] << 16);
        int16_t x12 = (int16_t)(xy & 0xFFF);      // 12-bit
        if (x12 & 0x800) x12 |= 0xF000;           // sign extend
        int16_t y12 = (int16_t)((xy >> 12) & 0xFFF);
        if (y12 & 0x800) y12 |= 0xF000;           // sign extend

        int8_t wheel = (int8_t)hvx->data[4];
        int8_t pan   = (int8_t)hvx->data[5];

        // Record inter-arrival interval and RX count (same as mouse_report_callback)
        uint32_t cb_enter = micros();
        if (last_rx_micros > 0) {
          uint32_t dt = cb_enter - last_rx_micros;
          interval_buf[interval_head] = dt;
          interval_head = (interval_head + 1) % INTERVAL_BUF_SIZE;
          if (interval_head == 0) interval_wrapped = true;
        }
        last_rx_micros = cb_enter;
        central_rx_count++;

        // Accumulate 12-bit deltas, send in 8-bit chunks from loop()
        rqEnqueueAccum(x12, y12, wheel, pan, buttons, cb_enter);

        digitalWrite(LED_BUILTIN, LOW);
      }
      break;
    }
    default:
      // Only log non-common events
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

// --- Mouse report callback ---

void mouse_report_callback(hid_mouse_report_t* report)
{
  // Legacy callback path (Boot Protocol devices like Logi POP)
  // 8-bit X/Y directly, no accumulator needed
  uint32_t cb_enter = micros();

  // Record inter-arrival interval
  if (last_rx_micros > 0)
  {
    uint32_t dt = cb_enter - last_rx_micros;
    interval_buf[interval_head] = dt;
    interval_head = (interval_head + 1) % INTERVAL_BUF_SIZE;
    if (interval_head == 0) interval_wrapped = true;
  }
  last_rx_micros = cb_enter;

  central_rx_count++;

  // Accumulate 8-bit deltas directly
  rqEnqueueAccum(report->x, report->y, report->wheel, report->pan, report->buttons, cb_enter);

  digitalWrite(LED_BUILTIN, LOW);
}

// --- Statistics helpers ---

// Simple sort for small arrays (insertion sort on a copy)
static void sortBuf(const uint32_t* src, uint8_t n, uint32_t* dst)
{
  for (uint8_t i = 0; i < n; i++) dst[i] = src[i];
  for (uint8_t i = 1; i < n; i++)
  {
    uint32_t key = dst[i];
    int8_t j = i - 1;
    while (j >= 0 && dst[j] > key)
    {
      dst[j + 1] = dst[j];
      j--;
    }
    dst[j + 1] = key;
  }
}

static void printPercentiles(const char* label, const uint32_t* buf,
                             uint8_t head, bool wrapped)
{
  uint16_t count = wrapped ? INTERVAL_BUF_SIZE : head;
  if (count == 0)
  {
    Serial.printf("%s: no samples yet\n", label);
    return;
  }

  // Copy ring buffer into a contiguous array, then sort
  static uint32_t sorted[INTERVAL_BUF_SIZE];
  uint16_t start = wrapped ? head : 0;
  for (uint16_t i = 0; i < count; i++)
    sorted[i] = buf[(start + i) % INTERVAL_BUF_SIZE];

  // Insertion sort
  for (uint16_t i = 1; i < count; i++)
  {
    uint32_t key = sorted[i];
    int32_t j = i - 1;
    while (j >= 0 && sorted[j] > key)
    {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  uint32_t sum = 0;
  for (uint16_t i = 0; i < count; i++) sum += sorted[i];
  uint32_t avg = sum / count;

  uint16_t p50_idx = count / 2;
  uint16_t p95_idx = (count * 95) / 100;
  uint16_t p99_idx = (count * 99) / 100;
  if (p95_idx >= count) p95_idx = count - 1;
  if (p99_idx >= count) p99_idx = count - 1;

  Serial.printf("%s: n=%u  min=%lu  p50=%lu  p95=%lu  p99=%lu  max=%lu  avg=%lu (us)\n",
                label, count,
                sorted[0],
                sorted[p50_idx],
                sorted[p95_idx],
                sorted[p99_idx],
                sorted[count - 1],
                avg);
}

// --- Main loop ---

void loop()
{
  // --- D7 pairing button: 3-second long press clears Peripheral bonds ---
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
        // Wait for button release
        while (digitalRead(D7) == LOW) {
          sd_app_evt_wait();
        }
        Serial.println("Pairing mode active. Pair from PC now.");
        break;
      }
      sd_app_evt_wait();
    }
  }

  // --- Send accumulated movement to PC in 8-bit chunks ---
  // pending_x/y are 12-bit accumulated deltas.
  // Each loop iteration sends one 8-bit chunk (-127..+127).
  // Wheel/Pan are sent only on the first chunk to avoid multiplying.
  if (rq_valid && periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    // Clamp X/Y to ±127 for this chunk
    int8_t tx_x = (int8_t)(pending_x > 127 ? 127 : (pending_x < -128 ? -128 : pending_x));
    int8_t tx_y = (int8_t)(pending_y > 127 ? 127 : (pending_y < -128 ? -128 : pending_y));

    // Wheel/Pan: send accumulated value clamped, then clear
    int8_t tx_wheel = 0;
    int8_t tx_pan = 0;
    if (pending_wheel != 0) {
      tx_wheel = (int8_t)(pending_wheel > 127 ? 127 : (pending_wheel < -128 ? -128 : pending_wheel));
      pending_wheel -= tx_wheel;
    }
    if (pending_pan != 0) {
      tx_pan = (int8_t)(pending_pan > 127 ? 127 : (pending_pan < -128 ? -128 : pending_pan));
      pending_pan -= tx_pan;
    }

    // Subtract sent amount from pending
    pending_x -= tx_x;
    pending_y -= tx_y;

    // If pending is now zero, consume the slot
    bool last_chunk = (pending_x == 0 && pending_y == 0 && pending_wheel == 0 && pending_pan == 0);
    uint32_t enq_ts = rq_enqueue_time;
    if (last_chunk) rq_valid = false;

    hid_mouse_report_t r = {};
    r.buttons = current_buttons;
    r.x = tx_x;
    r.y = tx_y;
    r.wheel = tx_wheel;
    r.pan = tx_pan;

    uint32_t send_start = micros();
    bool ok = outputHid.mouseReport(&r);
    uint32_t send_end = micros();

    if (ok) periph_tx_ok++;
    else    periph_tx_fail++;

    // End-to-end latency: enqueue time -> mouseReport() return (last chunk only)
    if (last_chunk) {
      uint32_t e2e_us = send_end - enq_ts;
      latency_buf[latency_head] = e2e_us;
      latency_head = (latency_head + 1) % LATENCY_BUF_SIZE;
      if (latency_head == 0) latency_wrapped = true;
    }
  }

  // LED off after brief flash
  static uint32_t last_led = 0;
  if (digitalRead(LED_BUILTIN) == LOW && (millis() - last_led > 10))
  {
    digitalWrite(LED_BUILTIN, HIGH);
  }
  if (digitalRead(LED_BUILTIN) == LOW) last_led = millis();

  // Print stats every 5 seconds
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000)
  {
    last_stats = millis();
    printStats();
  }
}

void printStats(void)
{
  Serial.printf("\n--- t=%lu ms ---\n", millis());

  // Per-window counts (guard against reconnection resets that zero counters)
  static uint32_t prev_rx = 0, prev_ok = 0, prev_fail = 0;
  uint32_t cur_rx = central_rx_count, cur_ok = periph_tx_ok, cur_fail = periph_tx_fail;
  uint32_t win_rx   = (cur_rx >= prev_rx)   ? (cur_rx - prev_rx)   : cur_rx;
  uint32_t win_ok   = (cur_ok >= prev_ok)   ? (cur_ok - prev_ok)   : cur_ok;
  uint32_t win_fail = (cur_fail >= prev_fail) ? (cur_fail - prev_fail) : cur_fail;

  // Drop detection (per-window)
  Serial.printf("  RX=%lu  TX_OK=%lu  TX_FAIL=%lu  drops=%lu  (total: RX=%lu OK=%lu FAIL=%lu)\n",
                win_rx, win_ok, win_fail, win_rx - win_ok,
                central_rx_count, periph_tx_ok, periph_tx_fail);

  // Queue stats (single-slot: overwritten = replaced before loop sent)
  Serial.printf("  queue: enqueued=%lu  overwritten=%lu  pending=%s\n",
                rq_enqueue_count, rq_overwritten,
                rq_valid ? "yes" : "no");

  // Inter-arrival interval (Central side jitter)
  printPercentiles("  inter-arrival",
                   interval_buf, interval_head, interval_wrapped);

  // End-to-end latency (callback enqueue -> mouseReport return)
  printPercentiles("  e2e-latency",
                   latency_buf, latency_head, latency_wrapped);

  // Reset per-window buffers
  interval_head    = 0;
  interval_wrapped = false;
  latency_head     = 0;
  latency_wrapped  = false;
  prev_rx   = cur_rx;
  prev_ok   = cur_ok;
  prev_fail = cur_fail;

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
