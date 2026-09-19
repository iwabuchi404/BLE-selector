/*********************************************************************
 * BLE HID Dual Mouse Relay - Phase 1 Step 1 PoC
 *
 * POP Mouse + Rapoo MT750S --BLE Central x2--> XIAO --BLE Periph--> PC
 *
 * 構成方針（phase1-design.md 案B/ハイブリッド）:
 * - POP: BLEClientHidAdafruit（Boot Mouse、実績経路）
 * - MT750S: raw HVX + 自前12bit decode（quirk込み実績経路）
 * - 出力は共有single-slot accumulator → PCへmouseReport
 *
 * MT750S quirk:
 * - BLE_GAP_OPT_COMPAT_MODE_1（WinOffset=0非互換）
 * - fresh-pair後はCCCD=0x0001確認後に自動切断→再接続
 * - Report handle 29 / CCCD 30 は現状固定（動的探索はPhase 1-D）
 *
 * 注意: BLEClientHidAdafruitは1インスタンス=1接続。
 * POP用とMT750S用で使い分ける（MT750Sはdiscover呼び出しのみ使用）。
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// --- Central (inputs) ---
// ライブラリインスタンスはPOP専用に1個だけ使う。
// 2個目のbegin()がハング要因の疑いのため、MT750Sはraw GATTのみで扱う。
BLEClientHidAdafruit popHid;   // POP専用

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// デバイス識別
enum InputKind : uint8_t { KIND_UNKNOWN = 0, KIND_POP, KIND_MT750S };

struct InputDev {
  InputKind kind = KIND_UNKNOWN;
  uint16_t  conn_handle = BLE_CONN_HANDLE_INVALID;
  bool      fresh_pairing = false;  // SEC_PARAMS_REQUEST後〜AUTH_STATUS確定まで
  bool      need_reconnect_after_cccd = false;  // MT750S quirk
  uint32_t  rx_count = 0;
};

static InputDev inputs[2];  // [0]=POP, [1]=MT750S（kindで判定、順序固定しない）
static uint16_t periph_conn_handle = BLE_CONN_HANDLE_INVALID;

// MT750S用raw状態（単一MT750S前提）
static uint16_t hvx_log_count = 0;

// --- 共有accumulator + single-slot（Phase 0.5確定方式） ---
static int32_t  pending_x = 0;
static int32_t  pending_y = 0;
static int32_t  pending_wheel = 0;
static int32_t  pending_pan = 0;
static uint8_t  current_buttons = 0;
static volatile bool     rq_valid = false;
static volatile uint32_t rq_enqueue_count = 0;
static volatile uint32_t rq_overwritten = 0;

static void rqEnqueueAccum(int16_t x, int16_t y, int8_t wheel, int8_t pan, uint8_t buttons)
{
  pending_x += x;
  pending_y += y;
  pending_wheel += wheel;
  pending_pan += pan;
  current_buttons = buttons;
  if (rq_valid) rq_overwritten++;
  rq_valid = true;
  rq_enqueue_count++;
}

// --- 統計 ---
static volatile uint32_t periph_tx_ok = 0;
static volatile uint32_t periph_tx_fail = 0;
static volatile uint32_t scan_adv_total = 0;  // 全ADV受信数（スキャナ生死確認用）
static volatile uint32_t scan_adv_hid = 0;    // HID UUID付きADV数

// --- Forward declarations ---
void scan_callback(ble_gap_evt_adv_report_t* report);
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
void connection_secured_callback(uint16_t conn_handle);
void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status);
void ble_event_callback(ble_evt_t* evt);
void pop_report_callback(hid_mouse_report_t* report);
void periph_connect_callback(uint16_t conn_handle);
void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason);
void startAdv(void);
void startMtHogpSetup(uint16_t conn_handle);

static InputDev* dev_by_handle(uint16_t h)
{
  for (uint8_t i = 0; i < 2; i++) {
    if (inputs[i].conn_handle == h) return &inputs[i];
  }
  return NULL;
}

static InputDev* dev_by_kind(InputKind k)
{
  for (uint8_t i = 0; i < 2; i++) {
    if (inputs[i].kind == k) return &inputs[i];
  }
  return NULL;
}

// scan→connectの間でkindを引き継ぐ（名前ベースが最優先。probeはfallback）
static volatile InputKind pending_kind = KIND_UNKNOWN;

// セッション内アドレス学習（directed広告のkind解決用。RPAは15分程度有効なのでPoC範囲で実用）
struct SeenDev {
  uint8_t   addr[6] = {0,0,0,0,0,0};
  InputKind kind = KIND_UNKNOWN;
};
static SeenDev seen[4];
static uint8_t seen_head = 0;

static void seen_learn(const uint8_t* addr, InputKind kind)
{
  for (uint8_t i = 0; i < 4; i++) {
    if (memcmp(seen[i].addr, addr, 6) == 0) {
      seen[i].kind = kind;
      return;
    }
  }
  memcpy(seen[seen_head].addr, addr, 6);
  seen[seen_head].kind = kind;
  seen_head = (seen_head + 1) % 4;
}

static InputKind seen_lookup(const uint8_t* addr)
{
  for (uint8_t i = 0; i < 4; i++) {
    if (seen[i].kind != KIND_UNKNOWN && memcmp(seen[i].addr, addr, 6) == 0) {
      return seen[i].kind;
    }
  }
  return KIND_UNKNOWN;
}

// ADV名から機種判定（"POP" / "RAPOO"）
static InputKind classify_name(const char* name)
{
  if (strstr(name, "POP") != NULL) return KIND_POP;
  if (strstr(name, "RAPOO") != NULL) return KIND_MT750S;
  return KIND_UNKNOWN;
}

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);
  delay(500);  // USB列挙待ち（起動ログ欠落防止）
  Serial.println("BOOT 0: setup entered");

  Serial.println("BLE Dual Mouse Relay - Phase 1 Step 1");
  Serial.println("POP + MT750S -> PC");
  Serial.println("--------------------------------------\n");

  // Phase 1推奨: multi-linkではBANDWIDTH_NORMAL（短いeventを高頻度に回す）
  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
  Serial.println("BOOT 1: before begin");

  Bluefruit.begin(1, 2);  // 1 Peripheral + 2 Central
  Serial.println("BOOT 2: after begin");


  // MT750S用WinOffset互換（接続開始前に設定）
  ble_opt_t opt = {};
  opt.gap_opt.compat_mode_1.enable = 1;
  uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
  Serial.printf("compat_mode_1: %lu (0=NRF_SUCCESS)\n", err);

  Bluefruit.setName("BLE Mouse Relay");

  // --- Peripheral (output) ---
  Bluefruit.Periph.setConnInterval(6, 12);             // 7.5-15ms
  Bluefruit.Periph.setConnSlaveLatency(0);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(10000); // 10s
  Bluefruit.setTxPower(4);

  Bluefruit.Periph.setConnectCallback(periph_connect_callback);
  Bluefruit.Periph.setDisconnectCallback(periph_disconnect_callback);

  bledis.setManufacturer("BLE-selector");
  bledis.setModel("XIAO nRF52840 Sense");
  bledis.begin();

  outputHid.begin();
  startAdv();
  Serial.println("BOOT 3: periph ready");


  // --- Central (inputs) ---
  popHid.begin();
  popHid.setMouseReportCallback(pop_report_callback);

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

  pinMode(D7, INPUT_PULLUP);

  Serial.println("BOOT 4: setup done, entering loop");


  Serial.println("Advertising as HID mouse to PC");
  Serial.println("Scanning for POP + MT750S...\n");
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
  scan_adv_total++;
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
    else if (field_type == 0x08 || field_type == 0x09)
    {
      uint8_t name_len = field_len - 1;
      if (name_len > 63) name_len = 63;
      memcpy(name, &data[i + 2], name_len);
      name[name_len] = 0;
    }

    i += field_len + 1;
  }

  if (has_hid) scan_adv_hid++;

  if (!has_hid)
  {
    // directed advertising（bond済み機器の再接続）は名前が取れない。
    // セッション内学習テーブルでkind解決を試みる
    if (report->type.connectable != 0 && len <= 2)
    {
      uint8_t* addr = report->peer_addr.addr;
      InputKind k = seen_lookup(addr);
      Serial.printf("ADV directed %02X:%02X:%02X:%02X:%02X:%02X kind=%d -> Connecting\n",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], (int)k);
      // 空きがあればpending UNKNOWNで接続（kindは後段で解決）
      pending_kind = k;
      Bluefruit.Central.connect(report);
      return;
    }
    Bluefruit.Scanner.resume();
    return;
  }

  InputKind kind = classify_name(name);
  if (kind == KIND_UNKNOWN)
  {
    // HIDだが対象外（例：キーボード）→ スルー
    Bluefruit.Scanner.resume();
    return;
  }

  InputDev* dev = dev_by_kind(kind);
  if (dev != NULL && dev->conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    // 既接続済み → スルー
    Bluefruit.Scanner.resume();
    return;
  }

  uint8_t* addr = report->peer_addr.addr;
  Serial.printf("ADV %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\" kind=%d\n",
                addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                report->rssi, name, (int)kind);
  Serial.println("-> Connecting");
  // 名前つき広告は学習テーブルに記録（directed再接続時の解決用）
  seen_learn(report->peer_addr.addr, kind);
  pending_kind = kind;
  Bluefruit.Central.connect(report);
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);

  // 空きスロットに仮登録（名前確定はdiscover後ではなく接続時には不明のため、
  // scan時にkindが判明しているはずだが、ここではhandleのみ保持し
  // 後続コールバックで解決する。簡易化のため未登録スロットへ割当）
  Serial.println("Input: Connected");
  Serial.println("Input: Requesting pairing (pair-first)");
  if (!conn->requestPairing())
  {
    Serial.println("Input: requestPairing() returned false");
  }
  // 複数台接続のためスキャン継続（Central.connectで停止するため再開）
  // 空きスロットがある場合のみ
  {
    bool has_free = false;
    for (uint8_t i = 0; i < 2; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID) has_free = true;
    }
    // 今回の接続分を除いて判定：まだ未割当なら1台分空きありとみなす
    if (has_free) {
      Serial.println("Resuming scan for 2nd device");
      Bluefruit.Scanner.start(0);
    }
  }
  // kind解決：scan時の名前判定を優先。pendingがなければprobe fallback
  // 同一handleの二重登録を防止（短時間の二重ADVによるゴーストslot対策）
  if (dev_by_handle(conn_handle) == NULL) {
    for (uint8_t i = 0; i < 2; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID && inputs[i].kind == KIND_UNKNOWN) {
        inputs[i].conn_handle = conn_handle;
        if (pending_kind != KIND_UNKNOWN) {
          inputs[i].kind = pending_kind;
          Serial.printf("Slot kind from ADV name: %d\n", (int)pending_kind);
        } else {
          Serial.println("Slot assigned with UNKNOWN kind (probe later)");
        }
        break;
      }
    }
  } else {
    Serial.printf("Duplicate connect callback for handle=%u, ignored\n", conn_handle);
  }
  pending_kind = KIND_UNKNOWN;
}

// MT750S用HOGP setup（過去実績に合わせてlibrary discover＋raw descriptor探索）
// popHidインスタンスを借用するが、データパスはraw HVXのみ使用
void startMtHogpSetup(uint16_t conn_handle)
{
  Serial.println("MT750S: Starting HOGP setup");
  Serial.print("Discovering HID Service ... ");
  if (popHid.discover(conn_handle))
  {
    Serial.println("Found it");
    ble_gattc_handle_range_t range = {};
    range.start_handle = 30;
    range.end_handle = 42;
    uint32_t err = sd_ble_gattc_descriptors_discover(conn_handle, &range);
    Serial.printf("Descriptor discover (30-42) err=%lu\n", err);
    hvx_log_count = 0;
  }
  else
  {
    Serial.println("Found NONE after secured");
  }
}

void connection_secured_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL) return;

  if (!conn->secured())
  {
    Serial.println("Input: Secured callback but not secured, retrying pairing");
    conn->requestPairing();
    return;
  }

  // kind解決：scan時の名前判定があればそれを使い、なければprobe fallback
  InputDev* dev = dev_by_handle(conn_handle);

  InputKind kind = (dev && dev->kind != KIND_UNKNOWN) ? dev->kind : KIND_UNKNOWN;
  if (kind == KIND_UNKNOWN) {
    kind = probe_kind(conn_handle);
  } else {
    Serial.printf("Kind from ADV name: %d (probe skipped)\n", (int)kind);
  }
  if (kind == KIND_POP)
  {
    // 名前ベースでもdiscoverは必須（characteristic handleの解決のため）
    Serial.print("POP HID discover ... ");
    if (!popHid.discover(conn_handle) || !popHid.mousePresent())
    {
      Serial.println("FAILED (retry on wake/reconnect)");
      return;
    }
    Serial.println("OK");
    if (dev) { dev->kind = KIND_POP; dev->fresh_pairing = false; }
    popHid.setBootMode(true);
    popHid.enableMouse();
    Serial.println("POP: Ready");
    return;
  }
  // MT750S path
  if (dev) {
    dev->kind = KIND_MT750S;
  } else {
    // スロット枯渇時：空きを探す
    for (uint8_t i = 0; i < 2; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID) {
        inputs[i].conn_handle = conn_handle;
        inputs[i].kind = KIND_MT750S;
        dev = &inputs[i];
        break;
      }
    }
  }
  if (dev && dev->fresh_pairing)
  {
    Serial.println("MT750S: Secured (fresh pairing), waiting for AUTH_STATUS...");
    return;
  }
  Serial.println("MT750S: Secured (existing bond), starting HID discovery");
  startMtHogpSetup(conn_handle);
}

// kind解決プローブ（fallback専用）：POP libraryでdiscover＋mousePresentならPOP
// 注意：MT750Sでもdiscover自体は成功するため、名前ベースが優先。probe単独では誤判定する
static InputKind probe_kind(uint16_t conn_handle)
{
  Serial.print("Probing POP HID ... ");
  if (popHid.discover(conn_handle) && popHid.mousePresent())
  {
    Serial.println("POP confirmed");
    return KIND_POP;
  }
  Serial.println("not POP -> MT750S path");
  return KIND_MT750S;
}

void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return;
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL) return;

  Serial.printf("Pair complete: handle=%u status=0x%02X secured=%d bonded=%d\n",
                conn_handle, auth_status,
                conn->secured() ? 1 : 0, conn->bonded() ? 1 : 0);

  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) dev->fresh_pairing = false;

  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded())
  {
    // fresh pair確定。scan時のkindがあれば使い、なければprobe
    InputKind kind = (dev && dev->kind != KIND_UNKNOWN) ? dev->kind : KIND_UNKNOWN;
    if (kind == KIND_UNKNOWN) {
      kind = probe_kind(conn_handle);
    }
    if (kind == KIND_POP)
    {
      Serial.print("POP HID discover (fresh) ... ");
      if (!popHid.discover(conn_handle) || !popHid.mousePresent())
      {
        Serial.println("FAILED");
        return;
      }
      Serial.println("OK");
      if (dev) dev->kind = KIND_POP;
      popHid.setBootMode(true);
      popHid.enableMouse();
      Serial.println("POP: Ready (fresh pair)");
      return;
    }
    Serial.println("Fresh pair bonded. MT750S quirk arm + HOGP setup...");
    uint32_t start = millis();
    while (millis() - start < 100) {
      sd_app_evt_wait();
    }
    if (dev) {
      dev->need_reconnect_after_cccd = true;
      if (dev->kind == KIND_UNKNOWN) dev->kind = KIND_MT750S;
    }
    startMtHogpSetup(conn_handle);
  }
}

// SoftDeviceイベント（MT750S raw処理。handle一致でのみ動作）
void ble_event_callback(ble_evt_t* evt)
{
  uint16_t evt_id = evt->header.evt_id;

  switch (evt_id)
  {
    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      // fresh pairing開始をマーク（Central接続のみ）
      {
        uint16_t h = evt->evt.gap_evt.conn_handle;
        InputDev* dev = dev_by_handle(h);
        BLEConnection* c = Bluefruit.Connection(h);
        if (c && c->getRole() == BLE_GAP_ROLE_CENTRAL && dev) {
          dev->fresh_pairing = true;
        }
      }
      break;

    case BLE_GATTC_EVT_DESC_DISC_RSP:
    {
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;
      ble_gattc_evt_desc_disc_rsp_t* rsp = &evt->evt.gattc_evt.params.desc_disc_rsp;
      for (uint16_t i = 0; i < rsp->count; i++) {
        if (rsp->descs[i].uuid.uuid == 0x2902 && rsp->descs[i].uuid.type == BLE_UUID_TYPE_BLE) {
          Serial.printf("MT750S: CCCD handle=%u, reading...\n", rsp->descs[i].handle);
          sd_ble_gattc_read(h, rsp->descs[i].handle, 0);
        }
      }
      break;
    }

    case BLE_GATTC_EVT_READ_RSP:
    {
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;
      ble_gattc_evt_read_rsp_t* rsp = &evt->evt.gattc_evt.params.read_rsp;
      if (rsp->handle == 30 && rsp->len == 2 && rsp->data[0] == 0x00 && rsp->data[1] == 0x00) {
        Serial.println("MT750S: CCCD=0x0000, enabling with WRITE_REQ...");
        uint16_t cccd_val = 0x0001;
        ble_gattc_write_params_t wp = {};
        wp.handle = 30;
        wp.len = 2;
        wp.p_value = (uint8_t*)&cccd_val;
        wp.write_op = BLE_GATT_OP_WRITE_REQ;
        sd_ble_gattc_write(h, &wp);
      }
      if (rsp->handle == 30 && rsp->len == 2 && rsp->data[0] == 0x01 && rsp->data[1] == 0x00) {
        if (dev->need_reconnect_after_cccd) {
          dev->need_reconnect_after_cccd = false;
          Serial.println("MT750S quirk: reconnecting...");
          Bluefruit.disconnect(h);
        }
      }
      break;
    }

    case BLE_GATTC_EVT_WRITE_RSP:
    {
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;
      ble_gattc_evt_write_rsp_t* rsp = &evt->evt.gattc_evt.params.write_rsp;
      if (rsp->handle == 30) {
        sd_ble_gattc_read(h, 30, 0);
      }
      break;
    }

    case BLE_GATTC_EVT_HVX:
    {
      ble_gattc_evt_hvx_t* hvx = &evt->evt.gattc_evt.params.hvx;
      // MT750S接続のhandle=29のみ処理（POPはlibrary経由）
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;

      if (hvx_log_count < 10) {
        Serial.printf("MT750S HVX handle=%u len=%u data=%02X %02X %02X %02X\n",
                      hvx->handle, hvx->len,
                      hvx->len > 0 ? hvx->data[0] : 0, hvx->len > 1 ? hvx->data[1] : 0,
                      hvx->len > 2 ? hvx->data[2] : 0, hvx->len > 3 ? hvx->data[3] : 0);
        hvx_log_count++;
      }

      if (hvx->handle == 29 && hvx->type == BLE_GATT_HVX_NOTIFICATION && hvx->len >= 6)
      {
        uint8_t buttons = hvx->data[0] & 0x1F;
        uint32_t xy = (uint32_t)hvx->data[1] | ((uint32_t)hvx->data[2] << 8) | ((uint32_t)hvx->data[3] << 16);
        int16_t x12 = (int16_t)(xy & 0xFFF);
        if (x12 & 0x800) x12 |= 0xF000;
        int16_t y12 = (int16_t)((xy >> 12) & 0xFFF);
        if (y12 & 0x800) y12 |= 0xF000;
        rqEnqueueAccum(x12, y12, (int8_t)hvx->data[4], (int8_t)hvx->data[5], buttons);
        dev->rx_count++;
        digitalWrite(LED_BUILTIN, LOW);
      }
      break;
    }

    default:
      break;
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  Serial.printf("Input: Disconnected handle=%u, reason=0x%02X\n", conn_handle, reason);
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) {
    dev->conn_handle = BLE_CONN_HANDLE_INVALID;
    dev->fresh_pairing = false;
    dev->need_reconnect_after_cccd = false;
    // kindもクリアする（ stale kindが残ると新デバイスがスロットを取れない）。
    // 再解決は名前・アドレス学習・probeで行う
    dev->kind = KIND_UNKNOWN;
  }
  // 空きが出たらスキャン再開（restartOnDisconnectだけでは戻らない場合があるため明示）
  Serial.println("Restarting scan after disconnect");
  Bluefruit.Scanner.start(0);
}

// --- Peripheral callbacks ---

void periph_connect_callback(uint16_t conn_handle)
{
  periph_conn_handle = conn_handle;
  Serial.println("Output: PC connected");
}

void periph_disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.printf("Output: PC disconnected, reason=0x%02X\n", reason);
  periph_conn_handle = BLE_CONN_HANDLE_INVALID;
}

// --- POP report (Boot mouse, library) ---

void pop_report_callback(hid_mouse_report_t* report)
{
  rqEnqueueAccum(report->x, report->y, report->wheel, report->pan, report->buttons);
  InputDev* dev = dev_by_kind(KIND_POP);
  if (dev) dev->rx_count++;
  digitalWrite(LED_BUILTIN, LOW);
}

// --- Main loop ---

void loop()
{
  // シリアルコマンド（リモート運用用）
  if (Serial.available())
  {
    char c = Serial.read();
    if (c == 'b' || c == 'B')
    {
      Serial.println("Entering bootloader (UF2)...");
    
      delay(200);
      NRF_POWER->GPREGRET = 0x57;  // DFU_MAGIC_UF2_RESET
      NVIC_SystemReset();
      while (1) { }
    }
    else if (c == 's' || c == 'S')
    {
      InputDev* pop = dev_by_kind(KIND_POP);
      InputDev* mt  = dev_by_kind(KIND_MT750S);
      Serial.printf("Now: POP_rx=%lu MT_rx=%lu enq=%lu ovwr=%lu TX_OK=%lu TX_FAIL=%lu PC=%s\n",
                    pop ? pop->rx_count : 0, mt ? mt->rx_count : 0,
                    rq_enqueue_count, rq_overwritten,
                    periph_tx_ok, periph_tx_fail,
                    periph_conn_handle != BLE_CONN_HANDLE_INVALID ? "yes" : "no");
      for (uint8_t i = 0; i < 2; i++) {
        Serial.printf("  slot[%u]: kind=%d handle=%u\n",
                      i, (int)inputs[i].kind, inputs[i].conn_handle);
      }
    }
    else if (c == 'x' || c == 'X')
    {
      // ゴーストslot修復：切断済みリンクのslotを回収＋スキャン再開
      Serial.println("Slot scrub:");
      for (uint8_t i = 0; i < 2; i++) {
        bool alive = false;
        if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) {
          BLEConnection* cc = Bluefruit.Connection(inputs[i].conn_handle);
          alive = (cc && cc->connected());
        }
        Serial.printf("  slot[%u]: kind=%d handle=%u alive=%d\n",
                      i, (int)inputs[i].kind, inputs[i].conn_handle, alive ? 1 : 0);
        if (!alive) {
          inputs[i].conn_handle = BLE_CONN_HANDLE_INVALID;
          inputs[i].kind = KIND_UNKNOWN;
          inputs[i].fresh_pairing = false;
          inputs[i].need_reconnect_after_cccd = false;
        }
      }
      Bluefruit.Scanner.start(0);
      Serial.println("Scan restarted");
    }
  }

  // D7長押しでPC再ペアリング
  if (digitalRead(D7) == LOW) {
    uint32_t press_start = millis();
    while (digitalRead(D7) == LOW) {
      if (millis() - press_start >= 3000) {
        Serial.println("D7 long press: PC pairing mode...");
        Bluefruit.Advertising.stop();
        delay(100);
        Bluefruit.Periph.clearBonds();
        startAdv();
        while (digitalRead(D7) == LOW) {
          sd_app_evt_wait();
        }
        break;
      }
      sd_app_evt_wait();
    }
  }

  // 共有accumulator → PC（single-slot chunk送信）
  if (rq_valid && periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    int8_t tx_x = (int8_t)(pending_x > 127 ? 127 : (pending_x < -128 ? -128 : pending_x));
    int8_t tx_y = (int8_t)(pending_y > 127 ? 127 : (pending_y < -128 ? -128 : pending_y));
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
    pending_x -= tx_x;
    pending_y -= tx_y;

    bool last_chunk = (pending_x == 0 && pending_y == 0 && pending_wheel == 0 && pending_pan == 0);
    if (last_chunk) rq_valid = false;

    hid_mouse_report_t r = {};
    r.buttons = current_buttons;
    r.x = tx_x;
    r.y = tx_y;
    r.wheel = tx_wheel;
    r.pan = tx_pan;

    if (outputHid.mouseReport(&r)) periph_tx_ok++;
    else periph_tx_fail++;
  }

  if (digitalRead(LED_BUILTIN) == LOW)
  {
    static uint32_t last_led = 0;
    if (millis() - last_led > 10) digitalWrite(LED_BUILTIN, HIGH);
    else if (last_led == 0) last_led = millis();
    if (digitalRead(LED_BUILTIN) == LOW) last_led = millis();
  }

  // スロット満杯時はスキャン停止（radio timeの50%を食うため。
  // 空きが出たらrestartOnDisconnectで自動再開）
  {
    static bool was_full = false;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 2; i++) {
      if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) n++;
    }
    bool full = (n >= 2);
    if (full && !was_full) {
      Bluefruit.Scanner.stop();
      Serial.println("Slots full: scanner stopped");
    }
    was_full = full;
  }

  // 5秒統計
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000)
  {
    last_stats = millis();
    InputDev* pop = dev_by_kind(KIND_POP);
    InputDev* mt  = dev_by_kind(KIND_MT750S);
    Serial.printf("Stats: POP_rx=%lu MT_rx=%lu enq=%lu ovwr=%lu TX_OK=%lu TX_FAIL=%lu PC=%s ADV=%lu HID=%lu\n",
                  pop ? pop->rx_count : 0, mt ? mt->rx_count : 0,
                  rq_enqueue_count, rq_overwritten,
                  periph_tx_ok, periph_tx_fail,
                  periph_conn_handle != BLE_CONN_HANDLE_INVALID ? "yes" : "no",
                  scan_adv_total, scan_adv_hid);
  }
}
