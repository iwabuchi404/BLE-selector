/*********************************************************************
 * BLE HID Triple Input Relay - Phase 1 Step 2 PoC
 *
 * POP Mouse + Rapoo MT750S + ThinkBook KB Pro
 *   --BLE Central x3--> XIAO nRF52840 --BLE Peripheral--> PC
 *
 * POP:      BLEClientHidAdafruit（Boot Mouse）
 * MT750S:   raw HVX＋12bit decode（Report handle 29固定）
 * ThinkBook: raw HOGP（Report Map動的解析＋CCCD直列有効化＋NKRO decode）
 * 出力： mouseは共有accumulator、keyboard/consumerは都度送信
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>
#include "utility/bonding.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

// --- Central (inputs) ---
// ライブラリインスタンスはPOP専用に1個だけ使う。
BLEClientHidAdafruit popHid;   // POP専用

// --- Peripheral (output) ---
BLEHidAdafruit outputHid;
BLEDis bledis;

// デバイス識別
enum InputKind : uint8_t { KIND_UNKNOWN = 0, KIND_POP, KIND_MT750S, KIND_KB };

struct InputDev {
  InputKind kind = KIND_UNKNOWN;
  uint16_t  conn_handle = BLE_CONN_HANDLE_INVALID;
  bool      fresh_pairing = false;  // SEC_PARAMS_REQUEST後〜AUTH_STATUS確定まで
  bool      need_reconnect_after_cccd = false;  // MT750S quirk
  uint32_t  rx_count = 0;
  bool      from_directed = false;  // directed広告経由の接続か
  uint8_t   addr[6] = {0,0,0,0,0,0};
};

static InputDev inputs[3];  // POP / MT750S / KB
static uint16_t periph_conn_handle = BLE_CONN_HANDLE_INVALID;

// ThinkBook用接続ハンドル（単一KB前提。inputs[KB]のミラー）
static uint16_t kb_conn_handle = BLE_CONN_HANDLE_INVALID;
// ThinkBook用fresh-pair/AUTH_STATUS待ちフラグ
static bool kb_fresh_pairing = false;
static bool kb_need_reconnect_after_cccd = false;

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

// --- keyboard FIFO（depth 16。連打時のtap欠落防止。フルステート報告なので順序保持） ---
#define KB_FIFO_DEPTH 16
struct KbReport {
  uint8_t mod;
  uint8_t keys[6];
};
static KbReport kb_fifo[KB_FIFO_DEPTH];
static uint8_t kb_fifo_head = 0;  // 取り出し位置
static uint8_t kb_fifo_tail = 0;  // 格納位置
static uint8_t kb_fifo_count = 0;
static uint32_t kb_fifo_drop_oldest = 0;

// --- consumer FIFO（depth 4） ---
#define CONS_FIFO_DEPTH 4
static uint16_t cons_fifo[CONS_FIFO_DEPTH];
static uint8_t cons_head = 0;
static uint8_t cons_tail = 0;
static uint8_t cons_count = 0;

// --- 前回送信内容（重複排除用） ---
static uint8_t  last_sent_mod = 0;
static uint8_t  last_sent_keys[6] = {0};
static bool     last_sent_kb_set = false;
static uint16_t last_sent_usage = 0xFFFF;
static uint8_t  last_sent_mse_buttons = 0;
static int8_t   last_sent_mse_x = 0;
static int8_t   last_sent_mse_y = 0;
static int8_t   last_sent_mse_wheel = 0;
static int8_t   last_sent_mse_pan = 0;
static bool     last_sent_mse_set = false;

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

// --- 統計（方向別TX_FAIL） ---
static volatile uint32_t periph_tx_ok = 0;
static volatile uint32_t periph_tx_fail = 0;
static volatile uint32_t tx_fail_mouse = 0;
static volatile uint32_t tx_fail_kb = 0;
static volatile uint32_t tx_fail_consumer = 0;
static volatile uint32_t tx_dup_suppressed = 0;  // 重複排除で送信しなかった数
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
  for (uint8_t i = 0; i < 3; i++) {
    if (inputs[i].conn_handle == h) return &inputs[i];
  }
  return NULL;
}

static InputDev* dev_by_kind(InputKind k)
{
  for (uint8_t i = 0; i < 3; i++) {
    if (inputs[i].kind == k) return &inputs[i];
  }
  return NULL;
}

// scan→connectの間でkindを引き継ぐ（名前ベースが最優先。probeはfallback）
static volatile InputKind pending_kind = KIND_UNKNOWN;
// MT750S quirk監視用：CCCD=0x0001確認後にHVXが来るか猶予観察する
static uint16_t mt_quirk_watch_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t mt_quirk_watch_deadline = 0;
static uint32_t mt_quirk_watch_rx0 = 0;
// POP再discover用（discover失敗時の一度だけリトライ）
static uint16_t pending_pop_redisc_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t pending_pop_redisc_deadline = 0;
// directed経由の接続か（bond済み想定→pair-firstしない）
static volatile bool pending_directed = false;
static uint8_t pending_directed_addr[6] = {0,0,0,0,0,0};
// initiator要求先（タイムアウト時のペナルティ用）
static uint8_t pending_target_addr[6] = {0,0,0,0,0,0};
static bool pending_target_valid = false;
// directed誤接続ペナルティ（他者宛てリンクで0x3e即死したアドレスを60秒無視）
struct PenAddr {
  uint8_t  addr[6] = {0,0,0,0,0,0};
  uint32_t until = 0;
  bool     used = false;
};
static PenAddr pen_box[2];
static uint8_t pen_head = 0;

static bool pen_match(const uint8_t* addr)
{
  for (uint8_t i = 0; i < 2; i++) {
    if (pen_box[i].used && memcmp(pen_box[i].addr, addr, 6) == 0 &&
        (int32_t)(millis() - pen_box[i].until) < 0) {
      return true;
    }
  }
  return false;
}

static void pen_add_ex(const uint8_t* addr, uint32_t duration_ms)
{
  memcpy(pen_box[pen_head].addr, addr, 6);
  pen_box[pen_head].until = millis() + duration_ms;
  pen_box[pen_head].used = true;
  pen_head = (pen_head + 1) % 2;
  Serial.printf("Penalty box: ignoring addr for %lus\n", duration_ms / 1000);
}

static void pen_add(const uint8_t* addr)
{
  pen_add_ex(addr, 60000);
}
// 遅延ペアリング用（directed接続で自動暗号化が来ない場合の一度だけ要求）
static uint16_t pending_pair_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t pending_pair_deadline = 0;
// Central同時認証は1枠のみ（central_sec_count=1）のため直列化する
static uint16_t pairing_active_handle = BLE_CONN_HANDLE_INVALID;

// requestPairing相当をraw err付きで実行。戻り値：true=開始成功
// secured済みチェックは呼び出し側で行うこと
// lesc=0でレガシーペアリング限定要求（ThinkBook用。9/17成功時はlesc=0で成立）
static bool requestPairingRaw(uint16_t conn_handle, uint8_t lesc)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return false;
  // ライブラリ既定と同一のsec params（Just Works, bond）
  ble_gap_sec_params_t params = {};
  params.bond = 1;
  params.mitm = 0;
  params.lesc = lesc;
  params.keypress = 0;
  params.io_caps = BLE_GAP_IO_CAPS_NONE;
  params.oob = 0;
  params.min_key_size = 7;
  params.max_key_size = 16;
  params.kdist_own.enc = 1;
  // ThinkBook(lesc=0)実験：identity(IRK)を配布しない。
  // キーボードが我々をresolving listに登録し、staticアドレスのCONNECT_INDを
  // 解決失敗で落としている可能性の切り分け
  params.kdist_own.id = (lesc == 0) ? 0 : 1;
  params.kdist_peer.enc = 1;
  params.kdist_peer.id = 1;
  uint32_t err = sd_ble_gap_authenticate(conn_handle, &params);
  Serial.printf("PairReq h=%u raw err=%lu (0x%02lX) t=%lu\n",
                conn_handle, err, err, millis());
  return (err == NRF_SUCCESS);
}
// 遅延HOGP setup用（pair_completeコールバック内ブロック回避）
static uint16_t pending_setup_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t pending_setup_deadline = 0;
// 分類遅延用（UNKNOWN-kindは他リンクのGATTと競合するため1.5秒待ってから解決）
static uint16_t pending_classify_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t pending_classify_deadline = 0;
// initiatorタイムアウト用（connect要求が成立しない場合の取消）
static bool connect_req_pending = false;
static uint32_t connect_req_deadline = 0;
// 接続直後のスキャン再開遅延（新規リンクの最初のアンカーに電波時間を譲る）
static uint32_t scan_resume_at = 0;

// 同一peerへの重複接続を防ぐ：接続要求中または確立中のスロットをアドレスで検索
static bool addr_busy(const uint8_t* addr)
{
  if (connect_req_pending && pending_target_valid &&
      memcmp(pending_target_addr, addr, 6) == 0) return true;
  for (uint8_t i = 0; i < 3; i++) {
    if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID &&
        memcmp(inputs[i].addr, addr, 6) == 0) return true;
  }
  return false;
}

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

// unknown-HID広告のbond照合ネガティブキャッシュ（広告ごとのflash参照を抑制）
struct NBadDev { uint8_t addr[6]; uint32_t until; bool used; };
static NBadDev nbad[4];
static uint8_t nbad_head = 0;

static bool nbad_match(const uint8_t* addr)
{
  for (uint8_t i = 0; i < 4; i++) {
    if (nbad[i].used && memcmp(nbad[i].addr, addr, 6) == 0 &&
        (int32_t)(millis() - nbad[i].until) < 0) {
      return true;
    }
  }
  return false;
}

static void nbad_add(const uint8_t* addr)
{
  memcpy(nbad[nbad_head].addr, addr, 6);
  nbad[nbad_head].until = millis() + 60000;
  nbad[nbad_head].used = true;
  nbad_head = (nbad_head + 1) % 4;
}

// bondファイルからデバイス名を取得（PUBLIC/RANDOM_STATICのみ。ファイル名直参照）
// レイアウト: [len|key][len|name][len|cccd]
static bool bond_lookup_name(uint8_t addr_type, const uint8_t* addr, char* out, uint8_t outlen)
{
  if (addr_type != BLE_GAP_ADDR_TYPE_PUBLIC &&
      addr_type != BLE_GAP_ADDR_TYPE_RANDOM_STATIC) return false;
  char fname[64];
  snprintf(fname, sizeof(fname), BOND_FNAME_CNTR,
           addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
  Adafruit_LittleFS_Namespace::File file(InternalFS);
  if (!file.open(fname, Adafruit_LittleFS_Namespace::FILE_O_READ)) return false;
  int keylen = file.read();
  if (keylen <= 0) { file.close(); return false; }
  file.seek(keylen + file.position());
  int nlen = file.read();
  bool ok = false;
  if (nlen > 0 && nlen <= (int)outlen) {
    file.read((uint8_t*)out, nlen);
    out[nlen - 1] = 0;  // nameはNUL込みで保存されている
    ok = true;
  }
  file.close();
  return ok;
}

// ADV名から機種判定（"POP" / "RAPOO" / "ThinkBook"）
static InputKind classify_name(const char* name)
{
  if (strstr(name, "POP") != NULL) return KIND_POP;
  if (strstr(name, "RAPOO") != NULL) return KIND_MT750S;
  if (strstr(name, "ThinkBook") != NULL) return KIND_KB;
  return KIND_UNKNOWN;
}

// =========================================================================
// ThinkBookキーボードコア（keyboard_relay_v2実績移植、単一KB前提）
// =========================================================================

// --- HID service handle range ---
static uint16_t kb_hid_svc_start = 0;
static uint16_t kb_hid_svc_end   = 0;

// --- Report Map (0x2A4B) dump state ---
static uint16_t kb_report_map_handle = 0;
static uint16_t kb_report_map_offset = 0;
static bool     kb_report_map_read_started = false;
static uint8_t  kb_report_map_buf[512];
static uint16_t kb_report_map_len = 0;

// --- Discovered report characteristics ---
#define KB_MAX_REPORT_CHARS 8
struct KbReportChar {
  uint16_t value_handle;
  uint16_t cccd_handle;
  uint16_t ref_handle;
  uint8_t  report_id;
  uint8_t  report_type;  // 1=Input, 2=Output, 3=Feature
  bool     cccd_enabled;
  bool     cccd_read_done;
  bool     ref_read_done;
};
static KbReportChar kb_report_chars[KB_MAX_REPORT_CHARS];
static uint8_t kb_report_char_count = 0;

// --- GATT procedure serialization state machine ---
enum KbGattState {
  KB_GATT_IDLE,
  KB_GATT_DESC_DISCOVER,
  KB_GATT_CCCD_READ,
  KB_GATT_REF_READ,
  KB_GATT_REPORT_MAP_READ,
  KB_GATT_DONE
};
static KbGattState kb_gatt_state = KB_GATT_IDLE;
static uint8_t    kb_gatt_index = 0;

// --- Report Map parse result ---
#define KB_MAX_REPORT_IDS 8
struct KbReportIdInfo {
  uint8_t  report_id;
  uint16_t usage_page;
  uint16_t usage;
  bool     is_keyboard;
  bool     is_consumer;
  bool     is_system;
};
static KbReportIdInfo kb_report_ids[KB_MAX_REPORT_IDS];
static uint8_t kb_report_id_count = 0;

// --- Counters ---
static volatile uint32_t kb_central_rx_count = 0;
static volatile uint32_t kb_rx_count        = 0;
static volatile uint32_t kb_consumer_rx_count = 0;
static volatile uint32_t kb_unknown_rx_count  = 0;
static uint16_t kb_hvx_log_count = 0;

// --- Forward declarations (KB) ---
void startKbHogpSetup(uint16_t conn_handle);
void startKbReportMapRead(uint16_t conn_handle);
void parseKbReportMap(void);
void kbHandleHvx(uint16_t conn_handle, ble_gattc_evt_hvx_t* hvx);
void relayKbKeyboardReport(uint8_t modifier, const uint8_t keycodes[6]);
void relayKbConsumerReport(uint16_t usage);
KbReportChar* kbFindReportCharByValueHandle(uint16_t handle);
KbReportIdInfo* kbFindReportIdInfo(uint8_t report_id);
void startKbGattPipeline(uint16_t conn_handle);
void advanceKbGattPipeline(uint16_t conn_handle);
void kbDisconnectReset(void);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);
  delay(500);  // USB列挙待ち（起動ログ欠落防止）
  Serial.println("BOOT 0: setup entered");
  Serial.println("BLE Triple Input Relay - Phase 1 Step 2");
  Serial.println("POP + MT750S + ThinkBook -> PC");
  Serial.println("--------------------------------------\n");

  // Phase 1推奨: multi-linkではBANDWIDTH_NORMAL（短いeventを高頻度に回す）
  Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
  Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
  Serial.println("BOOT 1: before begin");

  Bluefruit.begin(1, 3);  // 1 Peripheral + 3 Central
  Serial.println("BOOT 2: after begin");
  {
    ble_gap_addr_t self = Bluefruit.getAddr();
    Serial.printf("Self addr: %02X:%02X:%02X:%02X:%02X:%02X type=%d\n",
                  self.addr[5], self.addr[4], self.addr[3],
                  self.addr[2], self.addr[1], self.addr[0],
                  (int)self.addr_type);
  }


  // MT750S用WinOffset互換（接続開始前に設定）
  ble_opt_t opt = {};
  opt.gap_opt.compat_mode_1.enable = 1;
  uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
  Serial.printf("compat_mode_1: %lu (0=NRF_SUCCESS)\n", err);

  Bluefruit.setName("BLE Input Relay");

  // --- Peripheral (output: composite keyboard+mouse) ---
  Bluefruit.Periph.setConnInterval(6, 6);              // 7.5ms固定を要求（排出律向上。PCが拒否時は維持）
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
  // GATT discovery帯域確保のため中央側intervalを広めに
  Bluefruit.Central.setConnInterval(6, 24);             // 7.5-30ms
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
  // ThinkBookはScan Responseに名前/HID UUIDを置くためActive scan必須
  Bluefruit.Scanner.useActiveScan(true);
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
    // セッション内学習テーブルでkind解決を試みる。ペナルティ中は無視
    if (report->type.connectable != 0 && len <= 2)
    {
      uint8_t* addr = report->peer_addr.addr;
      // directed広告の宛先確認：他者宛てへの接続は0x3E即死するため接続しない
      if (report->type.directed)
      {
        ble_gap_addr_t self = Bluefruit.getAddr();
        uint8_t* tgt = report->direct_addr.addr;
        if (memcmp(tgt, self.addr, 6) != 0) {
          Serial.printf("ADV directed %02X:%02X:%02X:%02X:%02X:%02X to %02X:%02X:%02X:%02X:%02X:%02X -> skip (not us)\n",
                        addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                        tgt[5], tgt[4], tgt[3], tgt[2], tgt[1], tgt[0]);
          Bluefruit.Scanner.resume();
          return;
        }
      }
      if (pen_match(addr) || addr_busy(addr)) {
        Bluefruit.Scanner.resume();
        return;
      }
      InputKind k = seen_lookup(addr);
      Serial.printf("ADV directed %02X:%02X:%02X:%02X:%02X:%02X kind=%d dir=%d ext=%d phy=%d/%d -> Connecting\n",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], (int)k,
                    (int)report->type.directed, (int)report->type.extended_pdu,
                    (int)report->primary_phy, (int)report->secondary_phy);
      // 空きがあればpending UNKNOWNで接続（kindは後段で解決）
      pending_kind = k;
      pending_directed = true;
      memcpy(pending_directed_addr, addr, 6);
      memcpy(pending_target_addr, addr, 6);
      pending_target_valid = true;
      connect_req_pending = true;
      connect_req_deadline = millis() + 6000;
      Bluefruit.Central.connect(report);
      return;
    }
    Bluefruit.Scanner.resume();
    return;
  }

  InputKind kind = classify_name(name);
  if (kind == KIND_UNKNOWN)
  {
    // 無名HIDはbonded機器の再接続広告の可能性。
    // 学習テーブル→bondファイル名参照の順で既知機器か判定する
    uint8_t* addr = report->peer_addr.addr;
    kind = seen_lookup(addr);
    if (kind == KIND_UNKNOWN && report->type.connectable != 0 &&
        !nbad_match(addr))
    {
      char bname[32];
      if (bond_lookup_name(report->peer_addr.addr_type, addr,
                           bname, sizeof(bname)) &&
          classify_name(bname) != KIND_UNKNOWN)
      {
        kind = classify_name(bname);
        Serial.printf("ADV unknown-HID %02X:%02X:%02X:%02X:%02X:%02X bond name=\"%s\" kind=%d\n",
                      addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                      bname, (int)kind);
      }
      else
      {
        nbad_add(addr);
      }
    }
    if (kind == KIND_UNKNOWN)
    {
      // 未知HIDはログしてスルー（内訳特定用）
      Serial.printf("ADV unknown-HID %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\" ext=%d phy=%d/%d\n",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                    report->rssi, name, (int)report->type.extended_pdu,
                    (int)report->primary_phy, (int)report->secondary_phy);
      Bluefruit.Scanner.resume();
      return;
    }
  }

  InputDev* dev = dev_by_kind(kind);
  if (dev != NULL && dev->conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    // 既接続済み → スルー
    Bluefruit.Scanner.resume();
    return;
  }

  // 0x3E連発抑制と同一peer重複接続の防止
  if (pen_match(report->peer_addr.addr) || addr_busy(report->peer_addr.addr)) {
    Bluefruit.Scanner.resume();
    return;
  }

  uint8_t* addr = report->peer_addr.addr;
  Serial.printf("ADV %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\" kind=%d atype=%d ext=%d phy=%d/%d st=%d\n",
                addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                report->rssi, name, (int)kind, (int)report->peer_addr.addr_type,
                (int)report->type.extended_pdu, (int)report->primary_phy,
                (int)report->secondary_phy, (int)report->type.status);
  Serial.println("-> Connecting");
  // 名前つき広告は学習テーブルに記録（directed再接続時の解決用）
  seen_learn(report->peer_addr.addr, kind);
  pending_kind = kind;
  pending_directed = false;  // 名前つきはgeneral扱い（stale残留防止）
  memcpy(pending_target_addr, report->peer_addr.addr, 6);
  pending_target_valid = true;
  connect_req_pending = true;
  connect_req_deadline = millis() + 6000;
  Bluefruit.Central.connect(report);
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  connect_req_pending = false;
  pending_target_valid = false;
  Serial.printf("Input: Connected (bonded=%d secured=%d)\n",
                conn->bonded() ? 1 : 0, conn->secured() ? 1 : 0);

  // 空きスロットに仮登録（名前確定はdiscover後ではなく接続時には不明のため、
  // scan時にkindが判明しているはずだが、ここではhandleのみ保持し
  // 後続コールバックで解決する。簡易化のため未登録スロットへ割当）
  // bond済みリンクは自動暗号化を待つ（再ペアリングすると0x85失敗になる）。
  // conn->bonded()はstale bondでも真になり得るが、その場合は暗号化失敗後に
  // 遅延ペアリング(3s)が救済するため、bondedなら広告経路を問わず待機する
  bool from_directed = pending_directed;
  pending_directed = false;
  if (from_directed || conn->bonded())
  {
    Serial.printf("Input: %s, waiting for auto encryption...\n",
                  from_directed ? "directed" : "bonded");
    // 3秒待っても暗号化されなければ一度だけ要求する（遅延ペアリング）
    pending_pair_handle = conn_handle;
    pending_pair_deadline = millis() + 3000;
  }
  else
  {
    // Central同時認証は1枠のため、他で進行中なら遅延させる
    if (pairing_active_handle != BLE_CONN_HANDLE_INVALID &&
        pairing_active_handle != conn_handle)
    {
      Serial.println("Input: pairing in progress elsewhere, deferring...");
      pending_pair_handle = conn_handle;
      pending_pair_deadline = millis() + 2000;
    }
    else if (conn->secured())
    {
      Serial.println("Input: already secured");
    }
    else
    {
      // ThinkBookはレガシー限定要求（lesc=0）を試す。他はLESC
      uint8_t lesc = (pending_kind == KIND_KB) ? 0 : 1;
      Serial.printf("Input: Requesting pairing (pair-first, lesc=%u)\n", lesc);
      if (!requestPairingRaw(conn_handle, lesc))
      {
        Serial.println("Input: pair request failed, retry in 2s");
        pending_pair_handle = conn_handle;
        pending_pair_deadline = millis() + 2000;
      }
      else
      {
        pairing_active_handle = conn_handle;
      }
    }
  }
  // 複数台接続のためスキャン継続（Central.connectで停止するため再開）
  // 空きスロットがある場合のみ
  {
    bool has_free = false;
    for (uint8_t i = 0; i < 3; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID) has_free = true;
    }
    // 今回の接続分を除いて判定：まだ未割当なら1台分空きありとみなす
    if (has_free) {
      // 新規リンクの最初のアンカーイベントとスキャンが競合しないよう遅延再開
      Serial.println("Resuming scan for 2nd device (deferred)");
      scan_resume_at = millis() + 800;
    }
  }
  // kind解決：scan時の名前判定を優先。pendingがなければprobe fallback
  // 同一handleの二重登録を防止（短時間の二重ADVによるゴーストslot対策）
  if (dev_by_handle(conn_handle) == NULL) {
    for (uint8_t i = 0; i < 3; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID && inputs[i].kind == KIND_UNKNOWN) {
        inputs[i].conn_handle = conn_handle;
        inputs[i].from_directed = from_directed;
        memcpy(inputs[i].addr,
               from_directed ? pending_directed_addr : pending_target_addr, 6);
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
  pending_directed = false;
}

// MT750S用HOGP setup（過去実績に合わせてlibrary discover＋raw descriptor探索）
// popHidインスタンスを借用するが、データパスはraw HVXのみ使用
void startMtHogpSetup(uint16_t conn_handle)
{
  Serial.println("MT750S: Starting HOGP setup");
  // 無線スケジューリング用：interval 20ms＋timeout 10sに統一（他リンクと公倍数化）
  // MT750S既定8.75msのままだと他リンクのeventと衝突し supervision timeout が頻発する
  {
    BLEConnection* c = Bluefruit.Connection(conn_handle);
    if (c->requestConnectionParameter(16, 0, 1000)) {
      Serial.println("MT750S: interval relax requested (20ms/10s)");
    } else {
      Serial.println("MT750S: interval relax request failed");
    }
  }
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

  // kind解決：scan時の名前判定があればそれを使い、なければ分類を遅延させる
  InputDev* dev = dev_by_handle(conn_handle);

  InputKind kind = (dev && dev->kind != KIND_UNKNOWN) ? dev->kind : KIND_UNKNOWN;
  if (kind == KIND_UNKNOWN) {
    // 他リンクのGATTと競合するため1.5秒後にloopで解決する
    pending_classify_handle = conn_handle;
    pending_classify_deadline = millis() + 1500;
    Serial.println("Kind UNKNOWN: classification deferred 1.5s");
    return;
  }
  Serial.printf("Kind from ADV name: %d (probe skipped)\n", (int)kind);
  setup_link_by_kind(conn_handle, kind, is_fresh_pairing(conn_handle), false);
}

// kind別setup実行部。fresh判定は呼出側で確定させること。
// 注意：dev->fresh_pairing（SEC_PARAMS由来）は取りこぼすため、
// pairing_active_handle（手続き実行中）とのORで判定する
static bool is_fresh_pairing(uint16_t conn_handle)
{
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev && dev->fresh_pairing) return true;
  if (pairing_active_handle == conn_handle) return true;
  return false;
}

// kind別setup実行部（secured即時・遅延分類・pair_complete遅延の共通本体）
// fresh=trueの場合のみfresh待ち分岐とquirk armを行う。
// KBは do_setup=true の場合のみstartKbHogpSetupを実行する
// （secured時点では記録のみ。pair_complete成功時に実行）
static void setup_link_by_kind(uint16_t conn_handle, InputKind kind, bool fresh, bool do_setup)
{
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) dev->fresh_pairing = false;
  if (kind == KIND_POP)
  {
    // 無線スケジューリング用：interval 20ms＋timeout 10sに統一（他リンクと公倍数化）
    {
      BLEConnection* c = Bluefruit.Connection(conn_handle);
      if (c->requestConnectionParameter(16, 0, 1000)) {
        Serial.println("POP: interval relax requested (20ms/10s)");
      }
    }
    // 名前ベースでもdiscoverは必須（characteristic handleの解決のため）
    Serial.print("POP HID discover ... ");
    bool disc_ok = popHid.discover(conn_handle);
    Serial.printf("discover=%d ", disc_ok ? 1 : 0);
    if (!disc_ok)
    {
      Serial.println("FAILED-discover (retry later)");
      pending_pop_redisc_handle = conn_handle;
      pending_pop_redisc_deadline = millis() + 2000;
      return;
    }
    bool mp = popHid.mousePresent();
    Serial.printf("mousePresent=%d ", mp ? 1 : 0);
    if (!mp)
    {
      Serial.println("FAILED-mousePresent");
      return;
    }
    Serial.println("OK");
    if (dev) dev->kind = KIND_POP;
    popHid.setBootMode(true);
    popHid.enableMouse();
    Serial.println("POP: Ready");
    return;
  }
  // KB path (ThinkBook, raw HOGP).
  // fresh pairing中（SMP進行中）はpair_complete成功までsetupを待つ。
  // bonded再接続（SMP非実行でpair_completeが来ない経路）では即setupする。
  if (kind == KIND_KB)
  {
    if (dev) dev->kind = KIND_KB;
    kb_conn_handle = conn_handle;
    if (!do_setup && fresh)
    {
      Serial.println("KB: secured, waiting for pair-complete to set up...");
      return;
    }
    Serial.println("KB: setting up HID...");
    if (fresh) kb_need_reconnect_after_cccd = true;
    startKbHogpSetup(conn_handle);
    return;
  }
  // MT750S path
  if (dev) {
    dev->kind = KIND_MT750S;
  } else {
    // スロット枯渇時：空きを探す
    for (uint8_t i = 0; i < 3; i++) {
      if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID) {
        inputs[i].conn_handle = conn_handle;
        inputs[i].kind = KIND_MT750S;
        dev = &inputs[i];
        break;
      }
    }
  }
  if (fresh)
  {
    Serial.println("MT750S: fresh pairing, waiting for AUTH_STATUS...");
    if (dev) dev->need_reconnect_after_cccd = true;
    return;
  }
  Serial.println("MT750S: starting HID discovery");
  startMtHogpSetup(conn_handle);
}

// kind解決プローブ（fallback専用）：POP libraryでdiscover＋mousePresentならPOP
// 注意：MT750Sでもdiscover自体は成功するため、名前ベースが優先。probe単独では誤判定する
// 他リンクのGATT処理と競合してdiscoverが失敗することがあるため最大3回試す
static InputKind probe_kind(uint16_t conn_handle)
{
  for (uint8_t attempt = 0; attempt < 3; attempt++)
  {
    if (attempt > 0)
    {
      Serial.printf("Probing POP HID retry %u... ", attempt);
      uint32_t ws = millis();
      while (millis() - ws < 300) sd_app_evt_wait();
    }
    else
    {
      Serial.print("Probing POP HID ... ");
    }
    bool disc_ok = popHid.discover(conn_handle);
    Serial.printf("discover=%d ", disc_ok ? 1 : 0);
    if (!disc_ok) continue;
    bool mp = popHid.mousePresent();
    Serial.printf("mousePresent=%d ", mp ? 1 : 0);
    if (mp)
    {
      Serial.println("POP confirmed");
      return KIND_POP;
    }
    Serial.println("not POP (no mouse)");
    return KIND_MT750S;
  }
  Serial.println("not POP (discover fail x3)");
  return KIND_MT750S;
}

void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return;
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL) return;
  if (pairing_active_handle == conn_handle) pairing_active_handle = BLE_CONN_HANDLE_INVALID;

  Serial.printf("Pair complete: handle=%u status=0x%02X secured=%d bonded=%d\n",
                conn_handle, auth_status,
                conn->secured() ? 1 : 0, conn->bonded() ? 1 : 0);

  InputDev* dev = dev_by_handle(conn_handle);
  bool was_fresh = dev ? dev->fresh_pairing : false;
  if (dev) dev->fresh_pairing = false;

  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded())
  {
    // fresh pair確定。重いHOGP setupはloopに委譲（callback内ブロック回避）。
    // kind解決もloop側で行う
    pending_setup_handle = conn_handle;
    pending_setup_deadline = millis() + 300;
    Serial.println("Pair OK: HOGP setup deferred to loop");
  }
  else
  {
    // 暗号化済みの場合はリンク利用可能としてsetupへ（手続き上の失敗でも殺さない）
    if (conn->secured())
    {
      Serial.printf("Pair status 0x%02X but secured: proceeding to setup\n", auth_status);
      pending_setup_handle = conn_handle;
      pending_setup_deadline = millis() + 300;
      return;
    }
    Serial.printf("Pair FAILED (status=0x%02X), disconnecting to fail fast\n", auth_status);
    if (dev && dev->from_directed) {
      pen_add(dev->addr);
    }
    Bluefruit.disconnect(conn_handle);
  }
}

// 遅延HOGP setup実行部（loopコンテキスト。元pair_completeのfresh処理）
static void runDeferredSetup(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn || !conn->connected()) {
    Serial.println("Deferred setup: gone, skipped");
    return;
  }
  InputDev* dev = dev_by_handle(conn_handle);
  bool was_fresh = dev ? dev->fresh_pairing : false;
  if (dev) dev->fresh_pairing = false;

  // fresh pair確定。scan時のkindがあれば使い、なければprobe
  InputKind kind = (dev && dev->kind != KIND_UNKNOWN) ? dev->kind : KIND_UNKNOWN;
  if (kind == KIND_UNKNOWN) {
    kind = probe_kind(conn_handle);
  }
  // 既存bondの再暗号化でkind確定済みならsecured側でsetup済みのため何もしない。
  // kind未確定の場合のみprobe結果でsetupする。
  // KBは除く（secured側ではsetupしないため、pair_complete成功時は必ずsetup）
  if (!was_fresh && kind != KIND_KB && dev && dev->kind != KIND_UNKNOWN) {
    Serial.println("Deferred setup: already set up, skipped");
    return;
  }
  // fresh時はquirk armしてから共通setupへ
  if (was_fresh) {
    if (kind == KIND_KB) kb_need_reconnect_after_cccd = true;
    if (kind == KIND_MT750S && dev) dev->need_reconnect_after_cccd = true;
  }
  setup_link_by_kind(conn_handle, kind, was_fresh, true);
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
        Serial.printf("EVT: SEC_PARAMS_REQUEST conn=%u\n", h);
        InputDev* dev = dev_by_handle(h);
        BLEConnection* c = Bluefruit.Connection(h);
        if (c && c->getRole() == BLE_GAP_ROLE_CENTRAL && dev) {
          dev->fresh_pairing = true;
          if (dev->kind == KIND_KB) kb_fresh_pairing = true;
        }
      }
      break;

    case BLE_GAP_EVT_SEC_INFO_REQUEST:
    {
      uint16_t h = evt->evt.gap_evt.conn_handle;
      ble_gap_evt_sec_info_request_t* r = &evt->evt.gap_evt.params.sec_info_request;
      Serial.printf("EVT: SEC_INFO_REQUEST conn=%u enc_info=%d id_info=%d\n",
                    h, r->enc_info ? 1 : 0, r->id_info ? 1 : 0);
      break;
    }

    case BLE_GAP_EVT_CONN_SEC_UPDATE:
    {
      uint16_t h = evt->evt.gap_evt.conn_handle;
      ble_gap_conn_sec_t* s = &evt->evt.gap_evt.params.conn_sec_update.conn_sec;
      Serial.printf("EVT: CONN_SEC_UPDATE conn=%u sec=%d%d keysize=%u\n",
                    h, s->sec_mode.sm, s->sec_mode.lv, s->encr_key_size);
      break;
    }

    case BLE_GAP_EVT_AUTH_STATUS:
    {
      ble_gap_evt_auth_status_t* s = &evt->evt.gap_evt.params.auth_status;
      Serial.printf("EVT: AUTH_STATUS conn=%u status=0x%02X err_src=%u bonded=%d lesc=%d\n",
                    evt->evt.gap_evt.conn_handle,
                    s->auth_status, s->error_src, s->bonded, s->lesc);
      break;
    }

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
      ble_gattc_evt_read_rsp_t* rsp = &evt->evt.gattc_evt.params.read_rsp;
      // KB path first (unconditional log for routing diagnosis)
      Serial.printf("GATT READ_RSP conn=%u handle=%u len=%u (kb=%u)\n",
                    h, rsp->handle, rsp->len, kb_conn_handle);
      if (h == kb_conn_handle && kb_conn_handle != BLE_CONN_HANDLE_INVALID)
      {
        Serial.printf("KB READ_RSP handle=%u offset=%u len=%u data=",
                      rsp->handle, rsp->offset, rsp->len);
        for (uint16_t i = 0; i < rsp->len && i < 16; i++) {
          Serial.printf("%02X ", rsp->data[i]);
        }
        Serial.println();

        // Report Map chunked read
        if (kb_report_map_handle != 0 && rsp->handle == kb_report_map_handle)
        {
          uint16_t copy = rsp->len;
          if (kb_report_map_len + copy > sizeof(kb_report_map_buf)) {
            copy = sizeof(kb_report_map_buf) - kb_report_map_len;
          }
          if (copy > 0) {
            memcpy(&kb_report_map_buf[kb_report_map_len], rsp->data, copy);
            kb_report_map_len += copy;
          }
          kb_report_map_offset += rsp->len;

          if (rsp->len >= 20 && kb_report_map_len < sizeof(kb_report_map_buf))
          {
            sd_ble_gattc_read(h, kb_report_map_handle, kb_report_map_offset);
          }
          else
          {
            Serial.printf("KB: Report Map read complete: %u bytes\n", kb_report_map_len);
            parseKbReportMap();

            Serial.println("KB: Starting CCCD enable pipeline...");
            kb_gatt_state = KB_GATT_CCCD_READ;
            kb_gatt_index = 0;
            uint16_t cccd_value = 0x0001;
            ble_gattc_write_params_t wp = {};
            wp.handle = kb_report_chars[0].cccd_handle;
            wp.len = 2;
            wp.p_value = (uint8_t*)&cccd_value;
            wp.write_op = BLE_GATT_OP_WRITE_REQ;
            uint32_t we = sd_ble_gattc_write(h, &wp);
            Serial.printf("KB: CCCD write [0] handle=%u err=%lu\n",
                          kb_report_chars[0].cccd_handle, we);
          }
          break;
        }

        // CCCD read: 0x0000 -> WRITE_REQ, 0x0001 -> mark + next
        bool cccd_handled = false;
        for (uint8_t i = 0; i < kb_report_char_count; i++) {
          if (rsp->handle == kb_report_chars[i].cccd_handle && rsp->len == 2) {
            cccd_handled = true;
            if (rsp->data[0] == 0x00 && rsp->data[1] == 0x00)
            {
              Serial.printf("KB: CCCD=0x0000 value_h=%u, enabling...\n",
                            kb_report_chars[i].value_handle);
              uint16_t cccd_val = 0x0001;
              ble_gattc_write_params_t wp = {};
              wp.handle = kb_report_chars[i].cccd_handle;
              wp.len = 2;
              wp.p_value = (uint8_t*)&cccd_val;
              wp.write_op = BLE_GATT_OP_WRITE_REQ;
              sd_ble_gattc_write(h, &wp);
            }
            else if (rsp->data[0] == 0x01 && rsp->data[1] == 0x00)
            {
              kb_report_chars[i].cccd_enabled = true;
              Serial.printf("KB: CCCD=0x0001 value_h=%u (enabled)\n",
                            kb_report_chars[i].value_handle);
              // quirk: fresh-pair時は全CCCD確認後に再接続
              if (kb_need_reconnect_after_cccd) {
                bool all_enabled = true;
                for (uint8_t k = 0; k < kb_report_char_count; k++) {
                  if (!kb_report_chars[k].cccd_enabled) { all_enabled = false; break; }
                }
                if (all_enabled && kb_report_char_count > 0) {
                  kb_need_reconnect_after_cccd = false;
                  Serial.println("KB: quirk reconnect...");
                  Bluefruit.disconnect(h);
                }
              }
            }
            break;
          }
        }
        if (cccd_handled) break;
        break;
      }
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;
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
          // 即断せず3秒間HVXを観察。流れていればquirk不要として維持する
          InputDev* mt = dev_by_kind(KIND_MT750S);
          mt_quirk_watch_handle = h;
          mt_quirk_watch_deadline = millis() + 3000;
          mt_quirk_watch_rx0 = mt ? mt->rx_count : 0;
          Serial.println("MT750S quirk: watching HVX for 3s before deciding...");
        }
      }
      break;
    }

    case BLE_GATTC_EVT_WRITE_RSP:
    {
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      ble_gattc_evt_write_rsp_t* rsp = &evt->evt.gattc_evt.params.write_rsp;
      Serial.printf("GATT WRITE_RSP conn=%u handle=%u (kb=%u)\n",
                    h, rsp->handle, kb_conn_handle);
      // KB path first: CCCD write confirmed -> mark + next write
      if (h == kb_conn_handle && kb_conn_handle != BLE_CONN_HANDLE_INVALID)
      {
        Serial.printf("KB WRITE_RSP handle=%u len=%u\n", rsp->handle, rsp->len);
        if (kb_gatt_state == KB_GATT_CCCD_READ &&
            kb_gatt_index < kb_report_char_count &&
            rsp->handle == kb_report_chars[kb_gatt_index].cccd_handle)
        {
          kb_report_chars[kb_gatt_index].cccd_enabled = true;
          Serial.printf("KB: CCCD [%u] enabled OK (value_h=%u)\n",
                        kb_gatt_index, kb_report_chars[kb_gatt_index].value_handle);
          kb_gatt_index++;
          if (kb_gatt_index < kb_report_char_count)
          {
            uint16_t cccd_value = 0x0001;
            ble_gattc_write_params_t wp = {};
            wp.handle = kb_report_chars[kb_gatt_index].cccd_handle;
            wp.len = 2;
            wp.p_value = (uint8_t*)&cccd_value;
            wp.write_op = BLE_GATT_OP_WRITE_REQ;
            uint32_t e = sd_ble_gattc_write(h, &wp);
            Serial.printf("KB: CCCD write [%u] handle=%u err=%lu\n",
                          kb_gatt_index, kb_report_chars[kb_gatt_index].cccd_handle, e);
          }
          else
          {
            kb_gatt_state = KB_GATT_DONE;
            Serial.println("KB: All CCCDs enabled - ready for notifications!");
          }
        }
        break;
      }
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S) break;
      if (rsp->handle == 30) {
        sd_ble_gattc_read(h, 30, 0);
      }
      break;
    }

    case BLE_GATTC_EVT_HVX:
    {
      ble_gattc_evt_hvx_t* hvx = &evt->evt.gattc_evt.params.hvx;
      uint16_t h = evt->evt.gattc_evt.conn_handle;
      // KB path first
      if (h == kb_conn_handle && kb_conn_handle != BLE_CONN_HANDLE_INVALID)
      {
        kbHandleHvx(h, hvx);
        break;
      }
      if (hvx_log_count < 3) {
        Serial.printf("GATT HVX non-KB conn=%u handle=%u len=%u (kb=%u)\n",
                      h, hvx->handle, hvx->len, kb_conn_handle);
      }
      // MT750S接続のhandle=29のみ処理（POPはlibrary経由）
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

// =========================================================================
// ThinkBookキーボードコア（keyboard_relay_v2実績移植、単一KB前提）
// =========================================================================

void startKbHogpSetup(uint16_t conn_handle)
{
  Serial.println("KB: Starting HOGP setup (hardcoded handle mode)");

  kb_report_char_count = 0;
  memset(kb_report_chars, 0, sizeof(kb_report_chars));
  kb_report_id_count = 0;
  memset(kb_report_ids, 0, sizeof(kb_report_ids));
  kb_hvx_log_count = 0;
  kb_central_rx_count = 0;
  kb_rx_count = 0;
  kb_consumer_rx_count = 0;
  kb_unknown_rx_count = 0;
  kb_gatt_state = KB_GATT_IDLE;
  kb_gatt_index = 0;

  // ThinkBook KB Pro GATT table（実測確定値）:
  //   HID Service: handle 21-60
  //   Report char (NOTIFY): value handles 28, 32, 36, 40, 47
  //   Report Map: handle 51 / CCCDはvalue_handle+1
  const uint16_t known_report_handles[] = {28, 32, 36, 40, 47};
  const uint8_t  known_report_count = 5;

  for (uint8_t i = 0; i < known_report_count && i < KB_MAX_REPORT_CHARS; i++)
  {
    kb_report_chars[i].value_handle = known_report_handles[i];
    kb_report_chars[i].cccd_handle  = known_report_handles[i] + 1;
    kb_report_chars[i].ref_handle   = 0;
    switch (known_report_handles[i])
    {
      case 28: kb_report_chars[i].report_id = 1;  break;  // 6KRO Keyboard
      case 32: kb_report_chars[i].report_id = 16; break;  // Consumer
      case 36: kb_report_chars[i].report_id = 5;  break;  // System
      case 40: kb_report_chars[i].report_id = 8;  break;  // NKRO Keyboard
      case 47: kb_report_chars[i].report_id = 7;  break;  // Vendor
      default: kb_report_chars[i].report_id = 0;  break;
    }
    kb_report_chars[i].report_type  = 1;
    kb_report_chars[i].cccd_enabled = false;
    kb_report_chars[i].cccd_read_done = false;
    kb_report_chars[i].ref_read_done  = false;
  }
  kb_report_char_count = known_report_count;
  kb_report_map_handle = 51;

  // ThinkBook既定2秒supervision timeout対策：10秒に延長（interval維持）
  ble_gap_conn_params_t params = {};
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  params.min_conn_interval = conn->getConnectionInterval();
  params.max_conn_interval = conn->getConnectionInterval();
  params.slave_latency = conn->getSlaveLatency();
  params.conn_sup_timeout = 1000;
  uint32_t perr = sd_ble_gap_conn_param_update(conn_handle, &params);
  Serial.printf("KB: Conn param update (timeout=10s) err=%lu\n", perr);

  delay(200);

  Serial.println("KB: GATT test reading Report Map (handle=51)...");
  uint32_t rerr = sd_ble_gattc_read(conn_handle, 51, 0);
  Serial.printf("KB: Read Report Map err=%lu\n", rerr);
}

void parseKbReportMap(void)
{
  kb_report_id_count = 0;
  if (kb_report_map_len == 0) return;

  uint16_t cur_usage_page = 0;
  uint16_t cur_usage      = 0;
  uint8_t  cur_report_id  = 0;
  int      collection_depth = 0;
  uint16_t app_usage_page = 0;
  uint16_t app_usage      = 0;

  uint16_t p = 0;
  while (p < kb_report_map_len)
  {
    uint8_t prefix = kb_report_map_buf[p];
    if (prefix == 0xFE)
    {
      if (p + 1 >= kb_report_map_len) break;
      uint8_t lsize = kb_report_map_buf[p + 1];
      p += 3 + lsize;
      continue;
    }

    uint8_t bSize = prefix & 0x03;
    uint8_t bType = (prefix >> 2) & 0x03;
    uint8_t bTag  = (prefix >> 4) & 0x0F;
    uint8_t data_size = (bSize == 3) ? 4 : bSize;

    if (p + 1 + data_size > kb_report_map_len) break;
    uint8_t* dp = &kb_report_map_buf[p + 1];

    uint32_t value = 0;
    for (uint8_t b = 0; b < data_size; b++) value |= ((uint32_t)dp[b]) << (8 * b);

    if (bType == 0x01)  // Global
    {
      switch (bTag)
      {
        case 0x00:
          cur_usage_page = (uint16_t)value;
          break;
        case 0x07:  // Report ID
          cur_report_id = (uint8_t)value;
          {
            bool found = false;
            for (uint8_t k = 0; k < kb_report_id_count; k++)
            {
              if (kb_report_ids[k].report_id == cur_report_id) { found = true; break; }
            }
            if (!found && kb_report_id_count < KB_MAX_REPORT_IDS)
            {
              KbReportIdInfo* ri = &kb_report_ids[kb_report_id_count++];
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
      if (bTag == 0x00) cur_usage = (uint16_t)value;
    }
    else if (bType == 0x00)  // Main
    {
      if (bTag == 0x0A)  // Collection
      {
        if (collection_depth == 0)
        {
          app_usage_page = cur_usage_page;
          app_usage      = cur_usage;
          for (uint8_t k = 0; k < kb_report_id_count; k++)
          {
            if (kb_report_ids[k].usage_page == 0 && kb_report_ids[k].usage == 0)
            {
              kb_report_ids[k].usage_page = app_usage_page;
              kb_report_ids[k].usage      = app_usage;
              kb_report_ids[k].is_keyboard = (app_usage_page == 0x01 && app_usage == 0x06) ||
                                             (app_usage_page == 0x07);
              kb_report_ids[k].is_consumer = (app_usage_page == 0x0C);
              kb_report_ids[k].is_system   = (app_usage_page == 0x01 && app_usage >= 0x80 && app_usage <= 0x8C);
            }
          }
        }
        collection_depth++;
      }
      else if (bTag == 0x0C)  // End Collection
      {
        if (collection_depth > 0) collection_depth--;
      }
    }

    p += 1 + data_size;
  }

  Serial.printf("KB: Parsed %u Report ID(s):\n", kb_report_id_count);
  for (uint8_t k = 0; k < kb_report_id_count; k++)
  {
    const char* kind = "other";
    if (kb_report_ids[k].is_keyboard) kind = "KEYBOARD";
    else if (kb_report_ids[k].is_consumer) kind = "CONSUMER";
    else if (kb_report_ids[k].is_system)   kind = "SYSTEM";
    Serial.printf("    ID=%u page=0x%02X usage=0x%02X %s\n",
                  kb_report_ids[k].report_id,
                  kb_report_ids[k].usage_page,
                  kb_report_ids[k].usage, kind);
  }
}

KbReportChar* kbFindReportCharByValueHandle(uint16_t handle)
{
  for (uint8_t i = 0; i < kb_report_char_count; i++)
    if (kb_report_chars[i].value_handle == handle) return &kb_report_chars[i];
  return nullptr;
}

KbReportIdInfo* kbFindReportIdInfo(uint8_t report_id)
{
  for (uint8_t i = 0; i < kb_report_id_count; i++)
    if (kb_report_ids[i].report_id == report_id) return &kb_report_ids[i];
  return nullptr;
}

void relayKbKeyboardReport(uint8_t modifier, const uint8_t keycodes[6])
{
  // 直前と同一内容は破棄（重複送信の無線負荷削減）
  if (kb_fifo_count > 0) {
    uint8_t prev = (kb_fifo_tail + KB_FIFO_DEPTH - 1) % KB_FIFO_DEPTH;
    if (kb_fifo[prev].mod == modifier && memcmp(kb_fifo[prev].keys, keycodes, 6) == 0) {
      tx_dup_suppressed++;
      return;
    }
  }
  if (kb_fifo_count >= KB_FIFO_DEPTH) {
    // 満杯時は最古を破棄して最新を保持
    kb_fifo_head = (kb_fifo_head + 1) % KB_FIFO_DEPTH;
    kb_fifo_count--;
    kb_fifo_drop_oldest++;
  }
  kb_fifo[kb_fifo_tail].mod = modifier;
  memcpy(kb_fifo[kb_fifo_tail].keys, keycodes, 6);
  kb_fifo_tail = (kb_fifo_tail + 1) % KB_FIFO_DEPTH;
  kb_fifo_count++;
}

void relayKbConsumerReport(uint16_t usage)
{
  if (cons_count > 0) {
    uint8_t prev = (cons_tail + CONS_FIFO_DEPTH - 1) % CONS_FIFO_DEPTH;
    if (cons_fifo[prev] == usage) {
      tx_dup_suppressed++;
      return;
    }
  }
  if (cons_count >= CONS_FIFO_DEPTH) {
    cons_head = (cons_head + 1) % CONS_FIFO_DEPTH;
    cons_count--;
    kb_fifo_drop_oldest++;
  }
  cons_fifo[cons_tail] = usage;
  cons_tail = (cons_tail + 1) % CONS_FIFO_DEPTH;
  cons_count++;
}

void kbDisconnectReset(void)
{
  kb_conn_handle = BLE_CONN_HANDLE_INVALID;
  kb_fifo_head = kb_fifo_tail = kb_fifo_count = 0;
  cons_head = cons_tail = cons_count = 0;
  kb_report_char_count = 0;
  memset(kb_report_chars, 0, sizeof(kb_report_chars));
  kb_report_id_count = 0;
  memset(kb_report_ids, 0, sizeof(kb_report_ids));
  kb_report_map_handle = 0;
  kb_report_map_offset = 0;
  kb_report_map_read_started = false;
  kb_report_map_len = 0;
  kb_hid_svc_start = 0;
  kb_hid_svc_end = 0;
  kb_gatt_state = KB_GATT_IDLE;
  kb_gatt_index = 0;
  kb_fresh_pairing = false;
  kb_need_reconnect_after_cccd = false;
}

void kbHandleHvx(uint16_t conn_handle, ble_gattc_evt_hvx_t* hvx)
{
  (void) conn_handle;

  if (kb_hvx_log_count < 30)
  {
    Serial.printf("KB HVX handle=%u type=%u len=%u data=",
                  hvx->handle, hvx->type, hvx->len);
    for (uint16_t i = 0; i < hvx->len && i < 16; i++) {
      Serial.printf("%02X ", hvx->data[i]);
    }
    Serial.println();
    kb_hvx_log_count++;
  }

  if (hvx->type != BLE_GATT_HVX_NOTIFICATION) return;

  kb_central_rx_count++;
  InputDev* dev = dev_by_kind(KIND_KB);
  if (dev) dev->rx_count++;
  digitalWrite(LED_BUILTIN, LOW);

  KbReportChar* rc = kbFindReportCharByValueHandle(hvx->handle);
  if (!rc)
  {
    kb_unknown_rx_count++;
    return;
  }

  uint8_t report_id = rc->report_id;
  bool id_in_payload = (report_id == 0 && kb_report_id_count > 0);

  KbReportIdInfo* ri = kbFindReportIdInfo(id_in_payload ? hvx->data[0] : report_id);

  // --- Keyboard report (6KRO len=8 / NKRO len=20) ---
  bool is_kb = ri ? ri->is_keyboard : false;
  if (!ri && (hvx->len == 8 || (id_in_payload && hvx->len == 9))) is_kb = true;

  if (is_kb)
  {
    // NKRO bitmap form (len=20): modifier + 19byte bitmap
    if (hvx->len == 20)
    {
      uint8_t modifier = hvx->data[0];
      uint8_t keycodes[6] = {0};
      uint8_t kc_count = 0;
      for (uint16_t byte_idx = 1; byte_idx < hvx->len && kc_count < 6; byte_idx++)
      {
        for (uint8_t bit = 0; bit < 8; bit++)
        {
          if (hvx->data[byte_idx] & (1 << bit))
          {
            uint8_t keycode = (uint8_t)((byte_idx - 1) * 8 + bit);
            if (keycode > 0)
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
      relayKbKeyboardReport(modifier, keycodes);
      return;
    }

    // 6KRO form (len=8)
    uint8_t  modifier = 0;
    uint8_t  keycodes[6] = {0};
    if (id_in_payload && hvx->len >= 9)
    {
      modifier = hvx->data[1];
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
      kb_unknown_rx_count++;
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
    relayKbKeyboardReport(modifier, keycodes);
    return;
  }

  // --- Consumer Control report ---
  bool is_cc = ri ? ri->is_consumer : false;
  if (!is_cc)
  {
    kb_unknown_rx_count++;
    return;
  }

  kb_consumer_rx_count++;

  uint8_t  off = id_in_payload ? 1 : 0;
  uint16_t plen = hvx->len - off;

  if (plen >= 2)
  {
    uint16_t usage = (uint16_t)hvx->data[off] | ((uint16_t)hvx->data[off + 1] << 8);
    if (kb_consumer_rx_count <= 20) {
      Serial.printf("  CONSUMER: usage=0x%04X\n", usage);
    }
    if (usage == 0) {
      relayKbConsumerReport(0);
    } else {
      relayKbConsumerReport(usage);
    }
  }
  else if (plen == 1)
  {
    uint8_t v = hvx->data[off];
    if (kb_consumer_rx_count <= 20) {
      Serial.printf("  CONSUMER: usage=0x%02X\n", v);
    }
    if (v == 0) {
      relayKbConsumerReport(0);
    } else {
      relayKbConsumerReport((uint16_t)v);
    }
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  Serial.printf("Input: Disconnected handle=%u, reason=0x%02X\n", conn_handle, reason);
  if (conn_handle == kb_conn_handle) kbDisconnectReset();
  if (pending_pair_handle == conn_handle) pending_pair_handle = BLE_CONN_HANDLE_INVALID;
  if (pairing_active_handle == conn_handle) pairing_active_handle = BLE_CONN_HANDLE_INVALID;
  if (mt_quirk_watch_handle == conn_handle) mt_quirk_watch_handle = BLE_CONN_HANDLE_INVALID;
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) {
    // 接続確立失敗(0x3e)の連続リトライがpeerの再接続窓を潰すのを防ぐバックオフ。
    // directed(他者宛て誤接続の可能性)は長め、undirectedは短めにして再接続チャンスを残す
    if (reason == 0x3E) {
      pen_add_ex(dev->addr, dev->from_directed ? 60000 : 5000);
    }
    dev->from_directed = false;
    // 切断時リリース：リンク断でPC側に残るstuckキー／ボタンを解除する
    if (periph_conn_handle != BLE_CONN_HANDLE_INVALID) {
      if (dev->kind == KIND_KB) {
        hid_keyboard_report_t kr = {};
        outputHid.keyboardReport(&kr);
        outputHid.consumerReport((uint16_t)0);
        last_sent_kb_set = false;
        last_sent_usage = 0xFFFF;
        Serial.println("KB disconnect: release-all sent");
      } else if (dev->kind == KIND_POP || dev->kind == KIND_MT750S) {
        hid_mouse_report_t mr = {};
        outputHid.mouseReport(&mr);
        last_sent_mse_set = false;
        pending_x = pending_y = pending_wheel = pending_pan = 0;
        rq_valid = false;
        Serial.println("Mouse disconnect: buttons released");
      }
    }
    if (dev->kind == KIND_KB) kbDisconnectReset();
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
  // 遅延HOGP setup実行（pair_completeの委譲分）
  if (pending_setup_handle != BLE_CONN_HANDLE_INVALID &&
      (int32_t)(millis() - pending_setup_deadline) >= 0)
  {
    uint16_t h = pending_setup_handle;
    pending_setup_handle = BLE_CONN_HANDLE_INVALID;
    runDeferredSetup(h);
  }

  // 遅延kind分類実行（UNKNOWN-kind接続のprobe＋setup）
  if (pending_classify_handle != BLE_CONN_HANDLE_INVALID &&
      (int32_t)(millis() - pending_classify_deadline) >= 0)
  {
    uint16_t h = pending_classify_handle;
    pending_classify_handle = BLE_CONN_HANDLE_INVALID;
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected() && c->secured())
    {
      Serial.println("Deferred classify: probing...");
      InputKind kind = probe_kind(h);
      InputDev* dev = dev_by_handle(h);
      if (dev) dev->kind = kind;
      setup_link_by_kind(h, kind, is_fresh_pairing(h), true);
    }
    else
    {
      Serial.println("Deferred classify: gone/unsecured, skipped");
    }
  }

  // 遅延スキャン再開（接続直後のアンカー確立を優先するため）
  if (scan_resume_at && (int32_t)(millis() - scan_resume_at) >= 0) {
    scan_resume_at = 0;
    Bluefruit.Scanner.start(0);
  }

  // initiatorタイムアウト：connect要求が6秒経っても接続callbackが来ない場合は取消
  if (connect_req_pending &&
      (int32_t)(millis() - connect_req_deadline) >= 0)
  {
    connect_req_pending = false;
    Serial.println("Connect timeout: cancelling initiator...");
    if (pending_target_valid) {
      pen_add(pending_target_addr);
      pending_target_valid = false;
    }
    pending_directed = false;
    pending_kind = KIND_UNKNOWN;
    sd_ble_gap_connect_cancel();
    Bluefruit.Scanner.start(0);
  }

  // MT750S quirk監視：CCCD=0x0001後にHVXが来なければ再接続する
  if (mt_quirk_watch_handle != BLE_CONN_HANDLE_INVALID &&
      (int32_t)(millis() - mt_quirk_watch_deadline) >= 0)
  {
    uint16_t h = mt_quirk_watch_handle;
    mt_quirk_watch_handle = BLE_CONN_HANDLE_INVALID;
    InputDev* mt = dev_by_kind(KIND_MT750S);
    uint32_t rx1 = mt ? mt->rx_count : 0;
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected() && rx1 == mt_quirk_watch_rx0)
    {
      Serial.println("MT750S quirk: no HVX in 3s, reconnecting...");
      Bluefruit.disconnect(h);
    }
    else
    {
      Serial.println("MT750S quirk: HVX flowing, keeping link");
    }
  }

  // POP再discoverリトライ（一度だけ、2秒後）
  if (pending_pop_redisc_handle != BLE_CONN_HANDLE_INVALID &&
      (int32_t)(millis() - pending_pop_redisc_deadline) >= 0)
  {
    uint16_t h = pending_pop_redisc_handle;
    pending_pop_redisc_handle = BLE_CONN_HANDLE_INVALID;
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected() && c->secured())
    {
      Serial.println("POP rediscover retry...");
      if (popHid.discover(h) && popHid.mousePresent())
      {
        Serial.println("POP rediscover OK");
        InputDev* dev = dev_by_handle(h);
        if (dev) { dev->kind = KIND_POP; dev->fresh_pairing = false; }
        popHid.setBootMode(true);
        popHid.enableMouse();
        Serial.println("POP: Ready (retry)");
      }
      else
      {
        Serial.println("POP rediscover FAILED again");
      }
    }
    else
    {
      Serial.println("POP rediscover skipped (gone/unsecured)");
    }
  }

  // 遅延ペアリング：directed接続で3秒待っても暗号化されなければ一度だけ要求
  // Central同時認証1枠のため進行中があれば見送る
  if (pending_pair_handle != BLE_CONN_HANDLE_INVALID &&
      (int32_t)(millis() - pending_pair_deadline) >= 0)
  {
    uint16_t h = pending_pair_handle;
    pending_pair_handle = BLE_CONN_HANDLE_INVALID;
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected() && !c->secured())
    {
      if (pairing_active_handle != BLE_CONN_HANDLE_INVALID && pairing_active_handle != h)
      {
        Serial.println("Delayed pairing: busy, re-deferring...");
        pending_pair_handle = h;
        pending_pair_deadline = millis() + 2000;
      }
      else
      {
        Serial.println("Delayed pairing: requesting now...");
        InputDev* dh = dev_by_handle(h);
        uint8_t lesc = (dh && dh->kind == KIND_KB) ? 0 : 1;
        if (!requestPairingRaw(h, lesc))
        {
          Serial.println("Delayed pairing: failed, retry in 2s");
          pending_pair_handle = h;
          pending_pair_deadline = millis() + 2000;
        }
        else
        {
          pairing_active_handle = h;
        }
      }
    }
    else
    {
      if (c && c->connected()) {
        Serial.printf("Delayed pairing: already secured h=%u, skipped\n", h);
      } else {
        Serial.printf("Delayed pairing: gone h=%u, skipped\n", h);
      }
    }
  }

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
      for (uint8_t i = 0; i < 3; i++) {
        Serial.printf("  slot[%u]: kind=%d handle=%u\n",
                      i, (int)inputs[i].kind, inputs[i].conn_handle);
      }
    }
    else if (c == 'x' || c == 'X')
    {
      // ゴーストslot修復：切断済みリンクのslotを回収＋スキャン再開
      Serial.println("Slot scrub:");
      for (uint8_t i = 0; i < 3; i++) {
        bool alive = false;
        if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) {
          BLEConnection* cc = Bluefruit.Connection(inputs[i].conn_handle);
          alive = (cc && cc->connected());
        }
        Serial.printf("  slot[%u]: kind=%d handle=%u alive=%d\n",
                      i, (int)inputs[i].kind, inputs[i].conn_handle, alive ? 1 : 0);
        if (!alive) {
          if (inputs[i].kind == KIND_KB) kbDisconnectReset();
          inputs[i].conn_handle = BLE_CONN_HANDLE_INVALID;
          inputs[i].kind = KIND_UNKNOWN;
          inputs[i].fresh_pairing = false;
          inputs[i].need_reconnect_after_cccd = false;
          inputs[i].from_directed = false;
        }
      }
      Bluefruit.Scanner.start(0);
      Serial.println("Scan restarted");
    }
    else if (c == 'p' || c == 'P')
    {
      Serial.println("Serial 'p': entering PC pairing mode...");
      Bluefruit.Advertising.stop();
      delay(100);
      Bluefruit.Periph.clearBonds();
      Serial.println("Peripheral bonds cleared. Restarting advertising.");
      startAdv();
    }
    else if (c == 'c' || c == 'C')
    {
      Serial.println("Serial 'c': clearing Central (input) bonds...");
      Bluefruit.Central.clearBonds();
      Serial.println("Central bonds cleared.");
    }
    else if (c == 'l' || c == 'L')
    {
      Serial.println("Central bond list:");
      bond_print_list(BLE_GAP_ROLE_CENTRAL);
      Serial.println("(end of list)");
    }
    else if (c == 'k' || c == 'K')
    {
      // ThinkBook bond個別削除（'c'全消去が効かない場合の確実な消去）。
      // identityはbond一覧のファイル名順（mac[0..5]そのまま）
      ble_gap_addr_t tb = {};
      tb.addr_type = BLE_GAP_ADDR_TYPE_RANDOM_STATIC;
      uint8_t a[6] = {0x23, 0xD1, 0x6F, 0x67, 0x65, 0xFE};
      memcpy(tb.addr, a, 6);
      bond_remove_key(BLE_GAP_ROLE_CENTRAL, &tb);
      Serial.println("ThinkBook bond remove requested. Verify with 'l'.");
    }
    else if (c == 'r' || c == 'R')
    {
      Serial.println("Serial 'r': restarting scanner...");
      Bluefruit.Scanner.stop();
      delay(100);
      Bluefruit.Scanner.start(0);
      Serial.println("Scanner restarted.");
    }
    else if (c == 't' || c == 'T')
    {
      // 手動ペアリング要求：未暗号化のCentralリンクに要求する
      Serial.println("Serial 't': requesting pairing on unsecured links...");
      for (uint8_t i = 0; i < 3; i++) {
        if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) {
          BLEConnection* cc = Bluefruit.Connection(inputs[i].conn_handle);
          if (cc && cc->connected() && !cc->secured()) {
            uint8_t lesc = (inputs[i].kind == KIND_KB) ? 0 : 1;
            Serial.printf("  slot[%u]: requesting (lesc=%u)...\n", i, lesc);
            if (!requestPairingRaw(inputs[i].conn_handle, lesc)) {
              Serial.println("  request failed");
            } else {
              pairing_active_handle = inputs[i].conn_handle;
            }
          } else {
            Serial.printf("  slot[%u]: secured/gone, skipped\n", i);
          }
        }
      }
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

  // 共有accumulator → PC（single-slot chunk送信）。
  // 送信失敗時は減算せずリトライする（欠落ゼロ）。
  // PCリンク周期（15ms）に合わせ14ms間隔で送出する（キュー溢れ・バーストを抑制）
  static uint32_t last_mse_send = 0;
  if (rq_valid && periph_conn_handle != BLE_CONN_HANDLE_INVALID &&
      (millis() - last_mse_send) >= 14)
  {
    last_mse_send = millis();
    int8_t tx_x = (int8_t)(pending_x > 127 ? 127 : (pending_x < -128 ? -128 : pending_x));
    int8_t tx_y = (int8_t)(pending_y > 127 ? 127 : (pending_y < -128 ? -128 : pending_y));
    int8_t tx_wheel = 0;
    int8_t tx_pan = 0;
    if (pending_wheel != 0) {
      tx_wheel = (int8_t)(pending_wheel > 127 ? 127 : (pending_wheel < -128 ? -128 : pending_wheel));
    }
    if (pending_pan != 0) {
      tx_pan = (int8_t)(pending_pan > 127 ? 127 : (pending_pan < -128 ? -128 : pending_pan));
    }

    // 注意：マウスは相対値のため重複排除しない（定速移動の同一chunkを
    // 落とすと止まって見える）。重複排除はフルステートのkeyboard/consumerのみ
    hid_mouse_report_t r = {};
    r.buttons = current_buttons;
    r.x = tx_x;
    r.y = tx_y;
    r.wheel = tx_wheel;
    r.pan = tx_pan;

    if (outputHid.mouseReport(&r))
    {
      periph_tx_ok++;
      pending_x -= tx_x;
      pending_y -= tx_y;
      pending_wheel -= tx_wheel;
      pending_pan -= tx_pan;
      if (pending_x == 0 && pending_y == 0 && pending_wheel == 0 && pending_pan == 0) rq_valid = false;
    }
    else
    {
      periph_tx_fail++;
      tx_fail_mouse++;
      // 減算せず次loopでリトライ（欠落させない）
    }
  }

  // keyboard FIFO → PC（先頭から順に送信。成功でpop、失敗は保持リトライ）
  if (kb_fifo_count > 0 && periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    KbReport* r = &kb_fifo[kb_fifo_head];
    bool dup = last_sent_kb_set &&
               r->mod == last_sent_mod &&
               memcmp(r->keys, last_sent_keys, 6) == 0;
    if (dup)
    {
      tx_dup_suppressed++;
      kb_fifo_head = (kb_fifo_head + 1) % KB_FIFO_DEPTH;
      kb_fifo_count--;
    }
    else
    {
      hid_keyboard_report_t kr = {};
      kr.modifier = r->mod;
      memcpy(kr.keycode, r->keys, 6);
      if (outputHid.keyboardReport(&kr))
      {
        periph_tx_ok++;
        kb_fifo_head = (kb_fifo_head + 1) % KB_FIFO_DEPTH;
        kb_fifo_count--;
        last_sent_mod = r->mod;
        memcpy(last_sent_keys, r->keys, 6);
        last_sent_kb_set = true;
      }
      else
      {
        periph_tx_fail++;
        tx_fail_kb++;
      }
    }
  }

  // consumer FIFO → PC（成功まで保持）
  if (cons_count > 0 && periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    uint16_t u = cons_fifo[cons_head];
    bool dup = (u == last_sent_usage);
    if (dup)
    {
      tx_dup_suppressed++;
      cons_head = (cons_head + 1) % CONS_FIFO_DEPTH;
      cons_count--;
    }
    else
    {
      if (outputHid.consumerReport(u))
      {
        periph_tx_ok++;
        cons_head = (cons_head + 1) % CONS_FIFO_DEPTH;
        cons_count--;
        last_sent_usage = u;
      }
      else
      {
        periph_tx_fail++;
        tx_fail_consumer++;
      }
    }
  }

  if (digitalRead(LED_BUILTIN) == LOW)
  {
    static uint32_t last_led = 0;
    if (millis() - last_led > 10) digitalWrite(LED_BUILTIN, HIGH);
    else if (last_led == 0) last_led = millis();
    if (digitalRead(LED_BUILTIN) == LOW) last_led = millis();
  }

  // スロット満杯時はスキャン停止（radio timeの50%を食うため。
  // 空きが出たらrestartOnDisconnectで自動再開）。
  // 1台以上接続中は低デューティ（400ms/20ms）に落として無線を空ける
  {
    static int8_t prev_tier = -1;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 3; i++) {
      if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) n++;
    }
    int8_t tier = (n >= 3) ? 2 : (n >= 1 ? 1 : 0);
    if (tier != prev_tier) {
      if (tier == 2) {
        Bluefruit.Scanner.stop();
        Serial.println("Slots full: scanner stopped");
      } else if (tier == 1) {
        Bluefruit.Scanner.stop();
        Bluefruit.Scanner.setInterval(640, 32);
        Bluefruit.Scanner.start(0);
        Serial.println("1+ connected: low-duty scan (400/20ms)");
      } else {
        Bluefruit.Scanner.stop();
        Bluefruit.Scanner.setInterval(160, 80);
        Bluefruit.Scanner.start(0);
        Serial.println("No links: normal scan");
      }
      prev_tier = tier;
    }
  }

  // 5秒統計
  static uint32_t last_stats = 0;
  if (millis() - last_stats >= 5000)
  {
    last_stats = millis();
    InputDev* pop = dev_by_kind(KIND_POP);
    InputDev* mt  = dev_by_kind(KIND_MT750S);
    InputDev* kb  = dev_by_kind(KIND_KB);
    Serial.printf("Stats: POP_rx=%lu MT_rx=%lu KB_rx=%lu KB_cons=%lu enq=%lu dup=%lu TX_OK=%lu FAIL=%lu(m=%lu/k=%lu/c=%lu) PC=%s ADV=%lu HID=%lu\n",
                  pop ? pop->rx_count : 0, mt ? mt->rx_count : 0,
                  kb ? kb->rx_count : 0, kb_consumer_rx_count,
                  rq_enqueue_count, tx_dup_suppressed,
                  periph_tx_ok, periph_tx_fail,
                  tx_fail_mouse, tx_fail_kb, tx_fail_consumer,
                  periph_conn_handle != BLE_CONN_HANDLE_INVALID ? "yes" : "no",
                  scan_adv_total, scan_adv_hid);
    if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
    {
      BLEConnection* pc = Bluefruit.Connection(periph_conn_handle);
      Serial.printf("  PC link: interval=%u (%.2fms)\n",
                    pc->getConnectionInterval(),
                    pc->getConnectionInterval() * 1.25);
    }
    for (uint8_t i = 0; i < 3; i++) {
      if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) {
        BLEConnection* cc = Bluefruit.Connection(inputs[i].conn_handle);
        Serial.printf("  in[%u]: kind=%d interval=%u (%.2fms)\n",
                      i, (int)inputs[i].kind,
                      cc->getConnectionInterval(),
                      cc->getConnectionInterval() * 1.25);
      }
    }
  }
}
