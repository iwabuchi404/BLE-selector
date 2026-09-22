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
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <Fonts/FreeMonoBold9pt7b.h>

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
  bool      from_minimal_adv = false;  // ペイロード極小のconnectable広告経由の接続か
  uint8_t   addr[6] = {0,0,0,0,0,0};
  bool      enabled = true;            // OFFのときレポートを中継しない（エンコーダUI）
};

static InputDev inputs[3];  // POP / MT750S / KB
static uint16_t periph_conn_handle = BLE_CONN_HANDLE_INVALID;

// =========================================================================
// E-Ink status display (HINK-E0213A04 / IL3895 via SMPL_2021.7.22_V2 P4)
//   BUSY->D0  RST->D1  DC->D2  CS->D7  CLK->D8(SCK)  MOSI->D10  BTN->D9
//   エンコーダ SW->D3 A->D5 B->D4  モード切替/PCペアリングボタン->D9
// =========================================================================

#define PIN_EPD_BUSY D0
#define PIN_EPD_RST  D1
#define PIN_EPD_DC   D2
#define PIN_EPD_CS   D7
#define PIN_BTN      D9   // UIモード切替(短押し)/PCペアリング(長押し)ボタン
#define PIN_ENC_A    D5   // ロータリーエンコーダ A相（配線都合でB相と入替）
#define PIN_ENC_B    D4   // ロータリーエンコーダ B相
#define PIN_ENC_SW   D3   // エンコーダ押しボタン

// LUT書込み・partial mode確認のためprotectedメンバを公開
class GxEPD2_213_Ext : public GxEPD2_213
{
  public:
    GxEPD2_213_Ext(int16_t cs, int16_t dc, int16_t rst, int16_t busy)
      : GxEPD2_213(cs, dc, rst, busy) {}
    bool inPartialMode() { return _using_partial_mode; }
    void writeLut(const uint8_t* lut, uint16_t len)
    {
      _writeCommand(0x32);
      for (uint16_t i = 0; i < len; i++) _writeData(lut[i]);
    }
};

static GxEPD2_BW<GxEPD2_213_Ext, GxEPD2_213::HEIGHT> eink(
    GxEPD2_213_Ext(PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY));

// 部分更新LUT（0x32でRAMへ書込。OTP系は触らない）
// 高速パス: TP0A=8で実測155ms。後続の品質パスが描き直すため攻めた値も可(5-6で~110-125ms)
// 品質パス: TP0A=15（GxEPD2標準相当、実測265ms）
#define EPD_TP0A_FAST 8
#define EPD_TP0A_STD  15
static uint8_t eink_lut_fast[29] = {
  0x18,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00,
  EPD_TP0A_FAST, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
static uint8_t eink_lut_std[29] = {
  0x18,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00,
  EPD_TP0A_STD, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// 更新モード
#define EINK_FULL 0   // 全体リフレッシュ（ゴースト消去）
#define EINK_FAST 1   // 高速partial（即フィードバック用）
#define EINK_NORM 2   // 標準partial（品質パス用）

static uint32_t eink_sig = 0xFFFFFFFF;    // 表示中の状態シグネチャ
static uint32_t eink_dirty_since = 0;     // 変更検出時刻（0=dirtyなし）
static uint32_t eink_settle_since = 0;    // 品質パス予約時刻（0=なし）
static uint8_t  eink_partial_count = 0;   // 連続partial回数（定期的にfull clean）
static bool     eink_enable = false;      // D9押下で起動時スキップ（デバッグ用）

// --- ロータリーエンコーダUI ---
static int8_t   ui_focus = 0;             // 接続中デバイスリスト内のフォーカス位置(0始まり)
static uint8_t  enc_prev_ab = 0;
static int8_t   enc_accum = 0;
static bool     sw_raw_last = false;
static bool     sw_state = false;
static uint32_t sw_change_at = 0;
static uint32_t sw_down_since = 0;
static bool     sw_long_fired = false;
static bool     ui_pairing = false;        // ペアリングモード（グローバル。新規HIDのみ受付）
static uint32_t ui_pairing_since = 0;
#define UI_PAIRING_TIMEOUT_MS 60000

// --- PC選択モード：bondは複数保持・接続は1本 ---
#define PC_LIST_MAX 5
struct PcEntry {
  ble_gap_addr_t id_addr;   // peer identity address（bondキー由来）
  ble_gap_irk_t  irk;       // RPA解決用
  char           name[20];
};
static PcEntry  pc_list[PC_LIST_MAX];
static uint8_t  pc_count = 0;
static int8_t   pc_selected = -1;        // -1 = 未選択（bond済みなら誰でも可）
static int8_t   pc_focus = 0;            // PCモードのフォーカス位置
static uint8_t  ui_mode = 0;             // 0=デバイス 1=PC選択
static bool     ui_pc_pairing = false;   // PCペアリングモード（新規PC受付窓）
static uint32_t ui_pc_pairing_since = 0;
static uint32_t pc_rescan_at = 0;        // bond保存遅延後のリスト再スキャン予約

// ThinkBook用接続ハンドル（単一KB前提。inputs[KB]のミラー）
static uint16_t kb_conn_handle = BLE_CONN_HANDLE_INVALID;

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
static volatile uint32_t last_hid_rx_ms = 0;  // 直近のHID入力時刻（E-Ink FULL延期判定用）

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
  last_hid_rx_ms = millis();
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
// minimal広告経由の接続か（bond済み再接続想定→pair-firstしない）
static volatile bool pending_minimal_adv = false;
// initiator要求先（タイムアウト時のペナルティ用）
static uint8_t pending_target_addr[6] = {0,0,0,0,0,0};
static bool pending_target_valid = false;
// 接続失敗ペナルティ（0x3E連発防止。誤接続60s／通常再接続5sのバックオフ）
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

// minimal-ADV接続の連続失敗カウンタ。
// RPA機器はアドレスがローテーションするのでper-addressペナルティを素通りする。
// そのため失敗はグローバルに数え、minimal-ADV接続自体を指数バックオフで抑制する
static uint8_t  minadv_fail_streak = 0;
static uint32_t minadv_block_until = 0;
static InputKind seen_lookup(const uint8_t* addr);

static void minadv_note_failure(void)
{
  if (minadv_fail_streak < 8) minadv_fail_streak++;
  uint32_t backoff = 60000UL << (minadv_fail_streak - 1);
  if (backoff > 300000UL) backoff = 300000;  // 最大5分
  minadv_block_until = millis() + backoff;
  Serial.printf("Minimal-ADV fail streak=%u, blocking new connects %lus\n",
                minadv_fail_streak, backoff / 1000);
}

// 抑制中か（学習済みアドレス=正常bond機器の再接続はバイパス可）
static bool minadv_blocked(const uint8_t* addr)
{
  if ((int32_t)(millis() - minadv_block_until) >= 0) return false;
  return seen_lookup(addr) == KIND_UNKNOWN;
}
// 遅延ペアリング用（directed接続で自動暗号化が来ない場合の一度だけ要求）
static uint16_t pending_pair_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t pending_pair_deadline = 0;
// Central同時認証は1枠のみ（central_sec_count=1）のため直列化する
static uint16_t pairing_active_handle = BLE_CONN_HANDLE_INVALID;

// requestPairing相当をraw err付きで実行。戻り値：true=開始成功
// secured済みチェックは呼び出し側で行うこと
static bool requestPairingRaw(uint16_t conn_handle, InputKind kind)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return false;
  // ライブラリ既定と同一のsec params（Just Works, bond）
  ble_gap_sec_params_t params = {};
  params.bond = 1;
  params.mitm = 0;
  // ThinkBookはレガシーペアリング限定（lesc=0で成立実績あり）
  params.lesc = (kind == KIND_KB) ? 0 : 1;
  params.keypress = 0;
  params.io_caps = BLE_GAP_IO_CAPS_NONE;
  params.oob = 0;
  params.min_key_size = 7;
  params.max_key_size = 16;
  params.kdist_own.enc = 1;
  // ThinkBookにはidentity(IRK)を配布しない。
  // 配布するとキーボードが我々をresolving listに登録し、再接続時に
  // staticアドレスのCONNECT_INDを解決失敗で落とす（0x3E連発）ため
  params.kdist_own.id = (kind == KIND_KB) ? 0 : 1;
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

static void nbad_clear(void)
{
  for (uint8_t i = 0; i < 4; i++) nbad[i].used = false;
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

// Central bondを名前で一括削除（'k'コマンド用）。
// ThinkBookはidentityがチャンネル/ペアリング毎に変わるため固定アドレスでは消せない
static int bond_remove_by_name_cntr(const char* match)
{
  int removed = 0;
  Adafruit_LittleFS_Namespace::File dir(InternalFS);
  if (!dir.open(BOND_DIR_CNTR, Adafruit_LittleFS_Namespace::FILE_O_READ)) return 0;
  Adafruit_LittleFS_Namespace::File file(InternalFS);
  while ( (file = dir.openNextFile(Adafruit_LittleFS_Namespace::FILE_O_READ)) )
  {
    bool matched = false;
    char devname[64] = {0};
    if (!file.isDirectory())
    {
      int keylen = file.read();
      if (keylen > 0)
      {
        file.seek(keylen + file.position());
        int nlen = file.read();
        if (nlen > 0 && nlen < (int)sizeof(devname))
        {
          file.read((uint8_t*)devname, nlen);
          devname[nlen - 1] = 0;  // nameはNUL込みで保存されている
          matched = (strstr(devname, match) != NULL);
        }
      }
    }
    if (matched)
    {
      char path[80];
      snprintf(path, sizeof(path), BOND_DIR_CNTR "/%s", file.name());
      file.close();
      InternalFS.remove(path);
      Serial.printf("  removed %s (\"%s\")\n", path, devname);
      removed++;
    }
    else
    {
      file.close();
    }
  }
  dir.close();
  return removed;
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

// --- Report Map (0x2A4B) read state ---
static uint16_t kb_report_map_handle = 0;
static uint16_t kb_report_map_offset = 0;
static uint8_t  kb_report_map_buf[512];
static uint16_t kb_report_map_len = 0;

// --- Report characteristics ---
#define KB_MAX_REPORT_CHARS 8
struct KbReportChar {
  uint16_t value_handle;
  uint16_t cccd_handle;
  uint8_t  report_id;
  uint8_t  report_type;  // 1=Input, 2=Output, 3=Feature
  bool     cccd_enabled;
};
static KbReportChar kb_report_chars[KB_MAX_REPORT_CHARS];
static uint8_t kb_report_char_count = 0;

// --- CCCD有効化パイプライン状態 ---
enum KbGattState {
  KB_GATT_IDLE,
  KB_GATT_CCCD_WRITE,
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
static volatile uint32_t kb_rx_count        = 0;
static volatile uint32_t kb_consumer_rx_count = 0;
static volatile uint32_t kb_unknown_rx_count  = 0;
static uint16_t kb_hvx_log_count = 0;

// --- Forward declarations (KB) ---
void startKbHogpSetup(uint16_t conn_handle);
void parseKbReportMap(void);
void kbHandleHvx(uint16_t conn_handle, ble_gattc_evt_hvx_t* hvx);
void relayKbKeyboardReport(uint8_t modifier, const uint8_t keycodes[6]);
void relayKbConsumerReport(uint16_t usage);
KbReportChar* kbFindReportCharByValueHandle(uint16_t handle);
KbReportIdInfo* kbFindReportIdInfo(uint8_t report_id);
void kbDisconnectReset(void);
static int uiFocusSlot(void);

// --- E-Ink表示 ---
// 接続状態のシグネチャ（kind×接続有無×PCリンク×UI状態）を計算。変化検出に使う
static uint32_t einkComputeSig(void)
{
  uint32_t sig = (periph_conn_handle != BLE_CONN_HANDLE_INVALID) ? 1 : 0;
  sig = sig * 2 + (uint32_t)ui_mode;
  sig = sig * 4 + (uint32_t)(ui_focus & 3);
  sig = sig * 4 + (uint32_t)(pc_focus & 3);
  sig = sig * 8 + (uint32_t)(pc_selected < 0 ? 7 : (pc_selected & 7));
  // ペアリングモード：残り秒を10秒単位で含めてカウントダウン描画を駆動
  sig = sig * 8 + (ui_pairing ?
      (uint32_t)((UI_PAIRING_TIMEOUT_MS - (millis() - ui_pairing_since)) / 10000 + 1) : 0);
  sig = sig * 8 + (ui_pc_pairing ?
      (uint32_t)((UI_PAIRING_TIMEOUT_MS - (millis() - ui_pc_pairing_since)) / 10000 + 1) : 0);
  for (uint8_t i = 0; i < 3; i++)
    sig = sig * 33 + (uint32_t)inputs[i].kind * 8 +
          (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID ? 4 : 0) +
          (inputs[i].enabled ? 2 : 0);
  // PC bondリスト（名前の軽量ハッシュ）
  uint32_t ph = pc_count;
  for (uint8_t i = 0; i < pc_count; i++)
    for (const char* p = pc_list[i].name; *p; p++) ph = ph * 31 + (uint8_t)*p;
  sig = sig * 131 + ph;
  return sig;
}

// 接続中PCがpc_listの何番か（不明・未接続は-1）。軽量（メモリ上のIRK照合のみ）
static int pcConnIndex(void);

// 状態画面描画（横置き 250x122）。接続中デバイスのみリスト表示
static void einkDrawStatus(void)
{
  static const char* kind_name[] = { "HID?", "POP", "MT750S", "ThinkBook" };
  uiFocusSlot();  // 接続数変動でui_focusがはみ出していたらクランプ
  eink.setRotation(1);
  eink.setFont(&FreeMonoBold9pt7b);
  eink.setTextColor(GxEPD_BLACK);
  eink.fillScreen(GxEPD_WHITE);
  eink.setCursor(4, 16);
  eink.print(ui_mode == 1 ? "PC SELECT" : "BLE SELECTOR");
  if (ui_pc_pairing || ui_pairing)
  {
    // モード表示＋残り秒（9pt等幅=約12px/字で右寄せ、折り返し防止）
    uint32_t rem = (UI_PAIRING_TIMEOUT_MS -
        (millis() - (ui_pc_pairing ? ui_pc_pairing_since : ui_pairing_since))) / 1000;
    char buf[16];
    snprintf(buf, sizeof(buf), "%s%lu", ui_pc_pairing ? "PC PAIR " : "PAIR ", (unsigned long)rem);
    eink.setCursor(eink.width() - (int)strlen(buf) * 12, 16);
    eink.print(buf);
  }
  eink.drawFastHLine(0, 24, eink.width(), GxEPD_BLACK);

  if (ui_mode == 1)
  {
    // --- PC選択モード：bond済みPC一覧 ---
    int conn_idx = pcConnIndex();
    if (pc_focus >= (int8_t)pc_count) pc_focus = pc_count - 1;
    if (pc_focus < 0) pc_focus = 0;
    for (uint8_t i = 0; i < pc_count; i++)
    {
      int y = 50 + i * 22;
      bool foc = (i == pc_focus);
      if (foc)
      {
        eink.fillRect(0, y - 14, eink.width(), 20, GxEPD_BLACK);
        eink.setTextColor(GxEPD_WHITE);
      }
      if (i == conn_idx) eink.fillCircle(12, y - 5, 4, foc ? GxEPD_WHITE : GxEPD_BLACK);
      else               eink.drawCircle(12, y - 5, 4, foc ? GxEPD_WHITE : GxEPD_BLACK);
      eink.setCursor(24, y);
      eink.print(pc_list[i].name);
      if (i == pc_selected) eink.print(" *");
      if (foc) eink.setTextColor(GxEPD_BLACK);
    }
    if (pc_count == 0)
    {
      eink.setCursor(24, 50);
      eink.print(ui_pc_pairing ? "WAITING..." : "NO PC BONDS");
    }
    {
      int y = 116;
      bool conn = periph_conn_handle != BLE_CONN_HANDLE_INVALID;
      if (conn) eink.fillCircle(12, y - 5, 4, GxEPD_BLACK);
      else      eink.drawCircle(12, y - 5, 4, GxEPD_BLACK);
      eink.setCursor(24, y);
      if (conn && conn_idx >= 0) eink.printf("PC: %s", pc_list[conn_idx].name);
      else eink.print(conn ? "PC CONNECTED" : "PC ---");
    }
    return;
  }

  uint8_t row = 0;
  for (uint8_t i = 0; i < 3; i++)
  {
    if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID) continue;
    int y = 50 + row * 22;
    bool foc = (row == ui_focus);
    uint16_t fg = foc ? GxEPD_WHITE : GxEPD_BLACK;
    if (foc)
    {
      eink.fillRect(0, y - 14, eink.width(), 20, GxEPD_BLACK);  // フォーカス行を反転
      eink.setTextColor(GxEPD_WHITE);
    }
    eink.fillCircle(12, y - 5, 4, fg);
    eink.setCursor(24, y);
    eink.print(kind_name[inputs[i].kind & 3]);
    if (!inputs[i].enabled) eink.print(" OFF");
    if (foc) eink.setTextColor(GxEPD_BLACK);
    row++;
  }
  if (row == 0)
  {
    eink.setCursor(24, 50);
    eink.print(ui_pairing ? "WAITING..." : "NO DEVICES");
  }
  {
    int y = 116;
    bool conn = periph_conn_handle != BLE_CONN_HANDLE_INVALID;
    int ci = conn ? pcConnIndex() : -1;
    if (conn) eink.fillCircle(12, y - 5, 4, GxEPD_BLACK);
    else      eink.drawCircle(12, y - 5, 4, GxEPD_BLACK);
    eink.setCursor(24, y);
    if (conn && ci >= 0) eink.printf("PC: %s", pc_list[ci].name);
    else eink.print(conn ? "PC CONNECTED" : "PC ---");
  }
}

// 画面更新実行。mode=EINK_FULL/FAST/NORM
static void einkUpdate(uint8_t mode)
{
  uint32_t t0 = micros();
  static const char* names[] = { "full", "fast", "norm" };
  Serial.printf("EPD: %s update start\n", names[mode]);
  if (mode == EINK_FULL)
  {
    eink.setFullWindow();
    eink.firstPage();
    do { einkDrawStatus(); } while (eink.nextPage());
    eink_partial_count = 0;
  }
  else
  {
    // partial modeへの初回突入時は_Init_Partが標準LUTを書く。
    // 既にpartial mode中なら今回のモード用LUTに差し替えてから更新する
    bool entering = !eink.epd2.inPartialMode();
    if (!entering)
      eink.epd2.writeLut(mode == EINK_FAST ? eink_lut_fast : eink_lut_std, 29);
    eink.setPartialWindow(0, 0, eink.width(), eink.height());
    eink.firstPage();
    do { einkDrawStatus(); } while (eink.nextPage());
    // 突入時の更新は標準LUTで走ったので、次回用に高速LUTをステージ
    if (entering) eink.epd2.writeLut(eink_lut_fast, 29);
    eink_partial_count++;
  }
  Serial.printf("E-Ink %s update: %lu ms\n", names[mode],
                (unsigned long)((micros() - t0) / 1000));
}

// --- エンコーダUI操作 ---

// 接続中スロット数（表示・フォーカス移動の対象）
static uint8_t ui_active_count(void)
{
  uint8_t n = 0;
  for (uint8_t i = 0; i < 3; i++)
    if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID) n++;
  return n;
}

// 接続中リストのnth番目がinputsの何番かを返す（なければ0xFF）
static uint8_t ui_active_slot(uint8_t nth)
{
  for (uint8_t i = 0; i < 3; i++)
    if (inputs[i].conn_handle != BLE_CONN_HANDLE_INVALID && nth-- == 0) return i;
  return 0xFF;
}

// フォーカス対象のスロット番号（リスト変動でui_focusをクランプ。無ければ-1）
static int uiFocusSlot(void)
{
  uint8_t n = ui_active_count();
  if (n == 0) return -1;
  if (ui_focus >= (int8_t)n) ui_focus = n - 1;
  if (ui_focus < 0) ui_focus = 0;
  return ui_active_slot((uint8_t)ui_focus);
}

// 新規デバイスが入れる空きスロット（kind未解決かつ未接続）
static bool uiFreeSlot(void)
{
  for (uint8_t i = 0; i < 3; i++)
    if (inputs[i].conn_handle == BLE_CONN_HANDLE_INVALID &&
        inputs[i].kind == KIND_UNKNOWN) return true;
  return false;
}

// 短押し：スロットのON/OFF切替（OFFでレポート中継を止める）
static void uiToggleSlot(uint8_t i)
{
  InputDev* dev = &inputs[i];
  if (dev->enabled)
  {
    // 押しっぱなし状態のまま無効化されるとPC側で固着するため中立を流す
    // （enabled=falseにしてからだとリレー関数側でブロックされるので先に送る）
    if (dev->kind == KIND_KB) relayKbKeyboardReport(0, (const uint8_t[6]){0});
    else rqEnqueueAccum(0, 0, 0, 0, 0);
  }
  dev->enabled = !dev->enabled;
  Serial.printf("UI: slot %d enabled=%d\n", i, dev->enabled);
}

// 長押し：グローバルペアリングモードのON/OFF。
// ON中は未知HIDデバイスの新規接続を受け付け、60秒または再長押しで解除
static void uiSetPairing(bool on)
{
  if (on == ui_pairing) return;
  ui_pairing = on;
  ui_pairing_since = millis();
  if (on)
  {
    nbad_clear();  // 過去にスキップした未知HIDの再試行を許可
    Serial.printf("UI: pairing mode ON (free slot=%d)\n", (int)uiFreeSlot());
  }
  else
  {
    Serial.println("UI: pairing mode OFF");
  }
}

// --- PC選択モード（peripheral bond複数保持、接続は1本） ---

// BOND_DIR_PRPHを列挙してpc_listを再構築
static void pcScanBonds(void)
{
  pc_count = 0;
  Adafruit_LittleFS_Namespace::File dir(InternalFS);
  if (!dir.open(BOND_DIR_PRPH, Adafruit_LittleFS_Namespace::FILE_O_READ)) return;
  Adafruit_LittleFS_Namespace::File file(InternalFS);
  while (pc_count < PC_LIST_MAX &&
         (file = dir.openNextFile(Adafruit_LittleFS_Namespace::FILE_O_READ)))
  {
    if (!file.isDirectory())
    {
      int keylen = file.read();
      if (keylen == (int)sizeof(bond_keys_t))
      {
        bond_keys_t keys;
        file.read((uint8_t*)&keys, keylen);
        int nlen = file.read();
        char nm[sizeof(pc_list[0].name)] = {0};
        if (nlen > 0)
        {
          int rd = nlen < (int)sizeof(nm) ? nlen : (int)sizeof(nm) - 1;
          file.read((uint8_t*)nm, rd);
          nm[sizeof(nm) - 1] = 0;
        }
        PcEntry* e = &pc_list[pc_count++];
        e->id_addr = keys.peer_id.id_addr_info;
        e->irk     = keys.peer_id.id_info;
        strncpy(e->name, nm, sizeof(e->name) - 1);
        e->name[sizeof(e->name) - 1] = 0;
        if (!e->name[0])
          snprintf(e->name, sizeof(e->name), "PC-%02X%02X",
                   e->id_addr.addr[4], e->id_addr.addr[5]);
      }
    }
    file.close();
  }
  dir.close();
  if (pc_focus >= (int8_t)pc_count) pc_focus = pc_count - 1;
  if (pc_focus < 0) pc_focus = 0;
  Serial.printf("PC bonds: %u\n", pc_count);
}

// 接続中peripheral peerがpc_listの何番か（不明・未接続は-1）
static int pcMatchPeer(uint16_t conn_handle)
{
  if (conn_handle == BLE_CONN_HANDLE_INVALID) return -1;
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return -1;
  ble_gap_addr_t peer = conn->getPeerAddr();
  for (uint8_t i = 0; i < pc_count; i++)
  {
    if (memcmp(peer.addr, pc_list[i].id_addr.addr, 6) == 0) return i;
    if (peer.addr_type == BLE_GAP_ADDR_TYPE_RANDOM_PRIVATE_RESOLVABLE &&
        Bluefruit.Security.resolveAddress(&peer, &pc_list[i].irk)) return i;
  }
  return -1;
}

static int pcConnIndex(void)
{
  return pcMatchPeer(periph_conn_handle);
}

// 短押し（PCモード）：フォーカス中のPCを選択して切替
static void pcSelect(uint8_t idx)
{
  if (idx >= pc_count) return;
  pc_selected = (int8_t)idx;
  Serial.printf("UI: PC selected [%d] %s\n", idx, pc_list[idx].name);
  if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
    int cur = pcMatchPeer(periph_conn_handle);
    if (cur != pc_selected)
    {
      Serial.println("UI: switching PC link...");
      Bluefruit.disconnect(periph_conn_handle);  // restartOnDisconnectで再広告
    }
  }
  if (!Bluefruit.Advertising.isRunning() &&
      periph_conn_handle == BLE_CONN_HANDLE_INVALID)
  {
    Bluefruit.Advertising.stop();
    startAdv();
  }
}

// 長押し（PCモード）：PCペアリングモードON/OFF。ON中は新規PCを受け付ける
static void uiSetPcPairing(bool on)
{
  if (on == ui_pc_pairing) return;
  ui_pc_pairing = on;
  ui_pc_pairing_since = millis();
  if (on)
  {
    // 接続中はconnectable広告が出ないため、新規PCを受けるには一旦切る
    if (periph_conn_handle != BLE_CONN_HANDLE_INVALID)
      Bluefruit.disconnect(periph_conn_handle);
    Bluefruit.Advertising.stop();
    startAdv();
    Serial.println("UI: PC pairing mode ON");
  }
  else
  {
    Serial.println("UI: PC pairing mode OFF");
  }
}

// --- モード表示LED（RGB内蔵、GPIO消費なし）---
static void uiLedUpdate(void)
{
  if (ui_pc_pairing)
  {
    // PCペアリング中：紫（赤+青）を5Hz点滅
    bool on = ((millis() / 100) & 1) == 0;
    digitalWrite(LED_BLUE,  on  ? LED_STATE_ON : !LED_STATE_ON);
    digitalWrite(LED_RED,   on  ? LED_STATE_ON : !LED_STATE_ON);
    digitalWrite(LED_GREEN, !LED_STATE_ON);
    return;
  }
  if (ui_pairing)
  {
    // デバイスペアリング中：青を5Hz点滅
    bool on = ((millis() / 100) & 1) == 0;
    digitalWrite(LED_BLUE,  on  ? LED_STATE_ON : !LED_STATE_ON);
    digitalWrite(LED_GREEN, !LED_STATE_ON);
  }
  else if (ui_mode == 1)
  {
    // PC選択モード：緑のダブルパルス（2秒周期・40ms×2）
    uint32_t t = millis() % 2000;
    bool on = (t < 40) || (t >= 160 && t < 200);
    digitalWrite(LED_GREEN, on  ? LED_STATE_ON : !LED_STATE_ON);
    digitalWrite(LED_BLUE,  !LED_STATE_ON);
  }
  else
  {
    // 通常：緑の短いハートビート（2秒周期・40ms点灯）
    bool on = (millis() % 2000) < 40;
    digitalWrite(LED_GREEN, on  ? LED_STATE_ON : !LED_STATE_ON);
    digitalWrite(LED_BLUE,  !LED_STATE_ON);
  }
  digitalWrite(LED_RED, !LED_STATE_ON);
}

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

  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  enc_prev_ab = (digitalRead(PIN_ENC_A) ? 2 : 0) | (digitalRead(PIN_ENC_B) ? 1 : 0);
  pcScanBonds();   // peripheral bond一覧を構築（PC選択モード用）
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);

  // E-Ink状態表示：初回はfull refreshで画面を確実に初期化（約4秒ブロック）
  // ボタン(D9)押下中はE-Inkをスキップ（起動ハング時の切り分け用）
  eink_enable = (digitalRead(PIN_BTN) == HIGH);
  Serial.printf("EPD: enable=%d\n", eink_enable);
  if (eink_enable)
  {
    Serial.println("EPD: init");
    eink.init(0);
    Serial.println("EPD: init done");
    einkUpdate(EINK_FULL);
    Serial.println("EPD: first update done");
  }
  // SPI.begin()がD9(MISO)を掴むため、eink.init後にボタン用GPIOへ戻す
  pinMode(PIN_BTN, INPUT_PULLUP);
  eink_sig = einkComputeSig();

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
    // フィールドをほぼ持たないconnectable広告はbond済み機器の再接続burstの
    // 可能性がある（ThinkBookはこの形で再接続する）。学習テーブルでkind解決を試みる
    if (report->type.connectable != 0 && len <= 2)
    {
      uint8_t* addr = report->peer_addr.addr;
      // 真のdirected広告なら宛先を確認：他者宛てへの接続は0x3E即死するため接続しない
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
      // 連続失敗中は未知アドレスのminimal-ADV接続を抑制
      // （RPAでアドレスが回る機器がpen_matchを回避するためグローバル管理）
      if (minadv_blocked(addr)) {
        Bluefruit.Scanner.resume();
        return;
      }
      InputKind k = seen_lookup(addr);
      Serial.printf("ADV minimal %02X:%02X:%02X:%02X:%02X:%02X kind=%d dir=%d -> Connecting\n",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], (int)k,
                    (int)report->type.directed);
      pending_kind = k;
      pending_minimal_adv = true;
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
                           bname, sizeof(bname)))
      {
        kind = classify_name(bname);
      }
      if (kind != KIND_UNKNOWN)
      {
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
      // ペアリングモード中は未知HIDも新規デバイスとして接続を試みる
      if (ui_pairing && report->type.connectable != 0 && uiFreeSlot() &&
          !pen_match(addr) && !addr_busy(addr))
      {
        Serial.printf("ADV unknown-HID %02X:%02X:%02X:%02X:%02X:%02X name=\"%s\" -> Connecting (pairing mode)\n",
                      addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], name);
        pending_kind = KIND_UNKNOWN;
        pending_minimal_adv = false;
        memcpy(pending_target_addr, addr, 6);
        pending_target_valid = true;
        connect_req_pending = true;
        connect_req_deadline = millis() + 6000;
        Bluefruit.Central.connect(report);
        return;
      }
      // 未知HIDはログしてスルー（内訳特定用）
      Serial.printf("ADV unknown-HID %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\"\n",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                    report->rssi, name);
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
  Serial.printf("ADV %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d name=\"%s\" kind=%d\n",
                addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                report->rssi, name, (int)kind);
  Serial.println("-> Connecting");
  // 名前つき広告は学習テーブルに記録（minimal再接続時のkind解決用）
  seen_learn(report->peer_addr.addr, kind);
  pending_kind = kind;
  pending_minimal_adv = false;  // 名前つきはgeneral扱い（stale残留防止）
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

  // bond済みリンクは自動暗号化を待つ（再ペアリングすると0x85失敗になる）。
  // conn->bonded()はstale bondでも真になり得るが、その場合は暗号化失敗後に
  // 遅延ペアリング(3s)が救済するため、bondedなら広告経路を問わず待機する。
  // minimal広告経由も同様に待機（再接続広告はbond済み前提）
  bool from_minimal_adv = pending_minimal_adv;
  pending_minimal_adv = false;
  if (from_minimal_adv || conn->bonded())
  {
    Serial.printf("Input: %s, waiting for auto encryption...\n",
                  from_minimal_adv ? "minimal-adv" : "bonded");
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
      Serial.printf("Input: Requesting pairing (pair-first, kind=%d)\n", (int)pending_kind);
      if (!requestPairingRaw(conn_handle, pending_kind))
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
        inputs[i].from_minimal_adv = from_minimal_adv;
        // ペアリングモード中の新規接続は窓を延長（複数台の連続ペアリング用）
        if (ui_pairing) ui_pairing_since = millis();
        memcpy(inputs[i].addr, pending_target_addr, 6);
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
  pending_minimal_adv = false;
}

// MT750S用HOGP setup（過去実績に合わせてlibrary discover＋raw descriptor探索）
// popHidインスタンスを借用するが、データパスはraw HVXのみ使用
void startMtHogpSetup(uint16_t conn_handle)
{
  Serial.println("MT750S: Starting HOGP setup");
  // マウスは低レイテンシ優先で11.25msを要求（timeout 10sは維持）。
  // MT750S既定8.75msでは他リンクと衝突しsupervision timeoutが頻発した実績がある。
  // 不安定なら16(20ms)へ戻す
  {
    BLEConnection* c = Bluefruit.Connection(conn_handle);
    if (c->requestConnectionParameter(9, 0, 1000)) {
      Serial.println("MT750S: interval requested (11.25ms/10s)");
    } else {
      Serial.println("MT750S: interval request failed");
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

// fresh pairing中か（SEC_PARAMS通過済み or 認証手続き実行中）。
// dev->fresh_pairingはAUTH_STATUSでクリアされるためpairing_active_handleとORする
static bool is_fresh_pairing(uint16_t conn_handle)
{
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev && dev->fresh_pairing) return true;
  if (pairing_active_handle == conn_handle) return true;
  return false;
}

// kind別setup実行部（secured即時・遅延分類・pair_complete遅延の共通本体）
// force_setup=trueの呼出（pair_complete後の遅延実行）はfresh待ちをスキップする
static void setup_link_by_kind(uint16_t conn_handle, InputKind kind, bool fresh, bool force_setup)
{
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) dev->fresh_pairing = false;
  if (kind == KIND_POP)
  {
    // 低レイテンシ優先：interval要求は出さずpeer初期値（実測7.5ms）を維持する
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
    if (fresh && !force_setup)
    {
      Serial.println("KB: secured, waiting for pair-complete to set up...");
      return;
    }
    Serial.println("KB: setting up HID...");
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
  if (conn->getRole() != BLE_GAP_ROLE_CENTRAL)
  {
    // Peripheral側：新規PCのbond完了を検出したらリスト再スキャン
    // （bondファイル保存はada_callback経由で遅延するため800ms後に実施）
    if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded())
    {
      Serial.println("PC pair OK: bond saved, rescanning list...");
      pc_rescan_at = millis() + 800;
    }
    else
    {
      Serial.printf("PC pair failed status=0x%02X\n", auth_status);
    }
    return;
  }
  if (pairing_active_handle == conn_handle) pairing_active_handle = BLE_CONN_HANDLE_INVALID;

  Serial.printf("Pair complete: handle=%u status=0x%02X secured=%d bonded=%d\n",
                conn_handle, auth_status,
                conn->secured() ? 1 : 0, conn->bonded() ? 1 : 0);

  InputDev* dev = dev_by_handle(conn_handle);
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
    if (dev && dev->from_minimal_adv) {
      pen_add(dev->addr);
      minadv_note_failure();
    }
    Bluefruit.disconnect(conn_handle);
  }
}

// 遅延HOGP setup実行部（loopコンテキスト。pair_completeの委譲分）
static void runDeferredSetup(uint16_t conn_handle)
{
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn || !conn->connected()) {
    Serial.println("Deferred setup: gone, skipped");
    return;
  }
  InputDev* dev = dev_by_handle(conn_handle);
  if (dev) dev->fresh_pairing = false;

  // scan時のkindがあれば使い、なければprobe
  InputKind kind = (dev && dev->kind != KIND_UNKNOWN) ? dev->kind : KIND_UNKNOWN;
  if (kind == KIND_UNKNOWN) {
    kind = probe_kind(conn_handle);
  }
  // kind確定済みの非KBはsecured側でsetup済み。KBはsecured側では
  // setupしないためpair_complete成功時は必ずここで実行する
  if (kind != KIND_KB && dev && dev->kind != KIND_UNKNOWN) {
    Serial.println("Deferred setup: already set up, skipped");
    return;
  }
  setup_link_by_kind(conn_handle, kind, false, true);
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
      // 暗号化成功 = 正常なbond機器が戻ったのでminimal-ADV抑制を解除
      if (s->sec_mode.sm >= 1 && s->sec_mode.lv >= 2) {
        minadv_fail_streak = 0;
        minadv_block_until = 0;
      }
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
            kb_gatt_state = KB_GATT_CCCD_WRITE;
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
      // KB path first: CCCD write confirmed -> mark + next write
      if (h == kb_conn_handle && kb_conn_handle != BLE_CONN_HANDLE_INVALID)
      {
        if (kb_gatt_state == KB_GATT_CCCD_WRITE &&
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
        hvx_log_count++;  // UNKNOWN-kind機器の通知洪水でprintfが無限発火するのを防ぐ
      }
      // MT750S接続のhandle=29のみ処理（POPはlibrary経由）
      InputDev* dev = dev_by_handle(h);
      if (!dev || dev->kind != KIND_MT750S || !dev->enabled) break;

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

  Serial.println("KB: Reading Report Map (handle=51)...");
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
  InputDev* dev = dev_by_kind(KIND_KB);
  if (dev && !dev->enabled) return;  // OFF中は中継しない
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
  InputDev* dev = dev_by_kind(KIND_KB);
  if (dev && !dev->enabled) return;  // OFF中は中継しない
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
  kb_report_map_len = 0;
  kb_gatt_state = KB_GATT_IDLE;
  kb_gatt_index = 0;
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

  InputDev* dev = dev_by_kind(KIND_KB);
  if (dev) dev->rx_count++;
  last_hid_rx_ms = millis();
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
    // directed広告経由(他者宛て誤接続の可能性)は長め、それ以外は短めにして再接続チャンスを残す
    if (reason == 0x3E) {
      pen_add_ex(dev->addr, dev->from_minimal_adv ? 60000 : 5000);
      if (dev->from_minimal_adv) minadv_note_failure();
    }
    dev->from_minimal_adv = false;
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
    dev->enabled = true;   // スロットが空いたら次のデバイスはONで始める
  }
  // 空きが出たらスキャン再開（restartOnDisconnectだけでは戻らない場合があるため明示）
  Serial.println("Restarting scan after disconnect");
  Bluefruit.Scanner.start(0);
}

// --- Peripheral callbacks ---

void periph_connect_callback(uint16_t conn_handle)
{
  int idx = pcMatchPeer(conn_handle);
  if (ui_pc_pairing)
  {
    // PCペアリング中：新規を含め誰でも受付。接続毎にタイマー延長
    ui_pc_pairing_since = millis();
  }
  else if (idx < 0)
  {
    Serial.println("Output: unbonded central, rejecting (PC pairing off)");
    Bluefruit.disconnect(conn_handle);
    return;
  }
  else if (pc_selected >= 0 && idx != pc_selected)
  {
    Serial.printf("Output: PC '%s' is not selected, rejecting\n", pc_list[idx].name);
    Bluefruit.disconnect(conn_handle);
    return;
  }
  else
  {
    pc_selected = idx;  // 接続してきたbond済みPCを自動選択
  }
  periph_conn_handle = conn_handle;
  Serial.printf("Output: PC connected (bond idx=%d)\n", idx);
  // 広告側PPP(7.5ms)が無視され15msで張られるケースがあるため、
  // 接続後にL2CAPパラメータ更新で7.5msを再要求する（PCが拒否すれば現状維持）
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (conn) conn->requestConnectionParameter(6, 0, 400);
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
  InputDev* dev = dev_by_kind(KIND_POP);
  if (dev && !dev->enabled) return;  // OFF中は中継しない
  rqEnqueueAccum(report->x, report->y, report->wheel, report->pan, report->buttons);
  if (dev) dev->rx_count++;
}

// --- Main loop ---

static volatile uint32_t loop_count = 0;  // loop回転数（Statsで実効Hz算出用）

void loop()
{
  loop_count++;
  // E-Ink状態表示：2段更新。
  //   変化から100ms後 → 高速partial（即フィードバック、薄くてもよい）
  //   さらに1.5秒無変化 → 標準partial（品質パス、ちゃんと描き直す）
  //   品質パス30回毎 → full refresh（ゴースト消去）
  {
    uint32_t sig = einkComputeSig();
    if (sig != eink_sig)
    {
      eink_sig = sig;
      eink_dirty_since = millis();
      eink_settle_since = 0;   // 変化が続く間は品質パスを仕切り直す
    }
    if (eink_dirty_since && (int32_t)(millis() - eink_dirty_since) >= 100)
    {
      eink_dirty_since = 0;
      if (eink_enable)
      {
        einkUpdate(EINK_FAST);
        eink_settle_since = millis();  // 品質パスを予約
      }
    }
    if (eink_settle_since && (int32_t)(millis() - eink_settle_since) >= 1500)
    {
      eink_settle_since = 0;
      if (eink_enable)
      {
        eink_partial_count++;
        // FULLは約4秒ブロッキングでHID中継が止まるので、
        // 直近2秒に入力があった場合はNORMで済ませ次の沈静化で再判定する
        bool want_full = eink_partial_count >= 30;
        bool input_idle = (int32_t)(millis() - last_hid_rx_ms) >= 2000;
        einkUpdate((want_full && input_idle) ? EINK_FULL : EINK_NORM);
      }
    }
  }

  // ロータリーエンコーダ：A/B相をポーリングでクアドラチャデコード。
  // EC11系は1デタント=4遷移なので|accum|>=4で1ステップ
  {
    static const int8_t tt[16] = {
      0, -1, +1, 0,
      +1, 0, 0, -1,
      -1, 0, 0, +1,
      0, +1, -1, 0
    };
    uint8_t ab = (digitalRead(PIN_ENC_A) ? 2 : 0) | (digitalRead(PIN_ENC_B) ? 1 : 0);
    enc_accum += tt[(enc_prev_ab << 2) | ab];
    enc_prev_ab = ab;
    if (enc_accum >= 4 || enc_accum <= -4)
    {
      int dir = (enc_accum >= 4) ? 1 : -1;
      enc_accum = 0;
      if (ui_mode == 1)
      {
        // PC選択モード：回転で即座に接続先を切替（フォーカス=選択が一体）
        if (pc_count > 0)
        {
          pc_focus = (pc_focus + dir + pc_count) % pc_count;
          pcSelect((uint8_t)pc_focus);
        }
      }
      else
      {
        uint8_t n = ui_active_count();
        if (n > 0) { ui_focus = (ui_focus + dir + n) % n; Serial.printf("UI: focus=%d\n", ui_focus); }
      }
    }
  }
  // エンコーダSW：25msデバウンス。
  //   デバイスモード: 短押し=ON/OFF、長押し(2s)=デバイスペアリング切替
  //   PC選択モード: 短押し=フォーカスPCへ切替、長押し(2s)=PCペアリング切替
  {
    bool raw = (digitalRead(PIN_ENC_SW) == LOW);
    if (raw != sw_raw_last) { sw_raw_last = raw; sw_change_at = millis(); }
    if (raw != sw_state && (int32_t)(millis() - sw_change_at) >= 25)
    {
      sw_state = raw;
      if (sw_state)
      {
        sw_down_since = millis();
        sw_long_fired = false;
      }
      else if (!sw_long_fired && (int32_t)(millis() - sw_down_since) < 2000)
      {
        if (ui_mode == 1)
        {
          if (pc_focus >= 0 && pc_focus < (int8_t)pc_count) pcSelect((uint8_t)pc_focus);
        }
        else
        {
          int s = uiFocusSlot();
          if (s >= 0) uiToggleSlot((uint8_t)s);
        }
      }
    }
    if (sw_state && !sw_long_fired && (int32_t)(millis() - sw_down_since) >= 2000)
    {
      sw_long_fired = true;
      if (ui_mode == 1) uiSetPcPairing(!ui_pc_pairing);
      else              uiSetPairing(!ui_pairing);
    }
  }
  // ペアリングモードのタイムアウト
  if (ui_pairing && (int32_t)(millis() - ui_pairing_since) >= UI_PAIRING_TIMEOUT_MS)
    uiSetPairing(false);
  if (ui_pc_pairing && (int32_t)(millis() - ui_pc_pairing_since) >= UI_PAIRING_TIMEOUT_MS)
    uiSetPcPairing(false);
  // PC bond保存（遅延）後のリスト再スキャン＋接続中PCを選択状態に
  if (pc_rescan_at && (int32_t)(millis() - pc_rescan_at) >= 0)
  {
    pc_rescan_at = 0;
    pcScanBonds();
    int idx = pcConnIndex();
    if (idx >= 0) pc_selected = idx;
  }
  // モード表示LED
  uiLedUpdate();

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
    pending_minimal_adv = false;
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
        if (!requestPairingRaw(h, dh ? dh->kind : KIND_UNKNOWN))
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
          inputs[i].from_minimal_adv = false;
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
      // ThinkBook bond一括削除（identityは毎回変わるため名前マッチ）。
      // 'c'全消去が効かない場合の確実な消去用
      int n = bond_remove_by_name_cntr("ThinkBook");
      Serial.printf("ThinkBook bonds removed: %d. Verify with 'l'.\n", n);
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
            Serial.printf("  slot[%u]: requesting (kind=%d)...\n", i, (int)inputs[i].kind);
            if (!requestPairingRaw(inputs[i].conn_handle, inputs[i].kind)) {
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

  // ボタン(D9)：25msデバウンス。短押し(<2s)=デバイス⇔PCモード切替、
  // 長押し(2s)=PCペアリングモード切替（複数bond保持モデルではclearBondsしない）
  {
    static bool btn_last = false, btn_state = false;
    static uint32_t btn_change_at = 0, btn_down_since = 0;
    static bool btn_long_fired = false;
    bool raw = (digitalRead(PIN_BTN) == LOW);
    if (raw != btn_last) { btn_last = raw; btn_change_at = millis(); }
    if (raw != btn_state && (int32_t)(millis() - btn_change_at) >= 25)
    {
      btn_state = raw;
      if (btn_state)
      {
        btn_down_since = millis();
        btn_long_fired = false;
      }
      else if (!btn_long_fired)
      {
        ui_mode ^= 1;
        Serial.printf("UI: mode=%s\n", ui_mode ? "PC" : "DEV");
      }
    }
    if (btn_state && !btn_long_fired && (int32_t)(millis() - btn_down_since) >= 2000)
    {
      btn_long_fired = true;
      Serial.println("BTN long press: PC pairing mode toggle");
      uiSetPcPairing(!ui_pc_pairing);
    }
  }

  // 共有accumulator → PC（single-slot chunk送信）。
  // 送信失敗時は減算せずリトライする（欠落ゼロ）。
  // 間引きなし：pendingがあれば毎loop送出し、notifyキュー満杯時は
  // mouseReport()がfalseを返すので蓄積値は失われず次回に回る
  if (rq_valid && periph_conn_handle != BLE_CONN_HANDLE_INVALID)
  {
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
    static uint32_t prev_loop_count = 0;
    uint32_t lc = loop_count;
    Serial.printf("Stats: POP_rx=%lu MT_rx=%lu KB_rx=%lu KB_cons=%lu enq=%lu dup=%lu TX_OK=%lu FAIL=%lu(m=%lu/k=%lu/c=%lu) PC=%s ADV=%lu HID=%lu loop/s=%lu\n",
                  pop ? pop->rx_count : 0, mt ? mt->rx_count : 0,
                  kb ? kb->rx_count : 0, kb_consumer_rx_count,
                  rq_enqueue_count, tx_dup_suppressed,
                  periph_tx_ok, periph_tx_fail,
                  tx_fail_mouse, tx_fail_kb, tx_fail_consumer,
                  periph_conn_handle != BLE_CONN_HANDLE_INVALID ? "yes" : "no",
                  scan_adv_total, scan_adv_hid, (lc - prev_loop_count) / 5);
    prev_loop_count = lc;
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
