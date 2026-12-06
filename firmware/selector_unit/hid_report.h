// HID Report Map パーサ＋入力レポートデコーダ（BLE非依存・ホストでテスト可能）
//
// Report Map（HID Report Descriptor）を解析し、入力レポート中の
// マウス／キーボード／Consumer に関係するフィールドの位置を抽出する。
// 受信したレポートはその情報で汎用的にデコードする。
#pragma once
#include <stdint.h>

// フィールドの役割
enum HidRole : uint8_t {
  HR_BUTTONS = 0,   // Button page。usage_min=最初のボタン番号、count個の1bit
  HR_X,             // GD X（相対）
  HR_Y,             // GD Y（相対）
  HR_WHEEL,         // GD Wheel（相対）
  HR_PAN,           // Consumer AC Pan（相対）
  HR_KB_MOD,        // Keyboard 0xE0-0xE7 variable bit群（usage_min起点）
  HR_KB_BITMAP,     // Keyboard variable bit群（NKRO bitmap。usage_min起点）
  HR_KB_ARRAY,      // Keyboard array（count個のキーコード）
  HR_CONS_ARRAY,    // Consumer array（count個のusage）
  HR_CONS_BIT,      // Consumer variable 1要素（usage_minが具体usage）
};

struct HidItem {
  uint8_t  report_id;   // 0=Report ID未使用
  uint8_t  role;        // HidRole
  uint16_t bit_off;     // Report IDバイトを除いたペイロード内のbit位置
  uint8_t  bit_size;    // 1要素のbit数
  uint8_t  count;       // 要素数
  uint16_t usage_min;   // 役割ごとの基準usage
  int32_t  logical_min; // array: 値→usage変換、variable: 符号判定に使用
};

#define HID_MAX_ITEMS 40

struct HidLayout {
  HidItem  items[HID_MAX_ITEMS];
  uint8_t  item_count;
  bool     uses_report_id;   // Report Mapで1つ以上のReport IDが宣言された
  bool     has_mouse;        // X/Y/ボタンのいずれかがある
  bool     has_keyboard;
  bool     has_consumer;
  bool     truncated;        // items上限で一部を捨てた
};

// デコード結果（1レポート分。含まれない要素は has_* が false）
struct HidDecoded {
  bool     has_mouse;
  uint8_t  buttons;          // bit0=ボタン1 ... bit7=ボタン8
  int16_t  x, y;
  int16_t  wheel, pan;
  bool     has_kb;
  uint8_t  mod;
  uint8_t  keys[6];
  bool     has_cons;
  uint16_t cons;             // 押下中のconsumer usage（0=解放）
};

// Report Mapを解析。戻り値：抽出したitem数（0=中継できる要素なし）
uint8_t hidParseReportMap(const uint8_t* map, uint16_t len, HidLayout* out);

// 1レポートをデコード。report_id は Report Reference から得たID（不明なら0）。
// data/len はnotificationのペイロード（通常Report IDを含まない）。
// 戻り値：該当Report IDのitemが1つ以上あればtrue
bool hidDecodeReport(const HidLayout* layout, uint8_t report_id,
                     const uint8_t* data, uint16_t len, HidDecoded* out);
