/*********************************************************************
 * E-ink 配線導通テスト (selector_unit 基板用 bring-up)
 *
 * ボタン操作だけで E-ink 信号線を1本ずつトグルし、
 * マルチメータでパネル側端子の電圧を確認するためのファーム。
 * BLE/E-inkドライバは一切不使用。
 *
 * 操作:
 *   左ボタン(D0)  : 対象ピンを順送り D3→D4→D6→D7→D8→D3...
 *                  選択中のピンは 500ms 間隔で連続トグル
 *   右ボタン(D1)  : トグル停止（全出力Low）
 *   エンコーダSW(D2): 5本すべて同時トグル ON/OFF
 *
 * シリアル(115200): 状態と BUSY(D5) のレベルを常時出力
 *********************************************************************/
#include <Adafruit_TinyUSB.h>

#define PIN_BTN_L    D0
#define PIN_BTN_R    D1
#define PIN_ENC_SW   D2
#define PIN_EPD_BUSY D5   // パネル駆動（入力として監視のみ）

// トグル対象（E-ink 出力線のみ。BUSY=D5は除外）
static const uint8_t tog_pins[] = { D3, D4, D6, D7, D8 };
#define N_TOG 5

static int     sel = 0;            // 現在選択中のピン index
static bool    cycling = false;    // 連続トグル中か
static bool    all_tog = false;    // 全ピン同時トグル中か
static bool    level = false;
static uint32_t last_flip = 0;

void setup()
{
  Serial.begin(115200);
  pinMode(PIN_BTN_L, INPUT_PULLUP);
  pinMode(PIN_BTN_R, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_EPD_BUSY, INPUT_PULLUP);
  for (int i = 0; i < N_TOG; i++)
  {
    pinMode(tog_pins[i], OUTPUT);
    digitalWrite(tog_pins[i], LOW);
  }
  Serial.println("=== EPD pin test ===");
  Serial.println("L btn: next pin  R btn: stop  EncSW: all-toggle");
  Serial.printf("BUSY(D5)=%d\n", digitalRead(PIN_EPD_BUSY));
}

// 25msデバウンス付き短押し検出（押下→離上で発火）
static bool pressed(uint8_t pin, bool &last, bool &state, uint32_t &chg)
{
  bool raw = (digitalRead(pin) == LOW);
  if (raw != last) { last = raw; chg = millis(); }
  if (raw != state && (int32_t)(millis() - chg) >= 25)
  {
    state = raw;
    if (!state) return true;   // 離上時
  }
  return false;
}

void loop()
{
  static bool l_last=false, l_state=false; static uint32_t l_chg=0;
  static bool r_last=false, r_state=false; static uint32_t r_chg=0;
  static bool s_last=false, s_state=false; static uint32_t s_chg=0;

  if (pressed(PIN_BTN_L, l_last, l_state, l_chg))
  {
    sel = (sel + 1) % N_TOG;
    cycling = true;
    all_tog = false;
    level = false;
    for (int i = 0; i < N_TOG; i++) digitalWrite(tog_pins[i], LOW);
    Serial.printf(">>> toggling D%u (busy=%d)\n", tog_pins[sel],
                  digitalRead(PIN_EPD_BUSY));
  }
  if (pressed(PIN_BTN_R, r_last, r_state, r_chg))
  {
    cycling = false;
    all_tog = false;
    for (int i = 0; i < N_TOG; i++) digitalWrite(tog_pins[i], LOW);
    Serial.println(">>> stopped");
  }
  if (pressed(PIN_ENC_SW, s_last, s_state, s_chg))
  {
    all_tog = !all_tog;
    cycling = false;
    if (!all_tog)
      for (int i = 0; i < N_TOG; i++) digitalWrite(tog_pins[i], LOW);
    Serial.printf(">>> all-toggle %s\n", all_tog ? "ON" : "OFF");
  }

  // 500ms トグル駆動
  if (millis() - last_flip >= 500)
  {
    last_flip = millis();
    level = !level;
    if (cycling)      digitalWrite(tog_pins[sel], level ? HIGH : LOW);
    else if (all_tog) for (int i = 0; i < N_TOG; i++) digitalWrite(tog_pins[i], level ? HIGH : LOW);
  }

  // 1秒ごとにBUSY(D5)レベル報告（パネルが生きていれば変化が見える）
  static uint32_t last_report = 0;
  static uint8_t  prev_busy = 0xFF;
  if (millis() - last_report >= 1000)
  {
    last_report = millis();
    uint8_t b = digitalRead(PIN_EPD_BUSY);
    if (b != prev_busy)
    {
      prev_busy = b;
      Serial.printf("BUSY(D5) changed -> %d\n", b);
    }
  }
}
