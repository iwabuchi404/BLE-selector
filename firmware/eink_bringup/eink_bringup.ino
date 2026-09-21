/*********************************************************************
 * E-Ink bring-up test: HINK-E0213A04 (IL3895) on SMPL_2021.7.22_V2
 * XIAO nRF52840 --SPI--> P4 header
 *
 * Wiring:
 *   P4 BUSY -> D0   P4 RST -> D1   P4 DC -> D2   P4 CS -> D3
 *   P4 CLK  -> D8 (SCK)   P4 MOSI -> D10   3.3V / GND
 *
 * Serial commands (115200):
 *   w : full white      b : full black      c : checkerboard
 *   u : selector UI mock (full refresh, landscape 250x122)
 *   p : selector UI mock via PARTIAL update (timing measured)
 *   f : solid black/white blocks (contrast check)
 *   t<N> : set partial LUT TP0A = N (e.g. t8). partial modeを自動で入る
 *   n : restore default partial LUT (TP0A=15)
 *   r : re-init (reset + init sequence)
 *
 * LUTは0x32でRAMに書き込むのみ。OTP系(0x30/0x36)は使用しない。
 * 各更新で micros() による所要時間をシリアルに出力する
 *********************************************************************/
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <Fonts/FreeMonoBold9pt7b.h>

#define PIN_EPD_BUSY D0
#define PIN_EPD_RST  D1
#define PIN_EPD_DC   D2
#define PIN_EPD_CS   D3
// SCK=D8, MOSI=D10 はSPIペリフェラル固定ピン

// LUT書込み・partial mode確認のためにprotectedメンバを公開する拡張クラス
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

GxEPD2_BW<GxEPD2_213_Ext, GxEPD2_213::HEIGHT> display(
    GxEPD2_213_Ext(PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY));

// partial LUT (GxEPD2 LUTDefault_part と同構造、TP0A=index16, TP0B=index17)
static uint8_t fast_lut[29] = {
  0x18,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00,
  0x0F, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
static uint8_t cur_tp0a = 15;

static int cursor_pos = 0;

static void report_elapsed(const char* label, uint32_t t0)
{
  Serial.printf("%s: %lu us (%.1f ms)\n", label,
                (unsigned long)(micros() - t0),
                (micros() - t0) / 1000.0f);
}

// 全画面描画ヘルパ（full refresh）
static void fullDraw(void (*draw)(void), const char* label)
{
  uint32_t t0 = micros();
  display.setFullWindow();
  display.firstPage();
  do { draw(); } while (display.nextPage());
  report_elapsed(label, t0);
}

static uint16_t fill_color = GxEPD_WHITE;
static void drawFillCb(void) { display.fillScreen(fill_color); }

static void drawChecker(void)
{
  display.fillScreen(GxEPD_WHITE);
  int bs = 16;
  for (int y = 0; y < display.height(); y += bs)
    for (int x = 0; x < display.width(); x += bs)
      if (((x / bs) + (y / bs)) & 1)
        display.fillRect(x, y, bs, bs, GxEPD_BLACK);
}

static void drawBlocks(void)
{
  // 上半分黒・下半分白：コントラスト・ゴースト確認用
  display.fillScreen(GxEPD_WHITE);
  display.fillRect(0, 0, display.width(), display.height() / 2, GxEPD_BLACK);
}

// セレクターUIモック（横置き 250x122）
static void drawSelectorUI(void)
{
  static const char* items[] = { "DESKTOP", "LAPTOP", "PHONE" };
  display.setRotation(1);
  display.setFont(&FreeMonoBold9pt7b);
  display.setTextColor(GxEPD_BLACK);
  display.fillScreen(GxEPD_WHITE);
  display.setCursor(4, 16);
  display.print("BLE SELECTOR");
  display.drawFastHLine(0, 24, display.width(), GxEPD_BLACK);
  for (int i = 0; i < 3; i++)
  {
    display.setCursor(10, 50 + i * 22);
    display.print(i == cursor_pos ? "> " : "  ");
    display.print(items[i]);
  }
  display.setCursor(4, display.height() - 6);
  display.print("CONNECTED");
}

// 部分更新（カーソル1つ進めてUI描画）
static void partialUpdate(void)
{
  cursor_pos = (cursor_pos + 1) % 3;
  uint32_t t0 = micros();
  display.setPartialWindow(0, 0, display.width(), display.height());
  display.firstPage();
  do { drawSelectorUI(); } while (display.nextPage());
  report_elapsed("partial UI", t0);
  Serial.printf("  (current TP0A=%u)\n", cur_tp0a);
}

static void cmdFull(char what)
{
  switch (what)
  {
    case 'w': fill_color = GxEPD_WHITE; fullDraw(drawFillCb, "white  full"); break;
    case 'b': fill_color = GxEPD_BLACK; fullDraw(drawFillCb, "black  full"); break;
    case 'c': fullDraw(drawChecker, "checker full"); break;
    case 'f': fullDraw(drawBlocks,  "blocks  full"); break;
    case 'u': fullDraw(drawSelectorUI, "UI      full"); break;
  }
}

static void writeLut(uint8_t tp0a)
{
  fast_lut[16] = tp0a;
  cur_tp0a = tp0a;
  // partial modeでなければ先に入る（LUTは_Init_Partで上書きされるため）
  if (!display.epd2.inPartialMode())
  {
    Serial.println("entering partial mode first...");
    partialUpdate();
  }
  display.epd2.writeLut(fast_lut, sizeof(fast_lut));
  Serial.printf("LUT written: TP0A=%u TP0B=1\n", tp0a);
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  Serial.println("=== E-Ink bring-up: HINK-E0213A04 / IL3895 ===");
  Serial.println("commands: w b c u p f t<N> n r");

  display.init(115200);  // GxEPD2診断出力付き（BUSY時間などが出る）
  display.setRotation(1);

  // 初回は必ずfull refresh（OTPの波形で画面を確実に初期化）
  cmdFull('u');
  Serial.println("ready");
}

void loop()
{
  if (Serial.available())
  {
    char c = (char)Serial.read();
    switch (c)
    {
      case 'w': case 'b': case 'c': case 'f': case 'u':
        cmdFull(c);
        break;

      case 'p':
        partialUpdate();
        break;

      case 't':
      {
        int v = Serial.parseInt();
        if (v >= 1 && v <= 60)
        {
          writeLut((uint8_t)v);
          Serial.println("press 'p' to measure with new LUT");
        }
        else
        {
          Serial.println("usage: t<N>  (N = TP0A frames, 1-60. stock=15)");
        }
        break;
      }

      case 'n':
        writeLut(15);
        Serial.println("default LUT restored (TP0A=15)");
        break;

      case 'r':
        Serial.println("re-init...");
        display.init(115200);
        Serial.println("done");
        break;
    }
  }
}
