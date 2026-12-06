// HID Report Map パーサ＋入力レポートデコーダ（hid_report.h 参照）
#include "hid_report.h"
#include <string.h>

namespace {

// HIDアイテム種別
const uint8_t TYPE_MAIN = 0, TYPE_GLOBAL = 1, TYPE_LOCAL = 2;
// Main tag
const uint8_t MAIN_INPUT = 0x8, MAIN_OUTPUT = 0x9, MAIN_FEATURE = 0xB;
// Input flags
const uint32_t F_CONSTANT = 0x01, F_VARIABLE = 0x02, F_RELATIVE = 0x04;

const uint16_t PAGE_GD = 0x01, PAGE_KB = 0x07, PAGE_BUTTON = 0x09, PAGE_CONSUMER = 0x0C;

struct GlobalState {
  uint16_t usage_page;
  int32_t  logical_min;
  int32_t  logical_max;
  uint32_t report_size;
  uint32_t report_count;
  uint8_t  report_id;
};

#define MAX_LOCAL_USAGES 16
#define MAX_REPORT_IDS   16
#define GLOBAL_STACK     4

struct LocalState {
  uint32_t usages[MAX_LOCAL_USAGES];   // 上位16bit=page（拡張usage時）、0なら現在のusage_page
  uint8_t  n_usages;
  uint32_t usage_min, usage_max;
  bool     has_min, has_max;
};

// Report ID毎の入力bitオフセット
struct OffsetTable {
  uint8_t  id[MAX_REPORT_IDS];
  uint16_t off[MAX_REPORT_IDS];
  uint8_t  n;
};

uint16_t* offsetFor(OffsetTable* t, uint8_t id)
{
  for (uint8_t i = 0; i < t->n; i++)
    if (t->id[i] == id) return &t->off[i];
  if (t->n >= MAX_REPORT_IDS) return nullptr;
  t->id[t->n] = id;
  t->off[t->n] = 0;
  return &t->off[t->n++];
}

// 拡張usage（4バイト）なら上位にpageが入る。そうでなければglobalのpageを補う
void splitUsage(uint32_t u, uint16_t global_page, uint16_t* page, uint16_t* usage)
{
  if (u > 0xFFFF) { *page = (uint16_t)(u >> 16); *usage = (uint16_t)u; }
  else            { *page = global_page;          *usage = (uint16_t)u; }
}

// 連続したbit群として1itemに束ねる役割（ボタン・修飾キー・NKRO bitmap）
bool isRunRole(uint8_t role)
{
  return role == HR_BUTTONS || role == HR_KB_MOD || role == HR_KB_BITMAP;
}

// variable要素の役割。該当しなければ0xFF
uint8_t variableRole(uint16_t page, uint16_t usage, uint32_t size, bool relative)
{
  if (page == PAGE_GD)
  {
    // 絶対座標（タブレット・ゲームパッドのスティック等）はマウスとして扱わない
    if (!relative) return 0xFF;
    if (usage == 0x30) return HR_X;
    if (usage == 0x31) return HR_Y;
    if (usage == 0x38) return HR_WHEEL;
    return 0xFF;
  }
  if (page == PAGE_BUTTON) return (size == 1) ? HR_BUTTONS : 0xFF;
  if (page == PAGE_CONSUMER)
  {
    if (usage == 0x238) return relative ? HR_PAN : 0xFF;
    return (size == 1) ? HR_CONS_BIT : 0xFF;
  }
  if (page == PAGE_KB)
  {
    if (size != 1) return 0xFF;
    return (usage >= 0xE0 && usage <= 0xE7) ? HR_KB_MOD : HR_KB_BITMAP;
  }
  return 0xFF;
}

bool addItem(HidLayout* out, const HidItem& it)
{
  if (out->item_count >= HID_MAX_ITEMS) { out->truncated = true; return false; }
  out->items[out->item_count++] = it;
  if (it.role <= HR_PAN) out->has_mouse = true;
  else if (it.role <= HR_KB_ARRAY) out->has_keyboard = true;
  else out->has_consumer = true;
  return true;
}

void handleInput(HidLayout* out, const GlobalState& g, const LocalState& l,
                 uint32_t flags, uint16_t bit_start)
{
  if (flags & F_CONSTANT) return;   // パディング
  if (g.report_size == 0 || g.report_size > 32 || g.report_count == 0) return;
  bool relative = (flags & F_RELATIVE) != 0;

  if (!(flags & F_VARIABLE))
  {
    // --- array：値がusageを表す（キーボードのキー配列、Consumerのボタン）
    uint32_t base = l.has_min ? l.usage_min : (l.n_usages ? l.usages[0] : 0);
    uint16_t page, usage;
    splitUsage(base, g.usage_page, &page, &usage);
    uint8_t role;
    if (page == PAGE_KB) role = HR_KB_ARRAY;
    else if (page == PAGE_CONSUMER) role = HR_CONS_ARRAY;
    else return;
    HidItem it = {};
    it.report_id = g.report_id;
    it.role = role;
    it.bit_off = bit_start;
    it.bit_size = (uint8_t)g.report_size;
    it.count = g.report_count > 255 ? 255 : (uint8_t)g.report_count;
    it.usage_min = usage;
    it.logical_min = g.logical_min;
    addItem(out, it);
    return;
  }

  // --- variable：要素ごとにusageを割り当て、同じ役割の連続要素は1itemに束ねる
  int16_t last = -1;   // 直前に追加したitemのindex（束ね判定用）
  for (uint32_t i = 0; i < g.report_count; i++)
  {
    uint32_t u;
    if (l.has_min)
    {
      uint32_t max = l.has_max ? l.usage_max : l.usage_min;
      u = l.usage_min + i;
      if (u > max) u = max;
    }
    else if (l.n_usages)
    {
      u = (i < l.n_usages) ? l.usages[i] : l.usages[l.n_usages - 1];
    }
    else
    {
      last = -1;
      continue;   // usage無しの要素は意味が無い
    }
    uint16_t page, usage;
    splitUsage(u, g.usage_page, &page, &usage);
    uint8_t role = variableRole(page, usage, g.report_size, relative);
    if (role == 0xFF) { last = -1; continue; }

    uint16_t off = bit_start + (uint16_t)(i * g.report_size);
    if (last >= 0)
    {
      HidItem* p = &out->items[last];
      if (isRunRole(role) && p->role == role && p->count < 255 &&
          usage == p->usage_min + p->count &&
          off == p->bit_off + p->count * p->bit_size)
      {
        p->count++;
        continue;
      }
    }
    HidItem it = {};
    it.report_id = g.report_id;
    it.role = role;
    it.bit_off = off;
    it.bit_size = (uint8_t)g.report_size;
    it.count = 1;
    it.usage_min = usage;
    it.logical_min = g.logical_min;
    last = addItem(out, it) ? (int16_t)(out->item_count - 1) : -1;
  }
}

// ペイロードからbit列を取り出す（LSB first）
bool extractBits(const uint8_t* data, uint16_t len, uint16_t bit_off, uint8_t size,
                 uint32_t* out)
{
  if (size == 0 || size > 32) return false;
  if ((uint32_t)bit_off + size > (uint32_t)len * 8) return false;
  uint32_t v = 0;
  for (uint8_t b = 0; b < size; b++)
  {
    uint16_t pos = bit_off + b;
    if (data[pos >> 3] & (1u << (pos & 7))) v |= (1u << b);
  }
  *out = v;
  return true;
}

int32_t signExtend(uint32_t v, uint8_t size)
{
  if (size >= 32) return (int32_t)v;
  uint32_t sign = 1u << (size - 1);
  return (int32_t)((v ^ sign) - sign);
}

int16_t clamp16(int32_t v)
{
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t)v;
}

void addKey(HidDecoded* d, uint16_t usage, uint8_t* nkeys)
{
  if (usage >= 0xE0 && usage <= 0xE7) { d->mod |= (uint8_t)(1u << (usage - 0xE0)); return; }
  if (usage < 4 || usage > 0xFF) return;   // 0=なし、1-3=エラー/ロールオーバー
  for (uint8_t k = 0; k < *nkeys; k++) if (d->keys[k] == usage) return;
  if (*nkeys < 6) d->keys[(*nkeys)++] = (uint8_t)usage;
}

}  // namespace

uint8_t hidParseReportMap(const uint8_t* map, uint16_t len, HidLayout* out)
{
  memset(out, 0, sizeof(*out));
  GlobalState g = {};
  GlobalState stack[GLOBAL_STACK];
  uint8_t sp = 0;
  LocalState l = {};
  OffsetTable offs = {};

  uint16_t p = 0;
  while (p < len)
  {
    uint8_t prefix = map[p];
    if (prefix == 0xFE)
    {
      // long item：[0xFE][size][tag][data...]
      if (p + 1 >= len) break;
      p += 3 + map[p + 1];
      continue;
    }
    uint8_t size = prefix & 0x03;
    if (size == 3) size = 4;
    uint8_t type = (prefix >> 2) & 0x03;
    uint8_t tag = (prefix >> 4) & 0x0F;
    if (p + 1 + size > len) break;
    const uint8_t* d = &map[p + 1];
    uint32_t uval = 0;
    for (uint8_t b = 0; b < size; b++) uval |= ((uint32_t)d[b]) << (8 * b);
    int32_t sval = (size == 0) ? 0 : signExtend(uval, size * 8);

    if (type == TYPE_GLOBAL)
    {
      switch (tag)
      {
        case 0x0: g.usage_page = (uint16_t)uval; break;
        case 0x1: g.logical_min = sval; break;
        case 0x2:
          // logical_maxは負数でなければ符号なし解釈（例: 26 FF 00 = 255）
          g.logical_max = (g.logical_min >= 0) ? (int32_t)uval : sval;
          break;
        case 0x7: g.report_size = uval; break;
        case 0x8:
          g.report_id = (uint8_t)uval;
          out->uses_report_id = true;
          break;
        case 0x9: g.report_count = uval; break;
        case 0xA: if (sp < GLOBAL_STACK) stack[sp++] = g; break;   // Push
        case 0xB: if (sp > 0) g = stack[--sp]; break;              // Pop
        default: break;
      }
    }
    else if (type == TYPE_LOCAL)
    {
      // 4バイトusageは拡張usage（page込み）。それ以外はそのまま保持
      switch (tag)
      {
        case 0x0:
          if (l.n_usages < MAX_LOCAL_USAGES) l.usages[l.n_usages++] = uval;
          break;
        case 0x1: l.usage_min = uval; l.has_min = true; break;
        case 0x2: l.usage_max = uval; l.has_max = true; break;
        default: break;
      }
    }
    else if (type == TYPE_MAIN)
    {
      if (tag == MAIN_INPUT)
      {
        uint16_t* off = offsetFor(&offs, g.report_id);
        if (off)
        {
          handleInput(out, g, l, uval, *off);
          *off += (uint16_t)(g.report_size * g.report_count);
        }
      }
      // Input/Output/Feature/Collection/End Collection のいずれでもlocalはリセット
      (void)MAIN_OUTPUT;
      (void)MAIN_FEATURE;
      memset(&l, 0, sizeof(l));
    }
    p += 1 + size;
  }
  return out->item_count;
}

bool hidDecodeReport(const HidLayout* layout, uint8_t report_id,
                     const uint8_t* data, uint16_t len, HidDecoded* out)
{
  memset(out, 0, sizeof(*out));
  // Report Referenceが無くIDが分からない場合、先頭バイトをIDとみなす
  if (layout->uses_report_id && report_id == 0 && len > 0)
  {
    report_id = data[0];
    data++;
    len--;
  }
  bool matched = false;
  uint8_t nkeys = 0;
  for (uint8_t i = 0; i < layout->item_count; i++)
  {
    const HidItem* it = &layout->items[i];
    if (it->report_id != report_id) continue;
    matched = true;
    bool is_signed = it->logical_min < 0;
    for (uint8_t e = 0; e < it->count; e++)
    {
      uint32_t raw;
      if (!extractBits(data, len, it->bit_off + e * it->bit_size, it->bit_size, &raw)) break;
      int32_t v = is_signed ? signExtend(raw, it->bit_size) : (int32_t)raw;
      switch (it->role)
      {
        case HR_BUTTONS:
        {
          out->has_mouse = true;
          uint16_t btn = it->usage_min + e;
          if (raw && btn >= 1 && btn <= 8) out->buttons |= (uint8_t)(1u << (btn - 1));
          break;
        }
        case HR_X:     out->has_mouse = true; out->x = clamp16(v); break;
        case HR_Y:     out->has_mouse = true; out->y = clamp16(v); break;
        case HR_WHEEL: out->has_mouse = true; out->wheel = clamp16(v); break;
        case HR_PAN:   out->has_mouse = true; out->pan = clamp16(v); break;
        case HR_KB_MOD:
        case HR_KB_BITMAP:
          out->has_kb = true;
          if (raw) addKey(out, it->usage_min + e, &nkeys);
          break;
        case HR_KB_ARRAY:
          out->has_kb = true;
          if (v >= it->logical_min)
            addKey(out, (uint16_t)(it->usage_min + (v - it->logical_min)), &nkeys);
          break;
        case HR_CONS_ARRAY:
        {
          out->has_cons = true;
          int32_t u = (int32_t)it->usage_min + (v - it->logical_min);
          if (raw != 0 && u > 0 && out->cons == 0) out->cons = (uint16_t)u;
          break;
        }
        case HR_CONS_BIT:
          out->has_cons = true;
          if (raw && out->cons == 0) out->cons = it->usage_min;
          break;
        default: break;
      }
    }
  }
  return matched;
}
