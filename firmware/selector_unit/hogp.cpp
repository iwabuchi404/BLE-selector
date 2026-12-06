// 汎用HOGPクライアント（hogp.h 参照）
#include "hogp.h"

namespace {

#define MAX_SVCS      2     // 1リンクあたりのHIDサービス数
#define MAX_CHARS     16    // 対象characteristic（Report / Boot入力）
#define MAX_DECLS     64    // descriptor範囲の境界計算用（全char宣言）
#define MAP_BUF       512
#define STEP_TIMEOUT  5000  // 1手続きの応答待ち上限(ms)
#define BUSY_RETRY_MS 30

const uint16_t UUID_HID_SVC      = 0x1812;
const uint16_t UUID_REPORT       = 0x2A4D;
const uint16_t UUID_REPORT_MAP   = 0x2A4B;
const uint16_t UUID_PROTO_MODE   = 0x2A4E;
const uint16_t UUID_BOOT_KB_IN   = 0x2A22;
const uint16_t UUID_BOOT_MS_IN   = 0x2A33;
const uint16_t UUID_CCCD         = 0x2902;
const uint16_t UUID_REPORT_REF   = 0x2908;

enum CharKind : uint8_t { CK_REPORT = 0, CK_BOOT_KB, CK_BOOT_MS };

struct Chr {
  uint16_t value;
  uint16_t cccd;
  uint16_t ref;
  uint8_t  svc;
  uint8_t  kind;          // CharKind
  uint8_t  report_id;
  uint8_t  report_type;   // 1=Input 2=Output 3=Feature 0=不明
  bool     notify;        // notify/indicate可能
  bool     enable;        // CCCD有効化対象
};

struct Svc {
  uint16_t  start, end;
  uint16_t  map_handle;
  uint16_t  proto_handle;
  uint8_t   map[MAP_BUF];
  uint16_t  map_len;
  bool      boot_mode;    // Report Mapが使えずBoot Protocolで動かす
  HidLayout layout;
};

// memsetで初期化するためデフォルト初期化子は持たない（resetLink参照）
struct Link {
  uint16_t  conn;
  HogpState state;
  const char* fail;
  uint8_t   svc_n;
  Svc       svc[MAX_SVCS];
  uint16_t  svc_search_from;
  uint8_t   cur;          // 処理中のsvc/char index
  uint16_t  char_from;    // char列挙の再開位置
  Chr       chr[MAX_CHARS];
  uint8_t   chr_n;
  uint16_t  decl[MAX_DECLS];
  uint8_t   decl_n;
  uint16_t  desc_from;    // descriptor探索の再開位置
  uint32_t  deadline;     // 応答待ちタイムアウト
  uint32_t  retry_at;     // BUSY再試行時刻（0=なし）
  uint32_t  rx;
};

Link links[HOGP_MAX_LINKS];
HogpReportCb report_cb = nullptr;

const char* const STATE_NAMES[] = {
  "idle", "svc", "char", "desc", "ref", "map", "proto", "enable", "ready", "failed"
};

Link* linkByConn(uint16_t conn)
{
  if (conn == BLE_CONN_HANDLE_INVALID) return nullptr;
  for (uint8_t i = 0; i < HOGP_MAX_LINKS; i++)
    if (links[i].conn == conn && links[i].state != HS_IDLE) return &links[i];
  return nullptr;
}

uint8_t slotOf(Link* L) { return (uint8_t)(L - links); }

// Linkは約2KBあるので一時オブジェクトを作らずその場で初期化する
void resetLink(Link* L)
{
  memset(L, 0, sizeof(*L));
  L->conn = BLE_CONN_HANDLE_INVALID;
  L->state = HS_IDLE;
  L->fail = "";
}

void fail(Link* L, const char* why)
{
  L->state = HS_FAILED;
  L->fail = why;
  L->retry_at = 0;
  Serial.printf("HOGP[%u]: FAILED (%s)\n", slotOf(L), why);
}

void touch(Link* L) { L->deadline = millis() + STEP_TIMEOUT; }

// SoftDevice呼出結果の共通処理。BUSYは少し待って同じ手続きを再発行する
bool checkErr(Link* L, uint32_t err, const char* what)
{
  if (err == NRF_SUCCESS) { touch(L); return true; }
  if (err == NRF_ERROR_BUSY || err == NRF_ERROR_RESOURCES)
  {
    L->retry_at = millis() + BUSY_RETRY_MS;
    return false;
  }
  Serial.printf("HOGP[%u]: %s err=0x%lX\n", slotOf(L), what, (unsigned long)err);
  fail(L, what);
  return false;
}

uint16_t mtuOf(Link* L)
{
  BLEConnection* c = Bluefruit.Connection(L->conn);
  uint16_t m = c ? c->getMtu() : 23;
  return m < 23 ? 23 : m;
}

Chr* chrByValue(Link* L, uint16_t h)
{
  for (uint8_t i = 0; i < L->chr_n; i++)
    if (L->chr[i].value == h) return &L->chr[i];
  return nullptr;
}

void issue(Link* L);

// Report Map解析とCCCD有効化対象の決定
void buildEnableList(Link* L)
{
  for (uint8_t s = 0; s < L->svc_n; s++)
  {
    Svc* S = &L->svc[s];
    uint8_t n = 0;
    if (S->map_len) n = hidParseReportMap(S->map, S->map_len, &S->layout);
    else memset(&S->layout, 0, sizeof(S->layout));
    // Report Mapで中継要素が取れなければBoot Protocolを試す
    bool has_boot = false;
    for (uint8_t i = 0; i < L->chr_n; i++)
      if (L->chr[i].svc == s && L->chr[i].kind != CK_REPORT) has_boot = true;
    S->boot_mode = (n == 0 && has_boot);
    Serial.printf("HOGP[%u]: svc%u map=%uB items=%u%s%s%s%s%s\n", slotOf(L), s,
                  S->map_len, n,
                  S->layout.has_mouse ? " MOUSE" : "",
                  S->layout.has_keyboard ? " KB" : "",
                  S->layout.has_consumer ? " CONS" : "",
                  S->layout.truncated ? " (truncated)" : "",
                  S->boot_mode ? " -> BOOT mode" : "");
  }
  for (uint8_t i = 0; i < L->chr_n; i++)
  {
    Chr* C = &L->chr[i];
    Svc* S = &L->svc[C->svc];
    if (!C->cccd || !C->notify) { C->enable = false; continue; }
    if (S->boot_mode)
      C->enable = (C->kind != CK_REPORT);
    else
      // Report Referenceが無い（type不明）notify可能Reportも入力とみなす
      C->enable = (C->kind == CK_REPORT) && (C->report_type == 1 || C->report_type == 0);
  }
}

void enterReady(Link* L)
{
  L->state = HS_READY;
  L->retry_at = 0;
  uint8_t en = 0;
  for (uint8_t i = 0; i < L->chr_n; i++) if (L->chr[i].enable) en++;
  Serial.printf("HOGP[%u]: READY (%u input chars)\n", slotOf(L), en);
}

// 現在の状態・indexに応じた手続きを発行する（応答待ちになったらreturn）
void issue(Link* L)
{
  L->retry_at = 0;
  for (;;)
  {
    switch (L->state)
    {
      case HS_DISC_SVC:
      {
        ble_uuid_t u = { UUID_HID_SVC, BLE_UUID_TYPE_BLE };
        checkErr(L, sd_ble_gattc_primary_services_discover(L->conn, L->svc_search_from, &u),
                 "svc discover");
        return;
      }

      case HS_DISC_CHAR:
      {
        if (L->cur >= L->svc_n)
        {
          Serial.printf("HOGP[%u]: %u chars of interest\n", slotOf(L), L->chr_n);
          if (L->chr_n == 0) { fail(L, "no HID chars"); return; }
          L->state = HS_DISC_DESC;
          L->cur = 0;
          L->desc_from = 0;
          continue;
        }
        Svc* S = &L->svc[L->cur];
        if (L->char_from == 0) L->char_from = S->start;
        if (L->char_from > S->end) { L->cur++; L->char_from = 0; continue; }
        ble_gattc_handle_range_t r = { L->char_from, S->end };
        checkErr(L, sd_ble_gattc_characteristics_discover(L->conn, &r), "char discover");
        return;
      }

      case HS_DISC_DESC:
      {
        if (L->cur >= L->chr_n)
        {
          L->state = HS_READ_REF;
          L->cur = 0;
          continue;
        }
        Chr* C = &L->chr[L->cur];
        // 範囲：value+1 〜 次のchar宣言の直前（サービス終端まで）
        uint16_t to = L->svc[C->svc].end;
        for (uint8_t k = 0; k < L->decl_n; k++)
          if (L->decl[k] > C->value && (uint16_t)(L->decl[k] - 1) < to) to = L->decl[k] - 1;
        uint16_t from = L->desc_from ? L->desc_from : (uint16_t)(C->value + 1);
        if (from > to || C->value == 0xFFFF) { L->cur++; L->desc_from = 0; continue; }
        ble_gattc_handle_range_t r = { from, to };
        checkErr(L, sd_ble_gattc_descriptors_discover(L->conn, &r), "desc discover");
        return;
      }

      case HS_READ_REF:
      {
        while (L->cur < L->chr_n && !L->chr[L->cur].ref) L->cur++;
        if (L->cur >= L->chr_n)
        {
          L->state = HS_READ_MAP;
          L->cur = 0;
          continue;
        }
        checkErr(L, sd_ble_gattc_read(L->conn, L->chr[L->cur].ref, 0), "ref read");
        return;
      }

      case HS_READ_MAP:
      {
        while (L->cur < L->svc_n && !L->svc[L->cur].map_handle) L->cur++;
        if (L->cur >= L->svc_n)
        {
          buildEnableList(L);
          L->state = HS_SET_PROTO;
          L->cur = 0;
          continue;
        }
        Svc* S = &L->svc[L->cur];
        checkErr(L, sd_ble_gattc_read(L->conn, S->map_handle, S->map_len), "map read");
        return;
      }

      case HS_SET_PROTO:
      {
        // Boot modeのサービスはProtocol Mode=0(Boot)へ（Write Without Response）
        while (L->cur < L->svc_n &&
               !(L->svc[L->cur].boot_mode && L->svc[L->cur].proto_handle)) L->cur++;
        if (L->cur >= L->svc_n)
        {
          L->state = HS_ENABLE;
          L->cur = 0;
          continue;
        }
        static uint8_t boot = 0;
        ble_gattc_write_params_t wp = {};
        wp.write_op = BLE_GATT_OP_WRITE_CMD;
        wp.handle = L->svc[L->cur].proto_handle;
        wp.len = 1;
        wp.p_value = &boot;
        uint32_t err = sd_ble_gattc_write(L->conn, &wp);
        if (err == NRF_ERROR_BUSY || err == NRF_ERROR_RESOURCES)
        {
          L->retry_at = millis() + BUSY_RETRY_MS;
          return;
        }
        Serial.printf("HOGP[%u]: svc%u protocol mode -> BOOT err=0x%lX\n",
                      slotOf(L), L->cur, (unsigned long)err);
        L->cur++;   // 応答の無い書込みなので結果に関わらず次へ
        continue;
      }

      case HS_ENABLE:
      {
        while (L->cur < L->chr_n && !L->chr[L->cur].enable) L->cur++;
        if (L->cur >= L->chr_n) { enterReady(L); return; }
        static uint8_t on[2] = { 0x01, 0x00 };
        ble_gattc_write_params_t wp = {};
        wp.write_op = BLE_GATT_OP_WRITE_REQ;
        wp.handle = L->chr[L->cur].cccd;
        wp.len = 2;
        wp.p_value = on;
        checkErr(L, sd_ble_gattc_write(L->conn, &wp), "cccd write");
        return;
      }

      default:
        return;
    }
  }
}

// ATTのエラーが暗号化不足か（未暗号化リンクで手続きした場合）
bool isAuthError(uint16_t gs)
{
  return gs == BLE_GATT_STATUS_ATTERR_INSUF_AUTHENTICATION ||
         gs == BLE_GATT_STATUS_ATTERR_INSUF_ENCRYPTION ||
         gs == BLE_GATT_STATUS_ATTERR_INSUF_AUTHORIZATION;
}

void onSvcRsp(Link* L, uint16_t gs, const ble_gattc_evt_prim_srvc_disc_rsp_t* r)
{
  uint16_t last_end = 0;
  if (gs == BLE_GATT_STATUS_SUCCESS)
  {
    for (uint16_t i = 0; i < r->count; i++)
    {
      last_end = r->services[i].handle_range.end_handle;
      if (r->services[i].uuid.type != BLE_UUID_TYPE_BLE ||
          r->services[i].uuid.uuid != UUID_HID_SVC) continue;
      if (L->svc_n < MAX_SVCS)
      {
        Svc* S = &L->svc[L->svc_n++];
        S->start = r->services[i].handle_range.start_handle;
        S->end = r->services[i].handle_range.end_handle;
        Serial.printf("HOGP[%u]: HID svc %u-%u\n", slotOf(L), S->start, S->end);
      }
    }
  }
  // 2つ目以降のHIDサービスを探す
  if (gs == BLE_GATT_STATUS_SUCCESS && r->count > 0 && last_end < 0xFFFF && L->svc_n < MAX_SVCS)
  {
    L->svc_search_from = last_end + 1;
    issue(L);
    return;
  }
  if (isAuthError(gs)) { fail(L, "auth required"); return; }
  if (L->svc_n == 0)
  {
    // プライマリに無い（Xbox系はセカンダリで公開）→ 全範囲を列挙する
    Serial.printf("HOGP[%u]: no primary HID svc, scanning all handles\n", slotOf(L));
    L->svc_n = 1;
    L->svc[0].start = 1;
    L->svc[0].end = 0xFFFF;
  }
  L->state = HS_DISC_CHAR;
  L->cur = 0;
  L->char_from = 0;
  issue(L);
}

void onCharRsp(Link* L, uint16_t gs, const ble_gattc_evt_char_disc_rsp_t* r)
{
  uint16_t last_decl = 0;
  if (gs == BLE_GATT_STATUS_SUCCESS)
  {
    for (uint16_t i = 0; i < r->count; i++)
    {
      const ble_gattc_char_t* c = &r->chars[i];
      last_decl = c->handle_decl;
      if (L->decl_n < MAX_DECLS) L->decl[L->decl_n++] = c->handle_decl;
      if (c->uuid.type != BLE_UUID_TYPE_BLE) continue;
      uint16_t u = c->uuid.uuid;
      Svc* S = &L->svc[L->cur];
      if (u == UUID_REPORT_MAP) { if (!S->map_handle) S->map_handle = c->handle_value; continue; }
      if (u == UUID_PROTO_MODE) { S->proto_handle = c->handle_value; continue; }
      uint8_t kind;
      if (u == UUID_REPORT) kind = CK_REPORT;
      else if (u == UUID_BOOT_KB_IN) kind = CK_BOOT_KB;
      else if (u == UUID_BOOT_MS_IN) kind = CK_BOOT_MS;
      else continue;
      if (L->chr_n >= MAX_CHARS) continue;
      Chr* C = &L->chr[L->chr_n++];
      memset(C, 0, sizeof(*C));
      C->value = c->handle_value;
      C->svc = L->cur;
      C->kind = kind;
      C->notify = c->char_props.notify || c->char_props.indicate;
    }
  }
  if (gs == BLE_GATT_STATUS_SUCCESS && r->count > 0)
  {
    L->char_from = last_decl + 1;
  }
  else
  {
    if (isAuthError(gs)) { fail(L, "auth required"); return; }
    L->cur++;   // このサービスは列挙完了
    L->char_from = 0;
  }
  issue(L);
}

void onDescRsp(Link* L, uint16_t gs, const ble_gattc_evt_desc_disc_rsp_t* r)
{
  Chr* C = &L->chr[L->cur];
  uint16_t last = 0;
  if (gs == BLE_GATT_STATUS_SUCCESS)
  {
    for (uint16_t i = 0; i < r->count; i++)
    {
      last = r->descs[i].handle;
      if (r->descs[i].uuid.type != BLE_UUID_TYPE_BLE) continue;
      if (r->descs[i].uuid.uuid == UUID_CCCD) C->cccd = r->descs[i].handle;
      else if (r->descs[i].uuid.uuid == UUID_REPORT_REF) C->ref = r->descs[i].handle;
    }
  }
  if (gs == BLE_GATT_STATUS_SUCCESS && r->count > 0 && last != 0xFFFF)
  {
    L->desc_from = last + 1;   // 範囲の残りを続けて探索（issue側で終端判定）
  }
  else
  {
    L->cur++;
    L->desc_from = 0;
  }
  issue(L);
}

void onReadRsp(Link* L, uint16_t gs, const ble_gattc_evt_read_rsp_t* r)
{
  if (L->state == HS_READ_REF)
  {
    Chr* C = &L->chr[L->cur];
    if (gs == BLE_GATT_STATUS_SUCCESS && r->handle != C->ref) return;   // 別手続きの応答
    if (gs == BLE_GATT_STATUS_SUCCESS && r->len >= 2)
    {
      C->report_id = r->data[0];
      C->report_type = r->data[1];
    }
    else if (isAuthError(gs))
    {
      fail(L, "auth required");
      return;
    }
    L->cur++;
    issue(L);
    return;
  }
  if (L->state == HS_READ_MAP)
  {
    Svc* S = &L->svc[L->cur];
    if (gs == BLE_GATT_STATUS_SUCCESS && r->handle != S->map_handle) return;
    bool done = true;
    if (gs == BLE_GATT_STATUS_SUCCESS)
    {
      uint16_t room = MAP_BUF - S->map_len;
      uint16_t n = r->len < room ? r->len : room;
      memcpy(S->map + S->map_len, r->data, n);
      S->map_len += n;
      // 応答が満杯（MTU-1）なら続きがある
      done = (r->len < mtuOf(L) - 1) || r->len == 0 || S->map_len >= MAP_BUF;
    }
    else if (isAuthError(gs) && S->map_len == 0)
    {
      fail(L, "auth required");
      return;
    }
    // offset>0での INVALID_OFFSET 等は「末尾まで読めた」とみなす
    if (done) L->cur++;
    issue(L);
  }
}

void onWriteRsp(Link* L, uint16_t gs, const ble_gattc_evt_write_rsp_t* r)
{
  if (L->state != HS_ENABLE) return;
  Chr* C = &L->chr[L->cur];
  if (r->handle != C->cccd) return;
  if (isAuthError(gs)) { fail(L, "auth required"); return; }
  if (gs != BLE_GATT_STATUS_SUCCESS)
    Serial.printf("HOGP[%u]: cccd h=%u status=0x%04X\n", slotOf(L), C->cccd, gs);
  L->cur++;
  issue(L);
}

void onHvx(Link* L, const ble_gattc_evt_hvx_t* h)
{
  if (h->type == BLE_GATT_HVX_INDICATION) sd_ble_gattc_hv_confirm(L->conn, h->handle);
  Chr* C = chrByValue(L, h->handle);
  if (!C || L->state < HS_ENABLE || L->state == HS_FAILED) return;
  L->rx++;
  HidDecoded d;
  memset(&d, 0, sizeof(d));
  if (C->kind == CK_BOOT_MS)
  {
    // Boot Mouse: [buttons][x][y]([wheel])
    if (h->len < 3) return;
    d.has_mouse = true;
    d.buttons = h->data[0];
    d.x = (int8_t)h->data[1];
    d.y = (int8_t)h->data[2];
    if (h->len >= 4) d.wheel = (int8_t)h->data[3];
  }
  else if (C->kind == CK_BOOT_KB)
  {
    // Boot Keyboard: [mod][reserved][k1..k6]
    if (h->len < 3) return;
    d.has_kb = true;
    d.mod = h->data[0];
    uint8_t n = 0;
    for (uint16_t i = 2; i < h->len && i < 8; i++)
      if (h->data[i] >= 4) d.keys[n++] = h->data[i];
  }
  else
  {
    if (!hidDecodeReport(&L->svc[C->svc].layout, C->report_id, h->data, h->len, &d)) return;
  }
  if (report_cb) report_cb(slotOf(L), &d);
}

}  // namespace

void hogpInit(HogpReportCb cb)
{
  report_cb = cb;
  for (uint8_t i = 0; i < HOGP_MAX_LINKS; i++) resetLink(&links[i]);
}

bool hogpStart(uint8_t slot, uint16_t conn_handle)
{
  if (slot >= HOGP_MAX_LINKS) return false;
  Link* L = &links[slot];
  resetLink(L);
  L->conn = conn_handle;
  L->state = HS_DISC_SVC;
  L->svc_search_from = 1;
  Serial.printf("HOGP[%u]: start conn=%u mtu=%u\n", slot, conn_handle, mtuOf(L));
  issue(L);
  return L->state != HS_FAILED;
}

void hogpStop(uint8_t slot)
{
  if (slot >= HOGP_MAX_LINKS) return;
  links[slot].state = HS_IDLE;
  links[slot].conn = BLE_CONN_HANDLE_INVALID;
}

bool hogpHandleEvent(ble_evt_t* evt)
{
  uint16_t id = evt->header.evt_id;
  if (id < BLE_GATTC_EVT_BASE || id > BLE_GATTC_EVT_LAST) return false;
  Link* L = linkByConn(evt->evt.gattc_evt.conn_handle);
  if (!L) return false;
  uint16_t gs = evt->evt.gattc_evt.gatt_status;
  switch (id)
  {
    case BLE_GATTC_EVT_PRIM_SRVC_DISC_RSP:
      if (L->state == HS_DISC_SVC) onSvcRsp(L, gs, &evt->evt.gattc_evt.params.prim_srvc_disc_rsp);
      return true;
    case BLE_GATTC_EVT_CHAR_DISC_RSP:
      if (L->state == HS_DISC_CHAR) onCharRsp(L, gs, &evt->evt.gattc_evt.params.char_disc_rsp);
      return true;
    case BLE_GATTC_EVT_DESC_DISC_RSP:
      if (L->state == HS_DISC_DESC) onDescRsp(L, gs, &evt->evt.gattc_evt.params.desc_disc_rsp);
      return true;
    case BLE_GATTC_EVT_READ_RSP:
      onReadRsp(L, gs, &evt->evt.gattc_evt.params.read_rsp);
      return true;
    case BLE_GATTC_EVT_WRITE_RSP:
      onWriteRsp(L, gs, &evt->evt.gattc_evt.params.write_rsp);
      return true;
    case BLE_GATTC_EVT_HVX:
      onHvx(L, &evt->evt.gattc_evt.params.hvx);
      return true;
    case BLE_GATTC_EVT_TIMEOUT:
      if (L->state != HS_READY) fail(L, "gatt timeout");
      return true;
    default:
      return false;   // MTU交換等はライブラリに任せる
  }
}

void hogpPoll(void)
{
  uint32_t now = millis();
  for (uint8_t i = 0; i < HOGP_MAX_LINKS; i++)
  {
    Link* L = &links[i];
    if (L->state == HS_IDLE || L->state == HS_READY || L->state == HS_FAILED) continue;
    if (L->retry_at && (int32_t)(now - L->retry_at) >= 0) { issue(L); continue; }
    if (!L->retry_at && (int32_t)(now - L->deadline) >= 0) fail(L, "step timeout");
  }
}

HogpState hogpState(uint8_t slot)
{
  return slot < HOGP_MAX_LINKS ? links[slot].state : HS_IDLE;
}

const char* hogpStateName(uint8_t slot)
{
  return STATE_NAMES[hogpState(slot)];
}

const char* hogpFailReason(uint8_t slot)
{
  return slot < HOGP_MAX_LINKS ? links[slot].fail : "";
}

static bool anySvc(uint8_t slot, bool HidLayout::*flag, uint8_t boot_kind)
{
  if (slot >= HOGP_MAX_LINKS) return false;
  Link* L = &links[slot];
  for (uint8_t s = 0; s < L->svc_n; s++)
  {
    if (L->svc[s].layout.*flag) return true;
    if (L->svc[s].boot_mode)
      for (uint8_t c = 0; c < L->chr_n; c++)
        if (L->chr[c].svc == s && L->chr[c].kind == boot_kind) return true;
  }
  return false;
}

bool hogpHasMouse(uint8_t slot)    { return anySvc(slot, &HidLayout::has_mouse, CK_BOOT_MS); }
bool hogpHasKeyboard(uint8_t slot) { return anySvc(slot, &HidLayout::has_keyboard, CK_BOOT_KB); }
bool hogpHasConsumer(uint8_t slot) { return anySvc(slot, &HidLayout::has_consumer, 0xFF); }

uint32_t hogpRxCount(uint8_t slot)
{
  return slot < HOGP_MAX_LINKS ? links[slot].rx : 0;
}
