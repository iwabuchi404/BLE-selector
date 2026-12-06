// 汎用HOGP（HID over GATT）クライアント
//
// 入力スロットごとに独立した非同期GATTステートマシンを持ち、
//   HIDサービス探索 → characteristic列挙 → descriptor(CCCD/ReportRef)探索
//   → Report Reference読出 → Report Map読出・解析 → CCCD有効化 → READY
// の順に進める。機種固有のハンドル決め打ちは持たない。
// 受信した入力レポートはReport Mapに基づいてデコードし、コールバックで通知する。
#pragma once
#include <bluefruit.h>
#include "hid_report.h"

#define HOGP_MAX_LINKS 3

enum HogpState : uint8_t {
  HS_IDLE = 0,
  HS_DISC_SVC,     // HIDサービス(0x1812)探索
  HS_DISC_CHAR,    // characteristic列挙
  HS_DISC_DESC,    // descriptor探索（CCCD / Report Reference）
  HS_READ_REF,     // Report Reference読出
  HS_READ_MAP,     // Report Mapロングリード
  HS_SET_PROTO,    // Boot Protocol切替（Report Mapが使えない機器）
  HS_ENABLE,       // CCCD有効化
  HS_READY,        // 受信可能
  HS_FAILED,
};

// 入力レポート通知（BLEタスクのコンテキストで呼ばれる）
typedef void (*HogpReportCb)(uint8_t slot, const HidDecoded* d);

void        hogpInit(HogpReportCb cb);
bool        hogpStart(uint8_t slot, uint16_t conn_handle);
void        hogpStop(uint8_t slot);
// GATTCイベントを処理。HOGPが管理するリンク宛ならtrue
bool        hogpHandleEvent(ble_evt_t* evt);
// タイムアウト・BUSY再試行（loopから呼ぶ）
void        hogpPoll(void);

HogpState   hogpState(uint8_t slot);
const char* hogpStateName(uint8_t slot);
const char* hogpFailReason(uint8_t slot);
bool        hogpHasMouse(uint8_t slot);
bool        hogpHasKeyboard(uint8_t slot);
bool        hogpHasConsumer(uint8_t slot);
uint32_t    hogpRxCount(uint8_t slot);
