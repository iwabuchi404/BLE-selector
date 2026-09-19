# Phase 1 設計検討

Phase 0.5-Dの知見を元に、3入力 + 1出力のPhase 1アーキテクチャを設計する。

## Phase 0.5-Dで確定した知見

### MT750S互換性要件
- `BLE_GAP_OPT_COMPAT_MODE_1` 必須（WinOffset=0で0x3E切断）
- 新規ペアリング後のCCCD activation quirk: CCCD=0x0001設定後も同一session内でHVX来ない → 再接続が必要
- Report Protocol通知: handle 29, 6byte, 12bit packed X/Y
- CCCD: handle 30, UUID 0x2902

### Bluefruit52Lib制約
- `BLEClientHidAdafruit` は1インスタンス = 1接続のみ
- `inputHid.begin()` で1つのCentral接続を管理
- 複数入力には複数インスタンスまたは動的接続管理が必要
- `Bluefruit.begin(periph_count, central_count)` で接続数を指定

### SoftDevice制約
- S140 7.3.0 の最大同時接続数は20（実質的にはスケジューリング制約）
- 4 links (3入力 + 1出力) は仕様上可能
- Connection Intervalの合計がスケジューリング余裕を圧迫

## Phase 1 アーキテクチャ案

### 案A: BLEClientHidAdafruit複数インスタンス

```cpp
BLEClientHidAdafruit inputHid[3];  // keyboard, mouseA, mouseB
BLEHidAdafruit outputHid;
```

```cpp
Bluefruit.begin(1, 3);  // 1 Peripheral, 3 Central
```

**利点:**
- Bluefruit52Libの既存APIをそのまま利用可能
- 各デバイスのHID Report解析をライブラリに任せる
- コード量が少ない

**問題点:**
- `BLEClientHidAdafruit` が複数接続を想定して設計されているか未確認
- グローバル状態（report callback等）がインスタンス間で競合する可能性
- MT750Sのraw HVX処理はライブラリ外で行う必要がある

### 案B: 動的接続管理（現在の方式を拡張）

```cpp
struct InputDevice {
  uint16_t conn_handle;
  char name[32];
  uint8_t addr[6];
  bool connected;
  bool secured;
  // device-specific state
  uint16_t report_handle;
  uint16_t cccd_handle;
  // accumulator
  int32_t pending_x, pending_y;
  int32_t pending_wheel, pending_pan;
  uint8_t current_buttons;
};

InputDevice inputs[3];
```

```cpp
Bluefruit.begin(1, 3);  // 1 Peripheral, 3 Central
```

**利点:**
- MT750S quirk対応を各デバイス個別に実装可能
- raw HVX処理で12bit→8bit変換を制御可能
- デバイス固有要件（compat_mode等）を吸収しやすい

**問題点:**
- Bluefruit52LibのHID解析機能を使えない（自前実装）
- Report Map解析、descriptor discoveryを各デバイスで実装
- コード量が多い

### 案C: ハイブリッド（推奨）

- 標準HIDデバイス（Logitech POP等）: `BLEClientHidAdafruit` 使用
- MT750S等quirkありデバイス: raw HVX + 自前解析

```cpp
BLEClientHidAdafruit inputHidStd[2];  // standard devices
// MT750S is handled via raw GATT events
```

**問題:** 混在時のスケジューリングが複雑

## 推奨方向: 案B（動的接続管理）

理由:
1. Phase 0.5-Dでraw HVX処理が確立済み
2. MT750S quirk（compat_mode_1, CCCD再接続）を組み込みやすい
3. 異なるReport Map形式を統一的に扱える
4. Phase 2以降のHost切替・Profile管理と統合しやすい

## Phase 1 実装ステップ

### Step 1: 接続管理構造体化
- `InputDevice` 構造体定義
- 接続状態、bond状態、HOGP状態を管理
- スキャン→接続→ペアリング→HOGP setupの状態機械

### Step 2: 複数Central接続
- `Bluefruit.begin(1, 3)` で3 Central接続を許可
- scan_callbackで既知デバイスを識別
- デバイスごとのconn_handle管理

### Step 3: デバイス固有処理の分離
- MT750S: compat_mode_1, raw HVX, 12bit decode, CCCD再接続workaround
- 標準HID: `BLEClientHidAdafruit` またはraw HVX
- デバイス識別→対応ハンドラ選択

### Step 4: 入力統合
- 複数マウスの移動を合成（単純加算 or 優先制御）
- キーボード入力の統合
- 出力キューへの統合投入

### Step 5: 動的HOGP探索
- 固定handle 29/30を廃止
- Report Map解析→Report characteristic発見→CCCD発見
- デバイスごとのhandle map構築

## 未解決事項

### 複数マウスの移動合成
- 単純加算: 両方動かすと2倍速になる
- 優先制御: 最後に動かした方を優先
- 重み付け: デバイスごとの感度調整
- → Phase 1では単純加算で開始、実使用で調整

### キーボード入力
- Phase 0.5-DはMouseのみ検証
- KeyboardのReport Map解析、修飾キー処理が必要
- 複数キーボードの同時押しの扱い（design.md 8.2で後回し指定）

### Connection Parameter調整
- 4 links時のスケジューリング検証
- 各リンクのinterval最適化
- MT750Sはinterval=7 (8.75ms)を要求するが他デバイスは？

### RAM使用量
- 現状: 17,640 bytes / 237,568 bytes (7%)
- InputDevice×3 + Report Map buffer×3 でどれくらい増えるか
- 予想: +3-5KB程度、十分余裕あり

## Phase 1とPhase 0.5-Dの違い

| 項目 | Phase 0.5-D | Phase 1 |
|------|-------------|---------|
| 入力数 | 1 (MT750S) | 3 (KB1+Mouse2) |
| 出力数 | 1 (PC) | 1 (PC) |
| 総リンク数 | 2 | 4 |
| HOGP探索 | 固定handle | 動的探索 |
| デバイス識別 | RAPOO名前判定 | Bond DB + 名前/UUID |
| 入力統合 | 単一 | 複数合成 |
| PC接続 | 自動広告 | D7ボタン制御 |

## 次のアクション

1. Phase 0.5-D完了確認（E2Eテスト = はんだ後）
2. `InputDevice` 構造体設計
3. 複数Central接続のPoC
4. 2台目マウス（M720 Triathlon）のHID解析
5. キーボードのHID解析
