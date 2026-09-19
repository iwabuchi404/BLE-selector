# Phase 0.6 Report: Keyboard Relay PoC

**日付:** 2026-09-01
**状態:** PoC成功（PCへのリレー確認済み・残課題あり）

## 概要

ThinkBook KB Pro（BLE HIDキーボード）の入力をXIAO nRF52840で受信し、PCへBLE PeripheralとしてリレーするPoCを完了した。

```
ThinkBook KB Pro
    ↓ BLE Central (NKRO bitmap)
XIAO nRF52840 Sense
    ↓ BLE Peripheral (6KRO keyboardReport)
PC (Windows)
```

## 確認結果サマリ

| # | 確認項目 | 状態 | 備考 |
|---|---------|------|------|
| 1 | Advertisement検出 | ✅ | Active scanでScan ResponseからHID UUID+名前取得 |
| 2 | 接続 | ✅ | ThinkBook KB Pro (DA:69:9E:E2:7A:A1) に接続 |
| 3 | Pairing / Bond | ✅ | 新規ペアリングでbond作成、AUTH_STATUS成功 |
| 4 | HID discovery | ✅ | Report Map 179バイト読み取り、4 Report ID解析 |
| 5 | Keyboard notification受信 | ✅ | 全5 Report charのCCCD有効化、HVX受信 |
| 6 | Report format確認 | ✅ | Report ID 1=6KRO, 8=NKRO, 16=Consumer, 5=System |
| 7 | キー入力decode | ✅ | NKRO bitmap → 6KRO keycode変換成功 |
| 8 | PCへrelay | ✅ | TX_OK=6 — キーボード入力がPCへリレー成功 |
| 9 | 再起動後のBond再接続 | ❌ | 既存bondでGATT応答が返ってこない問題 |

## テスト環境

| 項目 | 値 |
|------|-----|
| ボード | Seeed XIAO nRF52840 Sense |
| Arduino CLI | 1.5.2-rc.1 |
| Seeeduino nRF52 core | 1.1.13 |
| SoftDevice | S140 nRF52 7.3.0 |
| ライブラリ | Bluefruit52Lib (bundled) |
| キーボード | ThinkBook KB Pro (DA:69:9E:E2:7A:A1) |
| PC | Windows + Bluetooth |
| ファームウェア | `firmware/keyboard_relay_v2/keyboard_relay_v2.ino` |
| ビルド出力 | `build/keyboard_relay_v2/keyboard_relay_v2.ino.uf2` |

## ThinkBook KB ProのGATT構造

```
HID Service: handle 21-60
  handle 23: 0x2A4E (HID Information)      READ
  handle 25: 0x2A4D (Report)               READ+WRITE
  handle 28: 0x2A4D (Report)               READ+NOTIFY  ← Report ID 1 (6KRO)
  handle 32: 0x2A4D (Report)               READ+NOTIFY  ← Report ID 16 (Consumer)
  handle 36: 0x2A4D (Report)               READ+NOTIFY  ← Report ID 5 (System)
  handle 40: 0x2A4D (Report)               READ+NOTIFY  ← Report ID 8 (NKRO)
  handle 44: 0x2A4D (Report)               READ+WRITE
  handle 47: 0x2A4D (Report)               READ+NOTIFY  ← Report ID 7 (Vendor)
  handle 51: 0x2A4B (Report Map)           READ
```

Boot Keyboard serviceなし（Report Protocol only）。
NOTIFY可能なReport charは5個。

## Report Map解析結果

179バイトのReport Mapを解析し、4つのReport IDを分類:

| Report ID | Usage Page | Usage | 種類 | レポート長 |
|-----------|-----------|-------|------|-----------|
| 1 | 0x01 (Generic Desktop) | 0x06 (Keyboard) | 6KRO Keyboard | 8 bytes |
| 8 | 0x01 (Generic Desktop) | 0x06 (Keyboard) | NKRO Keyboard | 20 bytes |
| 16 | 0x0C (Consumer) | 0x01 (Consumer Control) | Consumer | 2 bytes |
| 5 | 0x01 (Generic Desktop) | 0x80 (System Control) | System | 1 byte |

Report ID 7（Vendor, Usage Page 0xFF02）も存在するが、PoCでは未対応。

### Report Map hex dump

```
0000: 05 01 09 06 A1 01 85 01 05 08 19 01 29 03 15 00
0010: 25 01 75 01 95 03 91 02 95 05 91 01 05 07 19 E0
0020: 29 E7 95 08 81 02 75 08 95 01 81 01 05 07 19 00
0030: 2A FF 00 26 FF 00 95 06 81 00 C0 05 0C 09 01 A1
0040: 01 85 03 15 00 26 80 03 19 00 2A 80 03 75 10 95
0050: 01 81 00 C0 05 01 09 80 A1 01 85 04 19 81 29 83
0060: 25 01 95 03 75 01 81 02 95 01 75 05 81 01 C0 05
0070: 01 09 06 A1 01 85 02 05 07 15 00 25 01 19 E0 29
0080: E7 95 08 75 01 81 02 05 07 15 00 25 01 19 00 29
0090: 97 95 98 75 01 81 02 C0 06 02 FF 09 02 A1 01 85
00A0: 07 15 00 26 FF 00 75 08 95 13 09 02 81 00 09 02
00B0: 91 00 C0
```

## NKRO bitmap decode

ThinkBook KB ProはNKROモードで動作し、handle=40から20バイトのbitmap reportが通知される。

構造:
- byte 0: modifier（0x01=LCtrl, 0x02=LShift, 0x04=LAlt, 0x08=LGUI, 0x10=RCtrl, 0x20=RShift, 0x40=RAlt, 0x80=RGUI）
- bytes 1-19: keycode bitmap（bit N = keycode N pressed）

decode処理:
1. bitmapを走査し、セットされているbitを見つける
2. bit位置からkeycodeを計算: `keycode = (byte_index - 1) * 8 + bit`
3. 最初の6個のkeycodeを6KRO出力形式に変換
4. `outputHid.keyboardReport(modifier, keycodes)` でPCへ送信

実測decode例:
```
data=00 00 00 00 00 00 00 00 00 00 00 01 00 00 00 00
→ byte 11 bit 0 = keycode 0x50 (Left arrow)
→ KB(NKRO): mod=0x00 keys=50

data=00 00 00 00 00 00 00 00 00 00 80 04 00 00 00 00
→ byte 10 bit 7 = keycode 0x4F (Right arrow)
→ byte 11 bit 2 = keycode 0x52 (Down arrow)
→ KB(NKRO): mod=0x00 keys=4F 52

data=00 10 00 00 04 00 00 00 00 00 00 00 00 00 00 00
→ byte 1 bit 4 = keycode 0x04 (a)
→ byte 4 bit 2 = keycode 0x1A (w)
→ KB(NKRO): mod=0x00 keys=04 1A
```

## 解決した技術課題

### 1. supervision timeout = 2秒

ThinkBook KB Proのデフォルトsupervision timeoutは2秒（非常に短い）。GATT手続き中にタイムアウトする。

対策: 暗号化完了後に `sd_ble_gap_conn_param_update` で10秒に延長。

```cpp
ble_gap_conn_params_t params = {};
params.min_conn_interval = conn->getConnectionInterval();  // 30ms維持
params.max_conn_interval = conn->getConnectionInterval();
params.slave_latency = conn->getSlaveLatency();
params.conn_sup_timeout = 1000;  // 10秒 (10ms単位)
sd_ble_gap_conn_param_update(conn_handle, &params);
```

### 2. BLEClientHidAdafruitが使えない

Bluefruit52Libの `BLEClientHidAdafruit` はBoot Keyboard前提で、Report charも1個しか追跡しない。ThinkBook（Report Protocol only, 5 Report char）には使えない。

対策: ライブラリのHID clientを使わず、raw `sd_ble_gattc_*` APIで独自実装。

### 3. GATT discovery省略

GATT tableが既知のため、discoveryを省略してhandleをハードコード。CCCD有効化のみ実行。

```cpp
const uint16_t known_report_handles[] = {28, 32, 36, 40, 47};
// CCCD = value_handle + 1
// Report ID もハードコード
```

### 4. CCCD有効化の直列化

SoftDeviceは同時に1つのGATT client procedureしか実行できない。WRITE_RSP受信後に次のCCCD writeを発行する直列化パイプラインを実装。

### 5. Active scan必須

ThinkBook KB ProはHID UUIDと名前をScan Responseに置いている。Active scanを有効にしないと検出できない。

```cpp
Bluefruit.Scanner.useActiveScan(true);
```

## 残課題

### 1. 既存bondでGATT応答が返ってこない（重要）

新規ペアリング時はGATT通信が完全に機能するが、既存bondで再接続するとGATT要求の応答が一切返ってこない。

現象:
- `CONN_SEC_UPDATE sec_mode=12 enc_size=16` で暗号化成功
- `sd_ble_gattc_read` は `err=0` で発行成功
- しかし `READ_RSP` が一切返ってこない
- 10秒後に `reason=0x08` で切断

原因不明。キーボード側のファームウェアバグの可能性。
ワークアラウンド: 起動時に `c` コマンドでbondクリアして毎回新規ペアリング。

### 2. PC側Peripheral接続の不安定性

リレー中にPCが `reason=0x08` で切断。`TX_OK=6` 成功後、`TX_FAIL=26`。

Peripheral側は10秒タイムアウト設定済み。PC側BLEスタックの不安定性が原因の可能性。
`p` コマンドでPC再ペアリングで改善するか要検証。

### 3. Consumer Control / System Control未対応

Report ID 16 (Consumer) と Report ID 5 (System) は認識できるが、リレー処理が未実装。
`outputHid.consumerReport()` でのリレーが必要。

## PoC動作フロー（成功時）

```
1. 起動（Peripheral広告開始、Centralスキャン開始）
2. ThinkBook KB Pro検出 → 接続
3. 新規ペアリング → AUTH_STATUS成功 → bond作成
4. 暗号化完了 → HOGP setup開始
5. conn param update（timeout=10s）
6. Report Map読み取り（handle=51, 179バイト, 8チャンク）
7. Report Map解析 → 4 Report ID分類
8. CCCD有効化（5個のReport char、直列化WRITE_REQ）
9. notification受信開始
10. NKRO bitmap decode → 6KRO keycode抽出
11. outputHid.keyboardReport() でPCへリレー
12. TX_OK カウントアップ
```

## 実機テストログ（成功時抜粋）

```
ADV DA:69:9E:E2:7A:A1 RSSI=-60 hid=1 name="ThinkBook KB Pro"
-> Connecting to HID device
Input: Connected
  interval=24 (30.00ms) latency=0 timeout=200 (2000ms)
Input: Requesting pairing (pair-first)
EVT: SEC_PARAMS_REQUEST
EVT: CONN_SEC_UPDATE sec_mode=12 enc_size=16
EVT: AUTH_STATUS auth_status=0x00 error_src=0 bonded=1 lesc=0
Pair complete: handle=0 role=2 status=0x00 secured=1 bonded=1
Input: AUTH_STATUS success, bonded. Starting HOGP setup...
Conn param update (timeout=10s, same interval) err=0
GATT test: reading Report Map (handle=51)...
Read Report Map err=0
EVT: CONN_PARAM_UPDATE min=24 max=24 latency=0 timeout=1000
EVT: READ_RSP handle=51 offset=0 len=22 data=05 01 09 06 A1 01 85 01 05 08 19 01 29 03 15 00
... (8 chunks)
  Report Map read complete: 179 bytes
  Parsed 4 Report ID(s):
    ID=1  usage_page=0x01 usage=0x06  KEYBOARD
    ID=8  usage_page=0x01 usage=0x06  KEYBOARD
    ID=16 usage_page=0x0C usage=0x01  CONSUMER
    ID=5  usage_page=0x01 usage=0x80  SYSTEM
Starting CCCD enable pipeline...
CCCD write [0] handle=29 err=0
EVT: WRITE_RSP handle=29 len=0
  CCCD [0] enabled OK (value_h=28)
... (5 CCCDs)
All CCCDs enabled — ready for notifications!
EVT: HVX handle=40 type=1 len=20 data=00 00 00 00 00 00 00 00 00 00 00 01 00 00 00 00
  KB(NKRO): mod=0x00 keys=50 -- -- -- -- --
EVT: HVX handle=40 type=1 len=20 data=00 00 00 00 00 00 00 00 00 00 80 04 00 00 00 00
  KB(NKRO): mod=0x00 keys=4F 52 -- -- -- --
...
  RX=33  KB=33  CONSUMER=0  UNKNOWN=0  TX_OK=6  TX_FAIL=26
```

## Phase 1への引き継ぎ

### 知見

1. **Report Protocol-only機器は独自clientが必要** — Bluefruit52LibのHID clientはBoot Keyboard前提
2. **GATT table既知ならdiscovery省略可能** — handleハードコードでGATT手続きを最小化
3. **supervision timeout要確認** — 接続直後に実際の値をログ出力し、短ければ延長
4. **Active scan必須** — Scan Responseに情報を置く機器がある
5. **NKRO bitmap decode** — Report Map解析でReport IDと形式を判定し、bitmap→6KRO変換
6. **既存bond問題** — 機器によっては既存bondでGATT応答が返ってこない場合がある

### Phase 1に必要な作業

1. `Bluefruit.begin(1, 3)` でCentral 3リンク対応
2. 動的InputDevice管理（キーボード+マウス同時）
3. 機器タイプに応じたclient使い分け（Boot Mouse = ライブラリ, Report Protocol = 独自）
4. GATT handleキャッシュ機能（Flash保存・次回以降のdiscovery省略）
5. Consumer Control / System Control リレー実装
6. 既存bond再接続問題の根本原因調査

### アーキテクチャ方針

```
Input Manager
  ├─ Boot Mouse Client (BLEClientHidAdafruit) — POP Mouse等
  ├─ Report Protocol Client (独自) — ThinkBook KB Pro等
  └─ GATT Handle Cache (Flash) — 既知機器のdiscovery省略
```

---

# Phase 0.6 v3: BLEリンク安定化テスト結果

**日付:** 2026-09-04
**ファームウェア:** `firmware/keyboard_relay_v3/keyboard_relay_v3.ino`
**ビルド出力:** `build/keyboard_relay_v3/keyboard_relay_v3.ino.uf2`

## v3の変更内容

v2をコピーして以下のリンク安定化変更を加えた（v2は保持）。

| 変更 | 内容 |
|------|------|
| Bandwidth | `BANDWIDTH_NORMAL`（Central/Peripheral両方） |
| 接続間隔 | 20-30ms (16-24 units) に統一 |
| Scanner | Central接続後に `Scanner.stop()` |
| Advertising | PC接続後に `Advertising.stop()` |
| ログ | 全イベントに `[t=XXXX]` タイムスタンプ追加 |
| 接続パラメータ | interval/latency/timeout/bonded/secured/PHY/RSSI を一括出力 |
| Test mode | `0`=IDLE / `1`=READ / `2`=FULL（シリアルコマンドで切替） |
| 0x0057 | `BLE_GATTS_EVT_HVN_TX_COMPLETE` 抑制 |
| Scan filter | `ThinkBook` 名前フィルタ追加（他HIDデバイス誤接続防止） |

## テスト計画（Test A/B/C/D）

| Test | Central | PC Peripheral | GATT | 目的 |
|------|---------|---------------|------|------|
| A | 既存bond | OFF | なし | 既存bond再接続自体の安定性 |
| B | 既存bond | OFF | 1回READ | GATT要求がトリガか |
| C | 既存bond | ON | なし | dual-role alone |
| D | 既存bond | ON | FULL | 完全構成 |

## テスト結果

### Test A: 既存bond + TEST_IDLE（GATTなし）→ FAIL

```
t=1111599  Central CONNECTED (bonded=1, timeout=200=2.0s)
t=1111781  CONN_SEC_UPDATE sec_mode=12 enc_size=16 (existing bond)
t=1111781  TEST_IDLE: no GATT, holding link only
t=1113939  Central DISCONNECTED reason=0x08  ← 約2.3秒後
```

**GATTなしでも既存bondは2秒で切断される。**

### Test B: 既存bond + TEST_READ（1回READ）→ FAIL

```
t=15243   Central CONNECTED (bonded=1, timeout=200=2.0s)
t=15544   CONN_SEC_UPDATE (existing bond)
t=15544   TEST_READ: issuing 1 small READ (Device Name)
          (READ_RSP来ない)
t=17552   Central DISCONNECTED reason=0x08  ← 約2.0秒後

(2回目)
t=23277   Central CONNECTED → reason=0x3E で即切断（180ms）

(3回目)
t=23548   Central CONNECTED
t=24030   CONN_SEC_UPDATE (existing bond)
t=24031   TEST_READ: issuing 1 small READ
t=24119   READ_RSP handle=2 offset=0 len=0  ← 応答あり
          (その後切断)
```

**READ_RSPが返る場合と返らない場合がある。いずれにせよ2秒で切断。**

### Test D: 既存bond + TEST_FULL（HOGP full）→ FAIL

```
t=19820   Central CONNECTED (bonded=1, timeout=200=2.0s)
t=20001   CONN_SEC_UPDATE (existing bond, secured=1)
t=20002   TEST_FULL: starting HOGP setup
t=20002   Conn param update要求 (timeout=10s) err=0
t=20002   Read Report Map (handle=51) err=0
t=20209   CONN_PARAM_UPDATE成功 (timeout=1000=10s)
          (READ_RSP来ない)
t=30230   Central DISCONNECTED reason=0x08  ← 約10.2秒後
```

**CONN_PARAM_UPDATEは成功したが、その後Link Layer通信が停止し10秒（更新後のtimeout値）で切断。**

### 対比: 新規ペアリング + TEST_IDLE → SUCCESS

```
t=82977   Central CONNECTED (bonded=0, timeout=200=2.0s)
t=83039   SEC_PARAMS_REQUEST (fresh pairing)
t=83369   CONN_SEC_UPDATE sec_mode=12 enc_size=16
t=83460   AUTH_STATUS auth_status=0x00 bonded=1
t=84182   TEST_IDLE: no GATT, holding link only
t=140000+ まだ接続中（60秒以上安定）
```

**新規ペアリングではGATTなしで60秒以上安定。**

## 分析

### 切断タイミングの比較

| ケース | supervision timeout | 切断までの時間 |
|--------|---------------------|----------------|
| 新規ペアリング + IDLE | 2秒 | 60秒以上（切断せず） |
| 既存bond + IDLE | 2秒 | 約2.3秒 |
| 既存bond + READ | 2秒 | 約2.0秒 |
| 既存bond + FULL | 10秒（更新成功） | 約10.2秒 |

**リンクは正確にsupervision timeoutで死ぬ。** GATTの有無は関係ない。

### 結論

- **既存bond再接続時、ThinkBookはLink Layerパケットの送信を停止する**
- CONN_PARAM_UPDATE要求には応答する（t=20209で成功）が、その後停止
- 新規ペアリング時はこの現象が起きない
- GATT要求の有無（Test A vs B vs D）で切断タイミングは変わらない
- 切断時間はsupervision timeout値に正確に追従する

### 仮説

1. **ThinkBook側ファームウェア問題** — 既存bond再接続後のLink Layer実装に不具合
2. **HOGPサブスクリプション期待** — ThinkBookはCCCD有効化が来ないとLink Layerを止める？（ただしTest DでCCCD有効化前に止まっているので矛盾）
3. **スリープ移行** — 既存bond時のみ早期スリープに入る？（ユーザー指摘）
4. **IRK/bond情報の不一致** — セキュリティ確立後の状態遷移に問題

### ユーザー指摘（未検証）

> 「単に時間でスリープになるだけではないの？」

新規ペアリングは60秒以上保ったのに既存bondは2秒で死ぬため、「時間スリープだけ」では説明できない矛盾がある。ただし、**キー入力ありき**で検証する必要がある。

## 次の検証候補

1. **キー連打中に既存bond再接続** — Link Layer活性化でリンクが保つか
2. **GATT discoveryを実行** — ハードコードではなく再discoveryでThinkBookが応答するか
3. **CONN_SEC_UPDATE後ディレイ延長** — 500ms〜1秒待ってからGATT
4. **slave latency変更** — ThinkBookがスリープ状態に入るのを防ぐ
5. **新規ペアリング直後の再接続** — bond作成直後に切断・再接続すると再現するか

## v3で確認できたこと

- BANDWIDTH_NORMAL + 20-30ms間隔でも既存bond問題は解決しない
- Scanner/Advertising停止でも解決しない
- 既存bond問題はGATTレイヤではなくLink Layerレベルで起きている
- 新規ペアリング時はリンク安定（dual-roleでも問題なし）

---

# Phase 0.6 NCS: 発熱調査とブートローダ制御

**日付:** 2026-09-XX
**ファームウェア:** `firmware/ncs_central_hids_spike/`, `firmware/ncs_idle_test/`
**NCSバージョン:** 3.4.0 / Zephyr 4.4.0

## 概要

NCS 3.4.0でXIAO nRF52840 Sense向けにcentral_hidsサンプルをビルド・実行したところ、異常発熱（0.22A）が発生した。段階的な電力切り分け調査を行い、原因を特定した。また、COM経由でブートローダモードに移行する機能の実装を試みた。

## 発熱調査結果

### 電力測定サマリ

バッテリーなし、USBメーターで5V電流測定。ThinkBookは遠ざけて影響を排除。

| # | 構成 | USB電流 | 発熱 | ログ | 備考 |
|---|------|---------|------|------|------|
| 1 | Bluefruit v2 | 0.03A | 冷 | - | 比較基準 |
| 2 | NCS idle (CDCなし、tickless、overlayなし) | - | 冷 | - | overlay未適用前 |
| 3 | NCS idle (CDCあり、tickless、overlayなし) | - | 熱い | ✅ | CDC有効 |
| 4 | NCS idle (CDCなし、tickless、overlayあり) | 0.22A | 熱い | - | overlay適用、PMなし |
| 5 | NCS idle (CDCなし、tickless、overlayあり、PM_DEVICE+RUNTIME) | 0.00A | 冷 | - | PM有効で冷たい |
| 6 | NCS idle + bt_enable (PM、CDCなし) | 0.00A | 冷 | - | BT初期化のみ |
| 7 | NCS idle + bt_enable + Zephyr Active Scan (PM) | 0.07〜0.2A | - | - | スキャン窓on/offで変動 |
| 8 | central_hids (PM、CDCあり※、overlayあり) | 0.22A | 熱い | ❌ | ※CDCはコメント化したつもりだったが実際は有効 |
| 9 | central_hids (PM、CDCあり※、Privacy無効) | 0.22A | 熱い | - | Privacyは原因ではない |
| 10 | central_hids (PM、CDCなし、overlayあり、低デューティスキャン) | 0.22A⇔0A | 冷 | - | スキャン窓のon/off |
| 11 | idle + CDC + PM + ログ出力なし | 0.22A | 熱い | - | USBD初期化だけで0.22A |
| 12 | idle + CDC + PM_RUNTIME_DEFAULT_ENABLE=n | 0.20A | 熱い | - | わずかに改善 |
| 13 | central_hids (CDCなし、overlayあり、PM) | 0.22A⇔0A | 冷 | - | 真のCDCなし |

### 確定した事実

1. **`CONFIG_PM_DEVICE=y` + `CONFIG_PM_DEVICE_RUNTIME=y` が必須**
   - これがないとNCSはペリフェラルの電源を切らない
   - idle_testで0.00A達成

2. **USB CDC/USBD初期化だけで0.22A消費する**
   - ログ出力の有無は関係ない（USBD初期化自体が原因）
   - `CONFIG_PM_DEVICE_RUNTIME_DEFAULT_ENABLE=n` で0.20Aにわずかに改善
   - NCS 3.4.0のUSBDドライバとXIAOの組み合わせ問題の可能性

3. **Bluetooth初期化自体は問題なし**
   - bt_enableのみ = 0.00A

4. **Active Scanはスキャン窓ON時のみ電力消費**
   - 低デューティスキャン（1.28s間隔、30ms窓）で0.22A⇔0Aの変動
   - 平均では冷たい

5. **0.22AはnRF52840の正常動作では説明できない異常値**
   - nRF52840: 0dBm送信4.8mA、受信4.6mA（Nordic公式仕様）
   - CPU+USB+BLEの通常稼働でも220mAには届かない
   - USBDの異常状態、割り込みループ、電源レール問題の可能性

6. **PM_DEVICE_RUNTIMEとCDC ACMの相性問題**
   - PM_DEVICE_RUNTIME有効時、CDC出力が来なくなる場合がある
   - PM_DEVICE_RUNTIME_DEFAULT_ENABLE=nでもCDC出力が来ない
   - 最終的にPM_DEVICE無効 + CDC有効でCDC出力復活

### GPTレビューの重要な指摘

- `# CONFIG_BOARD_SERIAL_BACKEND_CDC_ACM=y` は無効化ではなくコメント
- 正しく無効化するには `CONFIG_BOARD_SERIAL_BACKEND_CDC_ACM=n` または `# CONFIG_BOARD_SERIAL_BACKEND_CDC_ACM is not set`
- テスト8・9の「CDCなし」は実際にはCDC有効のままだった
- 0.22Aの絶対値は正常動作では説明できない
- BT_SCANライブラリはZephyr標準と同じ `bt_le_scan_start` を呼ぶだけ
- USBD LowPower状態への遷移が正しく起きていない可能性

### 発熱問題の結論

- **発熱のトリガー: USB CDC/USBD初期化が最有力**
- **0.22Aという絶対値の電気的メカニズム: 未解明**
- **候補: USBD異常状態、割り込みループ、電源レール問題**
- **実用的な判断: CDCありで0.22Aを許容してデバッグ優先**

### overlay適用

`firmware/ncs_idle_test/app.overlay` で以下を無効化:
- QSPI NOR Flash（JEDEC id不一致 `[c8 40 15]` expect `[85 60 15]`）
- I2C0/I2C1（IMU bus含む）
- SPI2
- PWM0
- IMU電源レギュレータ（lsm6ds3tr-c-en）
- マイク電源レギュレータ（msm261d3526hicpm-c-en）

overlay適用にはCMakeLists.txtで `set(DTC_OVERLAY_FILE ...)` が必須（`find_package(Zephyr ...)` の前に設定推奨）。

---

## ペアリング問題

### 現象

ThinkBook KB Proとの接続が `reason=0x3e` + `err 9` で失敗する。

### ログ（MITM無効化後）

```
SMP: Pairing Request sent (io=0x01 auth=0x09 key=16)
[00:01:29.734,832] <wrn> bt_conn: conn 0x200021f0 failed to establish. RF noise?
Security failed: C8:9E:7F:24:F4:D7 (random) level 1 err 9
Pairing failed conn: C8:9E:7F:24:F4:D7 (random), reason 9
Disconnected: C8:9E:7F:24:F4:D7 (random), reason 0x3e
```

### 分析（GPTレビューに基づく）

1. **`auth=0x0d` → `auth=0x09`**: MITM無効化（`CONFIG_BT_SMP_ENFORCE_MITM=n`）で反映
   - `0x0d` = Bonding + MITM + SC
   - `0x09` = Bonding + SC（MITMなし）

2. **`reason=0x3e`**: `BT_HCI_ERR_CONN_FAIL_TO_ESTABLISH`（Link Layer側エラー）
   - SMPペアリング拒否ではなく、接続確立失敗
   - WinOffset=0非互換の可能性

3. **`err 9`**: `BT_SECURITY_ERR_UNSPECIFIED`
   - AUTH_REQUIREMENT(=4)ではない（以前の誤解を訂正）

4. **ThinkBookは2つのアドレスでアドバタイズ**
   - `C8:9E:7F:24:F4:D7` (random)
   - `F2:D1:DD:61:F7:A9` (random)

### 未解決

- クリーンなFresh Pairテスト未実施
- WinOffset互換性設定のテスト未実施
- nRF Snifferでのキャプチャ未実施

---

## ブートローダ制御（COM経由）

### 目的

USBケーブル1本でファームウェア書き込みを完結させるため、COMから `b` コマンドでブートローダモードに移行する機能。

### 実装内容

Adafruit nRF52 Bootloaderは `NRF_POWER->GPREGRET` にmagic valueを書いてresetするとブートローダモードに入る仕組み:

```c
#define DFU_MAGIC_UF2_RESET 0x57

static void enter_bootloader(void)
{
    NRF_POWER->GPREGRET = DFU_MAGIC_UF2_RESET;
    NVIC_SystemReset();
}
```

COMコマンド:
- `b`: ブートローダモードへ移行
- `s`: スキャン停止
- `r`: スキャン再開
- `i`: 情報表示
- `h`: ヘルプ

CDCコマンド入力には `CONFIG_CONSOLE_SUBSYS=y` + `CONFIG_CONSOLE_GETCHAR=y` + `CONFIG_UART_INTERRUPT_DRIVEN=y` が必要。

### 問題: GPREGRETループ

`enter_bootloader()` でGPREGRETに0x57を書いてreset後、ブートローダ→アプリ起動→GPREGRETクリア→...となるはずが、**ブートローダとアプリが1秒ごとに切り替わる無限ループ**が発生。

試した対策:
1. `nrf_power_gpregret_set(NRF_POWER, 0, 0)` でクリア → 効果なし
2. `NRF_POWER->GPREGRET = 0` で直接クリア → 効果なし
3. Bluefruit書き込みでGPREGRETクリア → ループ停止

### 仮説

- SoftDevice Controller有効時、GPREGRETへの直接アクセスが無視される可能性
- `sd_power_gpregret_set` を使う必要がある可能性
- Zephyrの `retained_mem` ドライバを使うのが正しい方法の可能性
- ブートローダ側でGPREGRETをクリアしていない可能性

### 現状

- COM経由ブートローダ移行は未完成
- ダブルリセット（500ms以内に2回reset）でブートローダに入る運用に戻す必要あり
- Bluefruit書き込みでGPREGRETをクリアできる

### 次の候補

1. `sd_power_gpregret_set` / `sd_power_gpregret_clr` 使用
2. Zephyr `retained_mem` ドライバ使用
3. GPREGRETを使わずダブルリセット運用に戻す

---

## COMログ取得環境

### PowerShell SerialPortクラスの問題

PowerShellの `System.IO.Ports.SerialPort` クラスはDTR/RTSハンドシェイクに問題があり、CDC出力を正しく読み取れない。

### 解決策: pyserial

Python + pyserialでCOMログを自律的に読み取り可能:

```python
import serial, time
s = serial.Serial('COM17', 115200, timeout=0.5)
s.dtr = True
s.rts = True
start = time.time()
while time.time() - start < 30:
    d = s.read(4096)
    if d: print(d.decode('utf-8', errors='replace'), end='', flush=True)
s.close()
```

スクリプト: `tools/read_com.py`

Tera Termでも正常に読み取り可能。

---

## 現在のcentral_hids構成

### prj.conf主要設定

```text
CONFIG_BT_SMP_SC_PAIR_ONLY=n
CONFIG_BT_SMP_ENFORCE_MITM=n
CONFIG_TICKLESS_KERNEL=y
# CONFIG_PM_DEVICE=y (CDCと干渉するため無効化)
# CONFIG_PM_DEVICE_RUNTIME=y (同上)
CONFIG_NCS_SAMPLES_DEFAULTS=y
CONFIG_BT=y
CONFIG_BT_CENTRAL=y
CONFIG_BT_SMP=y
CONFIG_BT_GATT_CLIENT=y
CONFIG_BT_GATT_DM=y
CONFIG_BT_HOGP=y
CONFIG_BT_SCAN=y
CONFIG_BT_SCAN_FILTER_ENABLE=y
CONFIG_BT_SCAN_UUID_CNT=1
CONFIG_BT_PRIVACY=y
CONFIG_BT_SETTINGS=y
CONFIG_DK_LIBRARY=n
CONFIG_BOARD_SERIAL_BACKEND_CDC_ACM=y
CONFIG_CONSOLE=y
CONFIG_CONSOLE_SUBSYS=y
CONFIG_CONSOLE_GETCHAR=y
CONFIG_UART_INTERRUPT_DRIVEN=y
```

### ソース変更

- `connected()` のerr経路に5秒backoff追加
- `disconnected()` の5秒backoffは既存
- CDCコマンドスレッド追加（b/s/r/i/h）
- GPREGRETクリア処理追加（機能せず）

### overlay

`firmware/ncs_central_hids_spike/app.overlay` でQSPI/I2C/SPI/PWM/IMU電源/マイク電源を無効化。CMakeLists.txtで `DTC_OVERLAY_FILE` 設定。

---

## 次の作業

1. ブートローダループ問題の解決（sd_power_gpregret_set または retained_mem）
2. ThinkBookとのクリーンFresh Pairテスト
3. WinOffset互換性設定のテスト
4. Logi POP MouseでのFresh Pair + Bond Reconnectテスト
5. NCS GO/NO-GO判定
