# Phase 0.6: Keyboard Relay PoC

Phase 0.5-D（MT750S Mouse中継）とPhase 1（3入力化）の間に、キーボード単体の中継を通す。

## 目的

Phase 1で複数リンク化する前に、キーボード固有の未知数を潰す。

マウスは接続・Bond・HOGP・Report Protocol・12bit変換まで知見が溜まっている。
キーボードは未検証のため、3入力化してから問題が出ると「複数リンク問題かHID Keyboard問題か」切り分けづらくなる。

## トポロジー

```
Keyboard
   ↓ BLE Central
XIAO nRF52840
   ↓ BLE Peripheral
PC
```

## 確認項目

1. Advertisement検出
2. 接続
3. Pairing / Bond
4. HID discovery
5. Keyboard notification受信
6. Report format確認
7. キー入力decode
8. PCへrelay
9. 再起動後のBond再接続

## 特に確認したい点

### Boot Keyboard vs Report Protocol

- Boot Keyboardなら非常に簡単: `modifier:8bit + reserved:8bit + keycode:6×8bit` = 8byte
- `BLEClientHidAdafruit` でそのまま動く可能性が高い
- 最近のキーボードはReport Protocol + Report ID分割が多い

### Report Map構造

典型例:
```
Report ID 1: Keyboard
Report ID 2: Consumer Control
Report ID 3: System Control
```

NKRO bitmapを使うものもある。

### Modifier

- 独立1byte（標準HID）か
- NKRO bitmapに統合されているか

### 6KRO vs NKRO

- 6KRO: keycode 6byte、同時押し6键まで
- NKRO: bitmap形式、同時押し制限なし

### Consumer Control

- 別Reportになっているか
- Volume Up/Down/Mute、Play/Pause、Fn系メディアキー
- Boot Report + Report Protocolの混在可能性

### CCCD

- 複数あるか（Keyboard Report + Consumer Report等）

### Pairing/Bond特殊挙動

- MT750Sのようなquirkがあるか
- compat_mode_1が必要か

### PC側出力

- `BLEHidAdafruit` のKeyboard Reportで問題なく中継できるか

## Phase 1への進み方

```
Phase 0.5-D: MT750S E2E完了
        ↓
Phase 0.6: Keyboard単体 E2E
        ↓
Phase 1-A: Bluefruit.begin(1, 3) 2Central同時接続
        ↓
Phase 1-B: Mouse + Keyboard同時Relay
        ↓
Phase 1-C: Mouse + Mouse + Keyboard 4リンク完成
        ↓
Phase 1-D: 動的HOGP探索・一般化
```

### 最初の複数入力テストをMouse + Keyboardにする理由

Mouse + Keyboardが同時に動けば以下を一度に確認できる:
- 異なるReport形式
- 異なる通知頻度
- Mouseの連続高頻度入力
- Keyboardの低頻度・状態型入力
- 出力側Mouse/Keyboardの同時利用

その後2台目Mouseを足す方が、問題が出ても原因特定しやすい。

## 実装方針

現在の `mouse_relay_jitter.ino` をベースに、キーボード用のスケッチを作成:

- `BLEClientHidAdafruit` のkeyboard機能を試す（標準HIDなら動くはず）
- raw HVXでReport Mapを取得・解析
- キーボードのReport形式に応じたdecode実装
- `BLEHidAdafruit` の `keyboardReport()` でPCへ中継

### ファイル構成（予定）

- `firmware/keyboard_relay/keyboard_relay.ino` — Phase 0.6本体
- `docs/phase0.6-report.md` — 検証結果記録

## 実装記録（2026-08-30）

### ファイル

| ファイル | 内容 |
|---------|------|
| `firmware/keyboard_relay/keyboard_relay.ino` | 初版（v1）。ビルド済みだがchar discovery未起動等の未実装箇所あり。保持参考用 |
| `firmware/keyboard_relay_v2/keyboard_relay_v2.ino` | **Phase 0.6本体（v2, クリーン再実装）** |

v1の問題点とv2での修正:

| 問題 | v2の対応 |
|------|---------|
| char discovery未起動で `report_chars[]` が空 | `sd_ble_gattc_characteristics_discover` を起動、`BLE_GATTC_EVT_CHAR_DISC_RSP` で 0x2A4D/0x2A4B を収集 |
| `dumpReportMap()` 未実装 | `startReportMapRead()` + chunked read（offset指定の連続 `sd_ble_gattc_read`）で全量取得 → hex dump |
| Report Map解析なし | `parseReportMap()` で short/long item をパースし、Report ID → (Usage Page, Usage) の対応表を構築 |
| Report Reference未使用 | 0x2908 を read して `(Report ID, Report Type)` を取得、各 Report char に紐付け |
| Consumer Control未対応 | HVX を `handle → Report ID → Usage Page` でルーティング、`outputHid.consumerReport(usage)` で中継 |
| CCCD有効化が動かない | char discovery → desc discovery → CCCD read → 0x0000 なら WRITE_REQ → read-back確認、の順序で確実に有効化 |
| MT750S quirk未対応 | fresh pair後、全CCCD=0x0001確認後に自動切断→再接続（`need_reconnect_after_cccd`） |

### ビルド結果

| モード | Flash | RAM | UF2 |
|--------|-------|-----|-----|
| デフォルト（Just Works） | 32,196 bytes (6%) | 5,228 bytes (2%) | `build/keyboard_relay_v2/keyboard_relay_v2.ino.uf2` (264KB) |
| ENABLE_MITM有効 | 32,500 bytes (6%) | 5,228 bytes (2%) | ソースの `#define ENABLE_MITM` を有効化してリビルドで生成 |

### キー入力認証（MITM）への対応

`ENABLE_MITM` コンパイルスイッチで切り替え:

| モード | 認証方式 | IO Capability | 動作 |
|--------|---------|--------------|------|
| デフォルト（OFF） | Just Works | NONE | 入力不要。既存Bondを壊さない |
| ENABLE_MITM（ON） | Passkey Entry / Numeric Comparison | DisplayOnly | Serial に6桁コード表示、ユーザーがキーボードで入力、または自動承認 |

- まずデフォルト（Just Works）で試す
- ペアリングが失敗したら（`AUTH_STATUS` が0x01等）、`#define ENABLE_MITM` を有効化してリビルド
- Numeric Comparisonの自動承認はPoC向け。本番では明示的操作が必要

### Phase 0.5-Dの知見の再利用

以下を `mouse_relay_jitter.ino` から引き継いでいる:

- `BLE_GAP_OPT_COMPAT_MODE_1`（古いBLE Controller互換）
- pair-first順序（connect → requestPairing → security → HOGP setup）
- AUTH_STATUS待ち（fresh pair時はCONN_SEC_UPDATE後すぐではなくAUTH_STATUS成功まで待つ）
- event-pump delay（`sd_app_evt_wait()` ループで100ms、`delay()`はSoftDeviceイベントを止めるためNG）
- MT750S fresh-pair CCCD再接続quirk
- PC再ペアリングはシリアルコマンド `p` で代替（物理ボタン不要）

### テスト手順（ボタンなしで実施可能）

D7物理ボタンは廃止し、シリアルコマンドで代替。はんだ付け不要。

シリアルコマンド:
- `p` + Enter — PC再ペアリングモード（Peripheral bondクリア + 広告再開）
- `c` + Enter — Central（入力）bondクリア（キーボード切り替え時用）
- `s` + Enter — stats即時表示
- `?` + Enter — ヘルプ

1. `build/keyboard_relay_v2/keyboard_relay_v2.ino.uf2` をXIAOへ書き込み（ブートローダモード: リセット2回押し → UF2ドライブへコピー）
2. DTR=ON でシリアルポートを開く: `arduino-cli monitor -p COMxx --config baudrate=115200,dtr=on,rts=on`
3. PCのBluetooth設定から "BLE KB Relay" をペアリング（初回のみ）
4. キーボードをペアリングモードにして電源ON → XIAOが自動スキャン接続
5. キー入力・Volume/Mediaキーを押してログとPC上の入力を確認
6. PC再ペアリングが必要になったらシリアルで `p` を送る

### 確認項目とログの対応

| 確認項目 | ログ出力 |
|---------|---------|
| Boot KeyboardかReport Protocolか | Boot: `KB CB:` / Report: `KB:` |
| Report Map構造 | hex dump + `Parsed N Report ID(s):` |
| Modifierが独立1byteか | `KB: mod=0x..` |
| 6KROかNKROか | HVX `len` と Report Map の Report Count で判別 |
| Consumer Controlが別Reportか | `CONSUMER: usage=0x..` + `Report IDs: ... CONSUMER` |
| CCCDが複数あるか | `Report chars: N discovered` |
| Pairing/Bond特殊挙動 | compat_mode_1, AUTH_STATUS待ち, fresh-pair CCCD再接続quirk 組み込み済み |
| PC側 keyboardReport() で中継可か | `TX_OK` / `TX_FAIL` |
| 再起動後のBond再接続 | 電源OFF→ONで `Secured (existing bond)` → 即HOGP setup |

### 未解決・保留事項（初期計画時点）

- ~~実機テスト未実施~~ → 2026-09-01に実施、PoC成功
- ~~NKRO bitmap形式のキーボードの場合、現在の6KRO前提decodeでは対応不可~~ → NKRO bitmap decode実装済み
- PC側0x13切断ループが発生した場合のみ、D7ボタンはんだ付け または setupへの一時的な `clearBonds()` 挿入が必要
- ~~`docs/phase0.6-report.md` は実機テスト後に作成~~ → 2026-09-01作成済み

## 実装記録（2026-08-31）— GATT discoveryのsupervision timeout問題

### テスト環境

- キーボード: ThinkBook KB Pro（BLE HID、Report Protocol only）
- XIAO nRF52840 Sense + Seeeduino nRF52 1.1.13 + Bluefruit52Lib
- SoftDevice S140 7.3.0
- PC: Windows、BLE KB Relayとして既にペアリング済み（Peripheral側は安定接続）

### 成功している要素

| 要素 | 状態 | 備考 |
|------|------|------|
| Active scanでのキーボード検出 | ✅ | `hid=1 name="ThinkBook KB Pro"` — Scan ResponseにHID UUIDと名前あり |
| Central接続 | ✅ | `EVT: 0x0010` → `Input: Connected` |
| 既存Bondでの暗号化 | ✅ | `CONN_SEC_UPDATE sec_mode=12 enc_size=16` — 再起動後もBond保持 |
| Primary service discovery | ✅ | HID service `uuid=0x1812 range=21-60` |
| Characteristic discovery（一部） | ✅ | 最初のCHAR_DISC_RSPで3個検出、Report char #0 (handle=28) tracked |
| PC Peripheral接続 | ✅ | `interval=12 (15.00ms) RSSI=-44 dBm` 安定 |

### ThinkBook KB ProのGATT構造（判明分）

```
HID Service: handle 21-60
  handle 23: 0x2A4E (HID Information) props=0x06 (READ)
  handle 25: 0x2A4D (Report)          props=0x0E (READ+WRITE)
  handle 28: 0x2A4D (Report)          props=0x1A (READ+NOTIFY) — Report char #0
  handle 32: 0x2A4D (Report)          props=0x1A (READ+NOTIFY) — Report char #1
  handle 36: 0x2A4D (Report)          props=0x1A (READ+NOTIFY) — Report char #2
  handle 40: 0x2A4D (Report)          props=0x1A (READ+NOTIFY) — Report char #3
  handle 44: 0x2A4D (Report)          props=0x0E (READ+WRITE)
  handle 47: 0x2A4D (Report)          props=0x1A (READ+NOTIFY) — Report char #4
  handle 51: 0x2A4B (Report Map)      props=0x02 (READ)
```

- Report char（NOTIFY可能）は5個（handle 28, 32, 36, 40, 47）
- Report Mapはhandle 51
- Boot Keyboard serviceは存在しない（Report Protocol only）

### 問題: GATT discovery中のsupervision timeout（reason=0x08）

キーボードへのCentral接続後、GATT discoveryの途中で `reason=0x08`（supervision timeout）で切断される。

### 試行履歴

| # | アプローチ | 結果 | 原因分析 |
|---|-----------|------|---------|
| 1 | `inputHid.discover()` + raw char discovery (1-0xFFFF) | char discovery 5個検出まで成功、その後descriptor discoveryでBUSY(17) | `inputHid.discover()`の内部GATT手続きとraw `sd_ble_gattc_*`が競合 |
| 2 | raw-only（discover()不使用）、char discovery 1-0xFFFF | supervision timeoutで切断 | 全範囲走査が長すぎる。Generic Access(1-7)から始まりHID到達前にタイムアウト |
| 3 | raw-only、primary service discovery by UUID (0x1812) → char discovery (21-60) | HID service発見成功、char discovery開始直後に切断 | supervision timeoutが短い（キーボード側デフォルト） |
| 4 | 接続直後に `sd_ble_gap_conn_param_update` (timeout=40s) | `err=7` (INVALID_PARAM) | パラメータ制約違反。`max_conn_interval=24`と`timeout=4000`の組み合わせが不正 |
| 5 | 暗号化後に `conn_param_update` (7.5-10ms, timeout=5s) → raw discovery | conn param update成功するがCHAR_DISC_RSPが来る前に切断 | conn param update自体は成功したが、raw discoveryの応答が来る前にタイムアウト |
| 6 | `inputHid.discover()` → その後conn param update → descriptor pipeline | discover()中にCONN_PARAM_UPDATEイベントが割り込み、discover()がfalseを返す | conn param updateがdiscover()の内部イベントループを中断 |
| 7 | `inputHid.discover()` → event pump + delay → conn param update → pipeline | **ビルド済み、未テスト** | conn param updateをdiscover()完了後に移動 |

### 現在のコード（アプローチ #7）

`startHogpSetup()` の流れ:

```
1. inputHid.discover(conn_handle)        — 同期的にchar discovery完了
2. sd_app_evt_wait() × 100               — SoftDeviceイベントをポンプ
3. delay(200)                            — GATT手続きの完了を待つ
4. sd_ble_gap_conn_param_update()        — 接続間隔10ms、timeout=5s
5. delay(100)                            — param updateのsettleを待つ
6. startGattPipeline(conn_handle)        — descriptor/CCCD/Ref の直列化パイプライン
```

GATT pipeline状態機械:

```
GATT_DESC_DISCOVER → GATT_CCCD_READ → GATT_REF_READ → GATT_REPORT_MAP_READ → GATT_DONE
```

各フェーズは1つのGATT手続きのみ発行し、レスポンス受信後に次へ進む。

### 次のテストが必要

アプローチ #7のUF2をビルド済み（`build/keyboard_relay_v2/keyboard_relay_v2.ino.uf2`、267,776 bytes）。
XIAOへ書き込み、ThinkBook KB Proをペアリングモードにしてテスト。

期待される結果:
- `inputHid.discover()` が5個のReport charを全て発見（`report_chars=5`）
- `report_map_handle=51` が設定される
- conn param update成功後、descriptor discoveryが全Report charに対して完了
- CCCD有効化、Report Reference読み取り、Report Map読み取りが完了
- キー入力のHVX通知受信 → PCへリレー

### もし #7 でもタイムアウトする場合の代替案

1. **conn param updateを完全に削除** — キーボードのデフォルト接続間隔のままでdiscover()のみ実行し、descriptor pipelineは行わずにCCCD有効化のみ最小限で実施
2. **descriptor discovery範囲を狭める** — 各Report charのvalue_handle+1〜+3のみ（CCCDは通常+1、Report Referenceは+2）
3. **discover()完了後に即座にCCCD有効化のみ行う** — Report ReferenceやReport Map読み取りをスキップし、最小限の通知開始を目指す
4. **接続間隔を広げる** — キーボードが受け入れる範囲で間隔を広げ（例: 30-45ms）、タイムアウトを延ばす
5. **Bluefruit52LibのBLEClientHidAdafruitをフル活用** — ライブラリのkeyboard機能に任せ、raw GATTを最小化

### PC側Peripheral接続

PC側は安定動作中:
- 接続間隔: 15ms
- RSSI: -33〜-51 dBm
- 0x13（stale bond）問題は解決済み（シリアルコマンド `p` で再ペアリング）
- 0x08はCentral側のみで発生

## GPT分析による方針転換（2026-08-31）

GPT-4に状況を相談した結果、以下の重要な指摘を得た。従来のアプローチから方針を転換する。

### 指摘1: supervision timeoutは「残り時間」の問題ではない

BLE仕様では、有効なData Channel packetを受信するたびにsupervision timerがリセットされる。
したがって「暗号化に3秒かかったから残り3秒」という考え方は誤り。

GATT discovery中に `reason=0x08` になるなら、本質は:
> **その直前から数秒間、キーボードとのLink Layer通信そのものが成立していない**

「discoveryが遅い」のではなく「LL通信が止まっている」のが問題。

### 指摘2: BLEClientHidAdafruitはThinkBookに使えない

Bluefruit52Libの `BLEClientHidAdafruit` は:
- Boot Keyboard characteristic（`_kbd_boot_input`/`_kbd_boot_output`）の存在を前提とする
- Report characteristic（0x2A4D）は `_gpd_report` 1個のみ追跡
- 複数Report char + Report Reference descriptorによるReport ID判定は実装されていない

ThinkBook KB Proは:
- Boot Keyboard serviceなし（Report Protocol only）
- Report char 5個

したがって `inputHid.discover()` はThinkBookに対して成功しない（`Found NONE` となるのは正常）。
**Bluefruit標準のHID clientを拡張するのではなく、独自の小型HOGP Report clientを作るべき。**

### 指摘3: conn param updateは今は止めるべき

conn param updateはLink Layer control procedureを使用し、暗号化やGATT手続きと競合する可能性がある。
PoC段階では接続パラメータを変更せず、キーボードのデフォルト（20ms間隔）のままで進める。

### 指摘4: Dual-role radio schedulingが原因の可能性

XIAOはCentral（キーボード）とPeripheral（PC）を同時に動かしている。
S140ではCentral linkとPeripheral linkのタイミングが衝突する可能性がある。
PC Peripheral側の接続がキーボード側の通信を妨害している可能性を検証する必要がある。

### 指摘5: GATT tableが既知ならdiscoveryを省略できる

ThinkBook KB ProのGATT構造は既に判明している:
- Report char: handle 28, 32, 36, 40, 47
- Report Map: handle 51
- HID Service: handle 21-60

PoCではhandlesをハードコードし、discoveryを省略してCCCD有効化のみ行うことができる。
これによりGATT手続きを最小限に抑え、supervision timeout問題を回避できる。

### 新しいテスト方針

GPTの提案に従い、以下の順序で進める:

1. **接続直後の実際のsupervision timeout値をログ出力**
   - `conn->getSupervisionTimeout()` で実際の値を確認
2. **`sd_ble_gap_conn_param_update()` を全て削除**
3. **PC Peripheral advertisingを完全に停止**（テストA: Central単体動作）
4. **ThinkBookだけ接続**
5. **Security完了**
6. **既知handleで最小限のReport 1個だけCCCD enable**
   - handle 28（最初のNOTIFY Report char）のCCCD（handle 29と推定）に0x0001 write
7. **Notification受信を確認**
8. **成功したらReport Referenceを読み、正しいkeyboard reportを特定**
9. **最後にPC Peripheralを戻してdual-roleテスト**

### テストAの切り分け

| 結果 | 意味 |
|------|------|
| PC Peripheralを止めてもtimeoutする | ThinkBook ↔ XIAO link自体の問題（RF環境、GATT手順、bond） |
| PC Peripheralを止めるとtimeoutしない | Dual-role radio schedulingが原因 |

### 長期的なアーキテクチャ方針

- POP Mouse: `BLEClientHidAdafruit` をそのまま使用（Boot Mouse対応）
- ThinkBook KB Pro等のReport Protocol-only機器: 独自の小型HOGP Report clientを作成
- 二層構成: 機器タイプに応じてclientを使い分け

## 実装記録（2026-09-01）— PoC成功・PCへのリレー確認

### 達成した項目

| 確認項目 | 状態 | 備考 |
|---------|------|------|
| Advertisement検出 | ✅ | Active scanでScan ResponseからHID UUID+名前を取得 |
| 接続 | ✅ | ThinkBook KB Proに接続成功 |
| Pairing / Bond | ✅ | 新規ペアリングでbond作成成功 |
| HID discovery | ✅ | Report Map 179バイト読み取り成功、4 Report ID解析 |
| Keyboard notification受信 | ✅ | 全5 Report charのCCCD有効化、HVX受信成功 |
| Report format確認 | ✅ | Report ID 1=6KRO, 8=NKRO, 16=Consumer, 5=System |
| キー入力decode | ✅ | NKRO bitmap形式を6KRO keycodeに変換成功 |
| PCへrelay | ✅ | **TX_OK=6** — キーボード入力がPCへリレー成功 |
| 再起動後のBond再接続 | ❌ | 既存bondでGATT応答が返ってこない問題あり |

### ThinkBook KB ProのReport Map構造

```
Report ID 1: 6KRO Keyboard (modifier + reserved + 6 keycode = 8 bytes)
Report ID 8: NKRO Keyboard (modifier + bitmap = 20 bytes)
Report ID 16: Consumer Control (16-bit usage = 2 bytes)
Report ID 5: System Control (1 byte)
Report ID 7: Vendor (19 bytes)
```

### Handle → Report ID対応（ハードコード）

| value_handle | cccd_handle | Report ID | 種類 | len |
|--------------|-------------|-----------|------|-----|
| 28 | 29 | 1 | 6KRO Keyboard | 8 |
| 32 | 33 | 16 | Consumer Control | 2 |
| 36 | 37 | 5 | System Control | 1 |
| 40 | 41 | 8 | NKRO Keyboard | 20 |
| 47 | 48 | 7 | Vendor | 19 |

### NKRO bitmap decode

NKRO report（handle=40, len=20）の構造:
- byte 0: modifier（0x01=LCtrl, 0x02=LShift, 0x04=LAlt, 0x08=LGUI, 0x10=RCtrl, 0x20=RShift, 0x40=RAlt, 0x80=RGUI）
- bytes 1-19: keycode bitmap（bit N = keycode N pressed）

decode例:
```
data=00 00 00 00 00 00 00 00 00 00 00 01 00 00 00 00
→ byte 11 bit 0 = keycode 0x50 (Left arrow)
→ keys=50
```

6KRO出力に変換時は最初の6個のkeycodeのみ抽出。

### supervision timeout問題の解決

ThinkBook KB Proのデフォルトsupervision timeout = **2秒**（非常に短い）。
暗号化完了後に `sd_ble_gap_conn_param_update` で10秒に延長することで解決。

```cpp
ble_gap_conn_params_t params = {};
params.min_conn_interval = conn->getConnectionInterval();  // 30ms維持
params.max_conn_interval = conn->getConnectionInterval();
params.slave_latency = conn->getSlaveLatency();
params.conn_sup_timeout = 1000;  // 10秒
sd_ble_gap_conn_param_update(conn_handle, &params);
```

### 既存bondでGATT応答が返ってこない問題

新規ペアリング時はGATT通信が完全に機能するが、既存bondで再接続するとGATT要求の応答が返ってこない。

現象:
- `CONN_SEC_UPDATE sec_mode=12 enc_size=16` で暗号化成功
- `sd_ble_gattc_read` は `err=0` で発行成功
- しかし `READ_RSP` が一切返ってこない
- 10秒後に `reason=0x08` で切断

原因不明。キーボード側のファームウェアバグの可能性。
ワークアラウンド: 起動時にbondをクリアして毎回新規ペアリングする。

### PC側Peripheral接続の不安定性

PCへのリレー中に `Output: PC disconnected, reason=0x08` が発生。
`TX_OK=6` でリレー成功後、`TX_FAIL=26` で失敗（PC切断後）。

Peripheral側は10秒タイムアウトに設定済みだが、PC側のBLEスタックが不安定。
PC再ペアリング（`p` コマンド）で改善する可能性あり。

### PoC動作フロー（成功時）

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

## GPT提案: BLEリンク安定化フェーズ（2026-09-01）

課題1（既存bond GATT無応答）と課題2（PC切断）は別の不具合とは限らない。どちらも「SoftDevice上では接続しているはずなのに、ある時点からLink Layer通信が進まなくなる」という形。まず**どの条件を加えた瞬間に壊れるか**を特定する。

### 共通ログ強化

接続ごとに以下を出力:
```
timestamp
role: Central / Peripheral
bonded / secured
connection interval / slave latency / supervision timeout
PHY / RSSI
```

イベントを時刻付きで記録:
```
CONNECTED / SEC_INFO_REQUEST / CONN_SEC_UPDATE
CONN_PARAM_UPDATE / PHY_UPDATE / DATA_LENGTH_UPDATE
GATTC_READ_RSP / GATTC_WRITE_RSP / GATTC_TIMEOUT
HVN_TX_COMPLETE / DISCONNECTED reason
```

HVXの内容を大量にログする必要はない。イベントの時間関係が重要。

### BANDWIDTH設定

`BANDWIDTH_MAX` は `MTU=247, event_len=100, HVN queue=3`。
HID keyboard reportは数byteなので不要。むしろ短いconnection eventが欲しい。

```cpp
Bluefruit.configPrphBandwidth(BANDWIDTH_NORMAL);
Bluefruit.configCentralBandwidth(BANDWIDTH_NORMAL);
```

### 接続間隔の統一

Multi-roleでは接続間隔に共通因数を持たせるのがNordic推奨。

```
ThinkBook → XIAO   20ms
XIAO → PC          20ms
```

```cpp
Bluefruit.Periph.setConnInterval(16, 16);  // 20ms固定
```

PCが受け入れなければ20-30ms程度。まず安定性を取る。

### Scanner接続後停止

Scanningもradio schedulerに入る。接続後にscanが残るとconnection packetが落ちる可能性。

```
ThinkBook接続 → Scanner STOP
PC接続 → Advertising STOP
2 connectionだけ
```

### 切り分けテスト計画

| Test | Central | PC Peripheral | GATT | 目的 |
|------|---------|---------------|------|------|
| A | 既存Bond | OFF | なし | 再接続自体の安定性 |
| B | 既存Bond | OFF | 1回READ | GATTがトリガーか |
| C | 既存Bond | ON | なし | Dual-roleだけで壊れるか |
| D | 既存Bond | ON | Relay | 完全構成 |

- **Aで切れる**: 既存Bond再接続自体の問題。ThinkBook固有quirkを調査
- **A安定、Bで切れる**: 暗号化idle接続はOK、ATT request開始でlink停止。小さいread（Device Name等）で再確認
- **A/B OK、Cで切れる**: Dual-role schedulingが原因
- **C OK、Dだけ切れる**: notification relay / HVN queue / connection intervalを疑う

### supervision timeoutの扱い

PC接続後に実際のtimeout値を取得:
```cpp
Serial.printf("PC interval=%u timeout=%u\n",
  conn->getConnectionInterval(), conn->getSupervisionTimeout());
```

timeoutを伸ばすのは解決策ではない。4秒Radioが止まる原因を探す。

### TX_FAILは結果

`TX_OK=6 → PC disconnect → TX_FAIL=26` の順序なら、PCリンク死亡が先。TX_FAILは結果。

### 実行順序

1. **Phase 0.6-A: ThinkBook Centralだけで既存Bond再接続を安定させる**
2. **Phase 0.6-B: ThinkBook + PCを接続するが、relayしない状態を30分以上維持**
3. **Phase 0.6-C: PCへダミーHID notificationを継続送信して30分安定**
4. **Phase 0.6-D: 実際のkeyboard relayを30分以上安定**
5. 修飾キー/NKRO correctness
6. Consumer Control
7. 2入力化
8. 3入力化
9. dynamic discovery + handle cache

### HID系課題は後回し

課題3（Consumer Control）、課題4（修飾キー）、課題7（6KRO）はリンク安定化後に対応。
System Controlは標準BLEHidAdafruitのDescriptorにないため、BLEHidGenericを使った独自Composite HIDが必要。Phase 1以降。

### Handleハードコードは維持

dynamic discoveryを入れると「リンク不安定 + GATT discovery + Report Reference解析 + handle管理」が全部混ざる。まずThinkBook一台を完璧に安定させる。その後handle cacheへ。
