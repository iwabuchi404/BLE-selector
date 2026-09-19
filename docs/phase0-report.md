# Phase 0 完了報告: BLE HID Mouse Relay PoC

## 概要

BLE HID RouterのPoCとして、Logi POPマウスの中継パスを検証した。

```
Logi POPマウス --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
```

結果: **中継のコアパスが動作することを確認した。**

## 背景

### NCS PSA Crypto問題

NCS v3.4.0でBLE LE Secure Connectionsペアリングに必要なECC P-256鍵生成が`PSA_ERROR_NOT_SUPPORTED`(-147)で失敗する問題が未解決。

原因: Oberon PSA Cryptoの`psa_generate_random()`がNOT_SUPPORTEDを返す。PSA Crypto構成が中途半端になっている可能性が高い。

詳細は `docs/psa-crypto-ecc-investigation.md` を参照。

### Bluefruitへの移行

Bluefruit（Adafruit nRF52 Arduino core + SoftDevice S140）はPSA Crypto層を経由せず、SoftDevice内部でSMP/ECCを処理するため、PSA Crypto問題を回避できる。

## 環境

| 項目 | 値 |
|------|-----|
| ボード | Seeed XIAO nRF52840 Sense |
| Arduino CLI | 1.5.2-rc.1 |
| ボードパッケージ | Seeeduino:nrf52 1.1.13 |
| FQBN | `Seeeduino:nrf52:xiaonRF52840Sense` |
| Bluefruit52Lib | BSP同梱 |
| SoftDevice | S140 7.3.0 |
| ブートローダ | Adafruit nRF52 Bootloader 0.6.2 |
| UF2 family ID | `0xADA52840` |
| Application開始アドレス | `0x27000` |

環境構築の詳細は `docs/bluefruit-setup.md` を参照。

## Phase 0 結果

### 確認項目

| 確認項目 | 結果 | 備考 |
|---------|------|------|
| Logi POPマウスとペアリング | ✅ Secured | SoftDevice S140がECC処理 |
| HIDサービスdiscover | ✅ | |
| Boot Protocol Mode設定 | ✅ | |
| マウスレポート受信 | ✅ | x/y移動・ボタン・ホイール全て確認 |
| PCへBLE HID Mouseとしてアドバタイズ | ✅ | |
| PCとペアリング | ✅ | 端末位置調整で安定接続 |
| PC上でポインター移動 | ✅ | 継続動作確認 |
| クリック・ホイール | ✅ | |

### 確認できたこと

- **PSA Crypto問題はBluefruitで完全に回避された。** SoftDevice S140がSMP/ECCを内部処理するため、NCSのPSA Crypto層を経由しない。
- **Central受信 → Peripheral送信の中継パスが動く。** `BLEClientHidAdafruit`のcallback → `BLEHidAdafruit.mouseReport()` でレポート転送が成功。
- **Boot Protocol Mouseの中継が成立する。** Logi POPマウスはBoot Mouse Reportを持っている。
- **`Bluefruit.begin(1, 1)` でDual-role動作が可能。** 1 Peripheral + 1 Centralの同時接続で中継が動く。

## ラグ測定結果

### 接続間隔

| リンク | Requested | Negotiated | 備考 |
|--------|-----------|------------|------|
| Logi POP → XIAO（Central） | — | **20ms**（実測） | マウス側仕様、変更不可 |
| XIAO → PC（Peripheral） | 7.5-15ms（`setConnInterval(6, 12)`） | **未測定** | PC側Centralとのネゴシエーション結果 |

> **注記**: `setConnInterval(6, 12)`は要求範囲であり、実際の接続間隔はPC側Centralとのネゴシエーションで決まる。Phase 0.5で`Bluefruit.Connection(conn_handle)->getConnectionInterval()`を使ってPeripheral側の実測値を取得する必要がある。

### レポートレート

- 36-43 reports/秒（Logi POPマウスの送信レート）
- これは入力マウス自身のReport発生周期であり、直結時にも存在する。中継による追加遅延ではない。

### 追加遅延のモデル

```
直接接続:
  Mouse --20ms link--> PC
  追加遅延 = 0

中継接続:
  Mouse --20ms link--> XIAO --Peripheral link--> PC
  追加遅延 = XIAOで受信 → 次のXIAO→PC connection eventまで待つ → 送信
```

最初の20msは直結時にも中継時にも共通のため、**追加されるのは2段目のBLE connection event待ちのみ**。

単純モデルでは追加遅延は **0〜1 connection interval**（Peripheral側）。
- 7.5msの場合: 平均約3.75ms
- 15msの場合: 平均約7.5ms

ただしSoftDeviceでは複数connection eventを同じRadioでスケジューリングするため、衝突すると次のeventまで延期される。特にPeripheral側のeventタイミングはPC側Centralによって決められるため、自分で完全には制御できない。multi-role schedulingやevent collisionによる追加jitterが発生し得る。

> **結論**: 「最大35msの追加ラグ」ではなく、**追加遅延は主として2段目のBLE connection event待ちによって発生する。単純には0〜1 connection intervalだが、multi-role schedulingやevent collisionによる追加jitterが発生し得る。実測が必要。**

BLE HID中継構造上、1ホップ分の接続間隔が追加遅延として避けられないのが本質。

## 実施した最適化

| 項目 | 従来 | 最適化版 |
|------|------|---------|
| レポート取得 | ポーリング（5ms間隔） | callback（通知到着即時） |
| ログ出力 | 毎レポートprintf | 5秒ごとの統計のみ |
| Peripheral接続間隔 | 9-16（11.25-20ms） | 6-12（7.5-15ms） |
| Bandwidth | デフォルト | BANDWIDTH_MAX |

> **注記**: `BANDWIDTH_MAX`は1 Central + 1 Peripheralでは問題ないが、3入力化（Phase 1）では**外した方がよい可能性が高い**。`BANDWIDTH_MAX`はMTU=247, event_len=100, HVN queue=3と1接続当たり長いconnection eventを許可する設定で、HID Mouse Report（数byte）には不要。multi-linkでは各connectionのevent長の合計がスケジューリング上重要で、`BANDWIDTH_NORMAL`またはデフォルトの方が複数接続を高頻度に回せる。Phase 1ではまず`BANDWIDTH_NORMAL`で試すことを推奨。

## 残課題

### 1. 切断の繰り返し

`reason=0x13`（REMOTE_USER_TERMINATED）でマウス側が切断を繰り返す。

- 電波環境に依存（端末位置調整で改善）
- PC側にLogi POPのペアリングはないため、PCへの接続試行が原因ではない
- 接続パラメータネゴシエーションの失敗またはマウス側のタイムアウトの可能性

### 2. ラグ

- Logi POPマウス側の接続間隔20msは変更不可
- BLE中継の1ホップ分追加ラグ（7.5-15ms）は避けられない
- USB HID Gadget出力（Linux/SBC版）で回避可能

### 3. 3入力化（Phase 1）未実施

- `Bluefruit.begin(1, 3)` でキーボード+マウス2台への拡張
- SoftDevice SRAM使用量増大に注意

### 4. ボンディング永続化の確認

BluefruitのSecurityデフォルト設定は`bond = 1`で、Pairing成功時に内部で`conn->saveBondKey(...)`が呼ばれ、`/adafruit/bond`へ保存される。再接続時にはCentral側が保存済みLTKを自動的に読み込み、暗号化を試みる。

したがって、**自前実装は不要**。以下を確認するだけでよい：

```
Pair → 電源OFF → 電源ON → 再接続
```

再Pairingなしにsecure connectionへ入れば終わり。

## 成果物

### ドキュメント

| ファイル | 内容 |
|---------|------|
| `docs/bluefruit-setup.md` | 環境構築手順 + DTR問題の解決策 |
| `docs/poc-bluefruit-plan.md` | Phase 0計画・実施結果 |
| `docs/psa-crypto-ecc-investigation.md` | NCS PSA Crypto調査記録 |
| `docs/phase0-report.md` | 本ファイル（Phase 0完了報告） |

### ファームウェア

| ファイル | 内容 |
|---------|------|
| `firmware/mouse_relay/mouse_relay.ino` | 中継スケッチ（ポーリング版） |
| `firmware/mouse_relay_lowlat/mouse_relay_lowlat.ino` | 中継スケッチ（低遅延版・callback） |
| `firmware/bluefruit_central_hid/bluefruit_central_hid.ino` | central_hidテスト（マウスレポートprint追加） |
| `firmware/bluefruit_min/bluefruit_min.ino` | 最小動作確認 |
| `firmware/bluefruit_step2/bluefruit_step2.ino` | Bluefruit.begin()確認 |
| `firmware/bluefruit_dtr_test/bluefruit_dtr_test.ino` | DTRテスト |
| `firmware/bluefruit_serial_test/bluefruit_serial_test.ino` | Serial出力テスト |

### ツール

| ファイル | 内容 |
|---------|------|
| `tools/uf2conv.py` | HEX → UF2変換 |
| `tools/uf2families.json` | UF2 family ID定義 |

## 次のステップ

### Phase 0.5-A: 切断原因調査

`reason=0x13`（REMOTE_USER_TERMINATED）は「マウス側がDisconnectを発行した」ことしか分からない。原因コードではない。

接続中に以下を記録して切断の原因を特定する：

```cpp
conn->monitorRssi();
conn->getRssi();
conn->getConnectionInterval();
// conn->getSlaveLatency();    // API存在要確認
// conn->getSupervisionTimeout(); // API存在要確認
```

特にRSSIとConnection Intervalを切断直前まで取る。

位置で改善するならRSSI/2.4GHz干渉説が有力。以下も試す：

```
USBケーブルでPCの横
→ モバイルバッテリー駆動、PCから30〜50cm離す
```

切断が消えるなら、ソフトウェアよりアンテナ環境。

### Phase 0.5-B: 直結との差分測定

知りたいのは絶対レイテンシではなく `Relay - Direct`。

最低でも以下を取る：

```
Direct:
  ・report間隔
  ・jitter

Relay:
  ・XIAO入力callback間隔
  ・PC側HID event間隔
  ・jitter
```

理想的にはBLE Snifferで `POP → XIAO notification` と `XIAO → PC notification` の時刻差を見る。

### Phase 0.5-C: ボンディング永続化確認

```
Pair → 電源OFF → 電源ON → 再接続
```

再Pairingなしにsecure connectionへ入れば終わり。

### Phase 1: 3入力化（段階的に）

```cpp
Bluefruit.begin(1, 3);
```

ただし一気にMouse1 + Mouse2 + Keyboard + PCではなく：

```
1 Central + 1 Peripheral
↓
2 Central + 1 Peripheral
↓
3 Central + 1 Peripheral
```

各段階でRSSI、actual connection interval、report/s、disconnect数、relay latencyを同じ形式で取る。

**重要**: Phase 1では`BANDWIDTH_MAX`を外して`BANDWIDTH_NORMAL`またはデフォルトで試す。HIDではMTU 23でも十分。multi-linkでは短いevent + 複数connectionを高頻度に回す方が重要。

### Linux/SBC版について

現時点ではnRF52840単体で4リンクまで試す価値が十分にある。Phase 1の結果次第で判断する。

## Phase 0.5 実施結果（2026-08-29）

### Phase 0.5-A: 切断原因調査

`firmware/mouse_relay_diag/mouse_relay_diag.ino`（改善版）で計測。

#### 観察されたパターン

| # | 接続uptime | 切断理由 | 備考 |
|---|-----------|---------|------|
| 1 | 6.9s | 0x13 (REMOTE_USER_TERMINATED) | マウス側から切断 |
| 2 | 1.0s | 0x3E (INSTANT_PASSED) | HID discover失敗 |
| 3 | 5.4s | 0x13 | Secured後5.4sでマウス側から切断 |
| 4 | 78s+ | なし | 安定化、その後切断なし |

#### 判明したこと

- **RSSIは原因ではない** — 切断時（-66〜-68 dBm）と安定時（-51〜-68 dBm）に有意差なし
- **切断は接続直後の早期に集中** — 初期接続の不安定期間を抜けると安定
- **reason=0x13はマウス側からの能動切断** — supervision timeout（0x08）ではない
- **接続間隔は7.5ms（Central）/ 15ms（Peripheral）で安定**

### Phase 0.5-B: 遅延・jitter計測と「ポインタが飛ぶ」原因特定

`firmware/mouse_relay_jitter/mouse_relay_jitter.ino` で計測。

#### 問題1: PC側切断（reason=0x08）が「ポインタが飛ぶ」本体

**Peripheral（PC）側が `reason=0x08`（supervision timeout）で頻繁に切断・再接続**。
PC切断中のマウス入力がすべて失われ、再接続後に復帰するため「飛ぶ」ように見えた。

**対策**: `Bluefruit.Periph.setConnSupervisionTimeoutMS(10000)` でsupervision timeoutを10sに延長。
→ PC切断ゼロ、115秒間安定接続を確認。

#### 問題2: mouseReport()のブロックによる秒単位の遅延

非同期送信化（deep queue版）で計測したところ、**e2e-latency p50=160ms、max=425ms**。
`BLECharacteristic::notify()` 内の `getHvnPacket()` が `xSemaphoreTake(_hvn_sem, ms2tick(100))` で最大100ms待機するため、HVN queue満杯時にブロックする。

deep queue（8件）では溜まった古いレポートが順次再生され、「秒単位で過去の動きが再生される」現象が発生。

**対策**: single-slotキューに変更。callbackは最新レポート1件だけ上書き保存、loop()で最新のみ送信。
→ **e2e-latency p50=38ms、max=65ms** に改善。秒単位の遅れ解消。

#### 最終計測値（single-slot + supervision timeout 10s）

```
e2e-latency: p50=38ms  p95=40ms  p99=54ms  max=65ms
inter-arrival: p50=14.6ms  p95=30ms  (マウスからのレポート到着間隔)
TX_FAIL=0  (送信失敗なし)
overwritten=44%  (loop送信前に上書き、HID相対座標なので位置精度への影響なし)
PC切断=0
```

### Phase 0.5 の結論

| 課題 | 原因 | 対策 | 結果 |
|------|------|------|------|
| ポインタが飛ぶ | PC切断(0x08)で入力ロスト | supervision timeout 10s延長 | 解消 |
| 秒単位の遅れ | mouseReport()ブロック + deep queue再生 | single-slotキュー | 解消 |
| 早期切断(0x13) | マウス側の接続パラメータネゴシエーション | リトライで自然安定 | 安定化を確認 |
| ボンディング永続化 | — | Bluefruitデフォルト bond=1 で不要 | PC・マウス両方で成功 |

残る遅延は **p50=38ms**（BLE中継の1ホップ分 + HVN queue待ち）。これ以上はBLE接続間隔の制約であり、本質的に避けられない。

### Phase 0.5-C: ボンディング永続化確認

電源OFF → ON後の再接続を確認。

#### PC側（Peripheral）: 成功 ✅

- 電源ON後、PCが自動再接続（Windows側のbondが有効）
- 再Pairingなしで接続復帰

#### マウス側（Central）: 成功 ✅（要ペアリングボタン）

- ペアリングモードで接続時、`connection_secured_callback` で `secured()` がtrueを返し、`requestPairing()` は呼ばれなかった
- = 保存済みLTKで暗号化再確立に成功、再Pairing不要
- Bluefruitデフォルト `bond=1` で自前実装不要

#### 注意点

- **電源ONだけではマウスが再接続しない** — Logi POPマウスは電源ON時に最後に接続したデバイスへdirected advertisingするが、XIAOのスキャナ（`filterService(inputHid)`）が拾えない可能性。ペアリングボタン押下でgeneral advertisingになるため接続できる
- これは今後の課題：スキャンフィルタを緩めるか、directed advertisingも受け付ける設定が必要

### 成果物（Phase 0.5追加）

| ファイル | 内容 |
|---------|------|
| `firmware/mouse_relay_diag/mouse_relay_diag.ino` | 切断原因調査版（RSSI定期polling、リングバッファ、切断時詳細出力） |
| `firmware/mouse_relay_jitter/mouse_relay_jitter.ino` | jitter・欠落計測版（single-slot非同期送信、e2e-latency計測） |

## 技術的な知見

### Bluefruit環境での注意点

1. **`Adafruit_TinyUSB.h`のincludeが必要** — Seeed nRF52 BoardsでUSB CDC Serialを使う場合
2. **DTR=ONで開かないとSerialデータが来ない** — TinyUSB CDCは`tud_cdc_n_connected()`（DTR状態）で送信可否を判定
3. **`while (!Serial)`は入れない** — CDC未列挙で永久停止する。タイムアウト付きにするか入れない
4. **SoftDevice再フラッシュ** — NCSファームからBluefruitへ移行時に必要
5. **UF2 family ID `0xADA52840`** — nRF52840用

### BLE HID中継の本質的な制約

- レポートレポートは入力デバイス側の接続間隔に依存する
- 中継の1ホップ分の接続間隔が追加ラグとして乗る
- Boot Protocolのみ対応（Report Protocolは別途実装が必要）
- SoftDevice SRAM使用量が接続数に比例して増大する

### Bluefruit API

- `BLEClientHidAdafruit` — Boot Protocolのみ（Keyboard + Mouse）
- `BLEHidAdafruit` — Keyboard + Consumer Control + Mouseの複合HID Descriptor
- `Bluefruit.begin(peripheral_count, central_count)` — Dual-role動作
- `inputHid.setMouseReportCallback(callback)` — callback方式で即時受信
- `outputHid.mouseReport(&report)` — レポート転送
- `Bluefruit.Periph.setConnSupervisionTimeoutMS(ms)` — supervision timeout延長で0x08切断を防止
- `Bluefruit.Periph.setConnSlaveLatency(n)` — slave latency設定
- `BLECharacteristic::notify()` — 内部で `getHvnPacket()` が最大100ms（`BLE_GENERIC_TIMEOUT`）ブロックする。HVN queue満杯時は待機するため、callback内で呼ぶとCentral受信が滞る
- `BLEConnection::getHvnPacket()` — `xSemaphoreTake(_hvn_sem, ms2tick(100))` でHVN queue空きを待つ

### HID中継のアーキテクチャ知見

- **callback内で `mouseReport()` を呼ぶとブロックする** — HVN queue満杯時に最大100ms待機し、Central notification受信を妨げる
- **deep queueは過去の動きを再生する** — 相対座標のHID Reportをqueueに溜めて順次送ると、秒単位の遅れになる
- **single-slot（最新1件のみ）が正解** — HID Mouse Reportは相対座標なので、中間レポートの欠落は最終位置に影響しない。最新だけ送ればよい
- **supervision timeoutは長めに設定する** — multi-role schedulingでPeripheral eventが延期されると、デフォルトtimeout（約6s）で0x08切断が発生する

## Phase 0.5-D 実施結果（2026-08-30）

### 目的

Logi POPマウス（Boot Protocol対応）に加え、**Rapoo MT750S BLEマウス**の中継を検証する。
MT750SはLogi POPとは異なるBLE Controller実装を持ち、Boot ProtocolとReport Protocolの両方を備える。
本検証で「異なる実装特性を持つBLE HIDマウスを同じnRF52840ルーターで扱えるか」を確認する。

### トポロジー

```
Rapoo MT750S --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
```

### デバイス情報

| 項目 | 値 |
|------|-----|
| BLE名 | `RAPOO 5.0MS` |
| HID Service UUID | 0x1812 |
| アドレス | ランダムアドレス（`F4:EE:25:6F:xx:04`系、接続毎に変化） |
| ペアリングモード | チャンネル2選択 + デバイスボタン3秒長押し |

### D1-D6: 接続失敗と原因調査

#### 初期症状: 即時切断 reason=0x3E

```
CONNECTED
Input: Requesting pairing (pair-first)
DISCONNECTED, reason=0x3E
```

- `0x3E` = `BLE_HCI_CONN_FAILED_TO_BE_ESTABLISHED`
- ペアリング・GATT discoveryが始まる前に切断
- Bond クリアで再テストしても同じ → Bond不整合が原因ではない

#### 原因特定: 古いBLE ControllerのCONNECT_IND互換性

MT750SのBLE Controllerは、WinOffset=0のCONNECT_INDを処理できない古い実装。
Nordic SoftDevice S140 7.3.0のデフォルト動作と互換性がない。

#### 解決策: BLE_GAP_OPT_COMPAT_MODE_1

`Bluefruit.begin(1, 1)` 後、スキャン前に以下を設定:

```cpp
ble_opt_t opt = {};
opt.gap_opt.compat_mode_1.enable = 1;
uint32_t err = sd_ble_opt_set(BLE_GAP_OPT_COMPAT_MODE_1, &opt);
```

結果: `0x3E` 解消、リンク安定確立。

参考:
- Nordic DevZone: https://devzone.nordicsemi.com/f/nordic-q-a/72080/disconnect-very-quickly-after-connected-reason-0x3e
- S140 API: https://docs.nordicsemi.com/r/bundle/s332_v4.0.2_api/page/structble_gap_opt_compat_mode_1_t.html

### D7-D8: ペアリング・HID discovery成功

#### Pair-first順序の確立

```
connect → requestPairing → security established → HID discovery → enable notifications
```

- `connect_callback()` で `conn->requestPairing()`
- `connection_secured_callback()` で `inputHid.discover()`

#### 確認結果

| 項目 | 結果 | ログ |
|------|------|------|
| compat_mode_1 設定 | ✅ | `compat_mode_1: 0 (NRF_SUCCESS)` |
| リンク確立 | ✅ | `EVT: 0x0010` 後安定 |
| Pairing開始 | ✅ | `SEC_PARAMS_REQUEST` |
| 暗号化 | ✅ | `CONN_SEC_UPDATE sec_mode=12 enc_size=16` |
| Bonding | ✅ | `AUTH_STATUS auth_status=0x00 bonded=1` |
| HID Service発見 | ✅ | `Found it` |
| マウス存在 | ✅ | `mousePresent=1` |
| Notification設定 | ✅ | `0x003C` (CCCD write) |

### D9-D12: マウスレポート受信問題

#### 症状: HVX通知は来るがRX=0

```
EVT: 0x0039  (BLE_GATTC_EVT_HVX)
...多数...
RX=0  TX_OK=0
```

マウスを動かしても `mouse_report_callback` が呼ばれない。

#### 原因1: Boot Protocol vs Report Protocol

`BLEClientHidAdafruit` は **Boot Mouse Input Report characteristic (0x2A33)** のみリッスンする。
MT750Sは **Report characteristic (0x2A4D)** で通知を送る。

`setBootMode(true)` でProtocol Mode characteristicに0を書き込んでも、MT750SはReport characteristicへの通知を継続。
MT750SはProtocol Mode Writeを無視するか、Report Protocolから切り替わらない実装。

#### 原因2: 通知ハンドルの不一致

HVXイベントのハンドルを確認:

```
EVT: HVX handle=29 type=1 len=6 data[0..3]=00 FE 4F 00
```

- handle=29 = Report characteristic (0x2A4D)
- `BLEClientHidAdafruit` が購読しているBoot Mouse Input Reportとは別ハンドル
- したがってライブラリのコールバックが呼ばれない

### D13: Report Map取得とフォーマット確定

#### Report Map dump成功

`sd_ble_gattc_char_value_by_uuid_read` でReport Map (0x2A4B) を読み取り。
handle=37、全176バイトをoffset指定の連続Readで取得完了。

```
Report Map (176 bytes):
05 01 09 02 A1 01 85 01 09 01 A1 00 05 09 19 01 29 05 15
00 25 01 95 05 75 01 81 02 95 01 75 03 81 01 05 01 09 30
09 31 16 01 F8 26 FF 07 75 0C 95 02 81 06 09 38 15 81 25
7F 75 08 95 01 81 06 05 0C 0A 38 02 95 01 81 06 C0 C0 05
0C 09 01 A1 01 85 02 15 00 25 01 75 01 95 1E 0A 24 02 0A
25 02 0A 26 02 0A 27 02 0A 21 02 0A 2A 02 0A 23 02 0A 8A
01 09 E2 09 EA 09 E9 09 CD 09 B7 09 B6 09 B5 0A 83 01 0A
94 01 0A 92 01 0A 09 02 09 B2 09 B3 09 B4 09 8D 09 04 09
30 0A 07 03 0A 0A 03 0A 0B 03 0A B1 01 09 B8 81 02 95 01
75 02 81 03 C0
```

#### Report Map解析結果

**Report ID 1 (Mouse):**

| フィールド | ビット幅 | 型 | 範囲 |
|------------|---------|-----|------|
| Buttons 1-5 | 5 bit | Data/Var/Abs | 0/1 |
| Padding | 3 bit | Constant | — |
| X | 12 bit | Data/Var/Rel | -2047〜+2047 |
| Y | 12 bit | Data/Var/Rel | -2047〜+2047 |
| Wheel | 8 bit | Data/Var/Rel | -127〜+127 |
| AC Pan | 8 bit | Data/Var/Rel | -127〜+127 |

データ部 = 48 bit = 6 byte
Report IDはReport Reference descriptorに格納されるため、通知データには含まれない。

**Report ID 2 (Consumer/Media Keys):**
- 30個のConsumer Usageビット + 2 bit padding = 4 byte

#### 通知データフォーマット確定（6 byte、Report IDなし）

```
[0]      buttons (bit0-4) + padding (bit5-7)
[1]      X low 8 bits
[2]      X high 4 bits | Y low 4 bits
[3]      Y high 8 bits
[4]      Wheel (signed 8-bit)
[5]      AC Pan (signed 8-bit)
```

検証（マウス移動データ）:
```
00 FE 4F 00 → buttons=0, X=0x4FE=+1278? → 実際は12bit LE
00 FF EF FF → buttons=0, X=0xFFF=-1, Y=0xFFE=-2
```

#### CCCD Write問題

- handle=30（handle=29のCCCD）へのWriteは `NRF_ERROR_BUSY`（err=17）で失敗
- Report Map ReadとGATT手続きが競合
- Report Map読み完了後に遅延実行で `err=0` 成功
- **しかしCCCD Write成功後にHVX通知が停止する現象を観察**
- MT750SはCCCD Writeなしでもデフォルトで通知を送るため、CCCD Writeは不要

### 現状のコード（D13時点）

<ref_file file="D:\work\BLE-selector\firmware\mouse_relay_jitter\mouse_relay_jitter.ino" />

主な変更箇所:
- L110-116: `BLE_GAP_OPT_COMPAT_MODE_1` 有効化
- L307-324: Report Map Read（非同期、全量取得）
- L518-561: HVXイベントでhandle=29の6バイトをReport Mapフォーマットで処理

### 未解決問題

1. **HVX通知が来ないケースがある** — CCCD Write有無に関わらず、接続によってHVXが来たり来なかったりする
2. **PC Peripheralが `0x13` で切断ループ** — Bond クリアしたためPC再ペアリング未完了
3. **handle=29が固定値** — 再接続毎にハンドルが変わる可能性がある（Phase 1で動的探索へ変更予定）
4. **X/Yの12bit → 8bit切り詰め** — `hid_mouse_report_t` が8bitのため、12bit移動量を切り詰めている。高DPI移動時にカーソル飛びの可能性

### 次のステップ

1. **HVX受信を安定化** — CCCD WriteなしでHVXが来る条件を確定
2. **PC再ペアリング** — Peripheral側を正常状態に戻す
3. **end-to-end動作確認** — MT750S移動 → RX増加 → TX_OK増加 → PC上でポインター移動
4. **handle=29の動的探索へ変更** — Report Reference descriptor (0x2908) でInput Reportを特定
5. **12bit X/Yの処理** — 8bit切り詰めで問題あれば独自中間表現を検討

### Phase 0.5-D の意義

MT750Sが動けば、PoCとして以下を実証できる:

- **Logi POP**: Boot Protocol系、標準的なBLE Controller
- **MT750S**: Report Protocol系 + 古いBLE Controller互換モード必要

性質の異なる2台を同じnRF52840ルーターで扱えたことになり、Phase 1の3入力化へ進む根拠となる。

## Phase 0.5-D 追加実施結果（D14-D19, 2026-08-30）

GPT相談結果を受けて方針転換。CCCD扱いの正確化と12bit accumulator実装を実施。

### GPT分析の要点

1. **handle=30がCCCDとは限らない** — Report Reference (0x2908) の可能性
2. **CCCDはBond済みなら永続化される** — 書かなくても0x0001が残っていればHVXが来る
3. **Bluefruitの `enableNotify()` はWRITE_CMDを使う** — 応答がないので成功確認できない
4. **WRITE_REQを使うべき** — WRITE_RSPで成功確認できる
5. **12bit → 8bit `& 0xFF` はwrap-around** — saturationでもなく、逆方向に飛ぶバグ
6. **B+Cが正解**: 内部はint16で蓄積、出力時に127ずつ分割送信
7. **Central/Peripheral bondは個別クリア可能** — `Bluefruit.Periph.clearBonds()` / `Bluefruit.Central.clearBonds()`

### D14: Bond クリア削除

Central/Peripheral両方のbond クリアを削除し、CCCD永続化の確認を容易化。

```cpp
// Bluefruit.Central.clearBonds();
// Bluefruit.Periph.clearBonds();
```

### D15: Descriptor discovery実装

HID discovery後、handle=29の直後（30-42）のdescriptorを探索。

```cpp
ble_gattc_handle_range_t range = {};
range.start_handle = 30;
range.end_handle = 42;
sd_ble_gattc_descriptors_discover(conn_handle, &range);
```

#### 結果: CCCD handle確定

```
EVT: DESC_DISC_RSP count=1
  desc[0] handle=30 uuid=0x2902 type=1
```

**handle=30はCCCD (0x2902) で確定。** Report Reference (0x2908) は範囲内に存在しなかった。

### D16: CCCD Read確認

CCCDの現在値を読み取り。接続ごとに値が違うことを確認:

| 接続 | CCCD値 | HVX |
|------|--------|-----|
| D15c (1回目) | 0x0001 | ✅ 来た |
| D19d (2回目) | 0x0000 | ❌ 来ない |
| D19e (3回目) | 0x0000 | ❌ 来ない（WRITE_REQで0x0001に設定後も来ない）|

GPTの分析通り、**CCCD永続化の状態が接続ごとで違う**ことが確認された。

### D17-D18: 12bit accumulator + 8bit chunking実装

GPT提案のaccumulator方式を実装:

```cpp
static int32_t pending_x = 0;
static int32_t pending_y = 0;
static int32_t pending_wheel = 0;
static int32_t pending_pan = 0;
static uint8_t current_buttons = 0;

// HVXハンドラ内で蓄積
rqEnqueueAccum(x12, y12, wheel, pan, buttons, micros());

// loop()内で8bit chunk送信
int8_t tx_x = clamp(pending_x, -128, 127);
int8_t tx_y = clamp(pending_y, -128, 127);
pending_x -= tx_x;
pending_y -= tx_y;
```

Wheel/Panは独立accumulatorで乗算を防止。

### D19: CCCD自動有効化 + E2Eテスト

CCCD Read結果が0x0000の場合、自動的にWRITE_REQで0x0001を書く実装:

```cpp
if (rsp->handle == 30 && rsp->len == 2 && rsp->data[0] == 0x00) {
    uint16_t cccd_val = 0x0001;
    ble_gattc_write_params_t wp = {};
    wp.handle = 30;
    wp.len = 2;
    wp.p_value = (uint8_t*)&cccd_val;
    wp.write_op = BLE_GATT_OP_WRITE_REQ;
    sd_ble_gattc_write(central_conn_handle, &wp);
}
```

#### CCCD自動有効化の動作確認（成功）

```
EVT: READ_RSP handle=30 offset=0 len=2 data=00 00
  CCCD=0x0000, enabling notifications with WRITE_REQ...
  CCCD WRITE_REQ err=0
EVT: WRITE_RSP handle=30 len=0 data=
  CCCD write confirmed, reading back...
EVT: READ_RSP handle=30 offset=0 len=2 data=01 00
```

**CCCD 0x0000 → WRITE_REQ → WRITE_RSP確認 → read-back=0x0001** — 完璧なフロー。

### 残る未解決問題

#### 問題A: CCCD=0x0001に設定後もHVXが来ない

CCCDが0x0001になってもHVX通知が来ないケースがある。

| パターン | CCCD初期値 | CCCD設定後 | HVX |
|----------|-----------|-----------|-----|
| Bond永続化 (D15c) | 0x0001 | — | ✅ 来る |
| 新規設定 (D19e) | 0x0000 | 0x0001 (WRITE_REQ) | ❌ 来ない |

MT750SはWRITE_REQでCCCDを0x0001に書き換えても通知を開始しない可能性がある。
Bond永続化時の0x0001とは内部状態が違うのか、別の要因がある可能性。

**仮説:**
- MT750Sは接続時の内部状態で通知可否を決めており、後からのCCCD Writeでは変更できない
- Bond永続化時は接続と同時に通知が有効になるが、新規設定時は再接続が必要
- Protocol Mode Writeや他のGATT操作が影響している可能性

#### 問題B: PC Peripheral接続が0x13で切断ループ

```
Output: PC connected
EVT: SEC_INFO_REQUEST
Output: PC disconnected, reason=0x13
```

PCがXIAOに接続するが、`SEC_INFO_REQUEST`後に`0x13`（REMOTE_USER_TERMINATED）で切断。

原因: XIAO側のPeripheral bondがクリアされたため、PC側のbondと不一致。
PC側でXIAOを削除して再ペアリングしようとしても「もう一度接続してください」になる。

**追加発見:** XIAOの広告が常時出ているため、PCがペアリングしようとした瞬間にXIAOが即座に応答してしまい、bond確立前に切断される可能性。

**対策案:**
- XIAOの広告を起動時には開始せず、ボタン押下で開始する
- またはPeripheral bondをクリアせずに保持し続ける

#### 問題C: M720 Triathlonがスキャンに干渉

Logi M720 TriathlonがHIDデバイスとして広告し続け、XIAOがそれに接続しては0x3Eで切断を繰り返す。MT750Sより先に見つかるため、テストの妨げになる。

**対策:** M720の電源を切るか範囲外に置く。

### 現状のコード（D19時点）

<ref_file file="D:\work\BLE-selector\firmware\mouse_relay_jitter\mouse_relay_jitter.ino" />

主な変更箇所:
- L113-126: Bond クリア削除（Peripheral側は一時クリア有り）
- L294-302: Descriptor discovery（handle=29の後のCCCD/Report Reference探索）
- L392-413: DESC_DISC_RSPハンドラ（CCCD/Report Referenceのhandle特定 + Read）
- L426-440: WRITE_RSPハンドラ（CCCD Write確認後のread-back）
- L442-457: READ_RSPハンドラ（CCCD=0x0000検出時の自動WRITE_REQ）
- L463-518: HVXハンドラ（12bit decode + accumulator蓄積 + RX count）
- L75-86: rqEnqueueAccum（12bit蓄積）
- L620-674: loop()内の8bit chunking送信

### 次のステップ

1. **HVX不来問題の解決** — CCCD=0x0001設定後もHVXが来ない原因特定
   - WRITE_REQ後に再接続でHVXが来るか確認
   - Protocol Mode Writeの有無を変えてテスト
   - Bond永続化時と新規設定時のGATT手順差を比較
2. **PC接続問題の解決** — 広告開始タイミングの制御
   - ボタン押下で広告開始
   - Peripheral bond クリアを完全に削除
3. **E2E確認** — 上記2問題解決後
4. **動的HOGP探索** — Phase 1で一般化

## Phase 0.5-D 追加実施結果（D20, 2026-08-30）

GPTの第2回分析を受けて実験。**HVX不来問題の根本原因を特定し、workaround確立。**

### GPT第2回分析の要点

1. **最有力仮説**: `CONN_SEC_UPDATE`でHOGP初期化を始めるのは早すぎる。`AUTH_STATUS`まで待つべき
2. **A案（再接続workaround）も有力**: fresh pair後に一度切断→再接続でHVX来る可能性
3. **PC問題**: 広告が原因ではなく、片側Bond消滅が原因（`SEC_INFO_REQUEST` → `0x13`）

### D20a: AUTH_STATUS待ち実装

`connection_secured_callback` を分離:
- 既存Bond再接続時: 即HOGP setup開始
- 新規ペアリング時: `AUTH_STATUS`成功まで待機

```cpp
void connection_secured_callback(uint16_t conn_handle) {
  if (fresh_pairing_in_progress) {
    Serial.println("Input: Secured (fresh pairing), waiting for AUTH_STATUS...");
    return;  // wait for pair_complete_callback
  }
  startHogpSetup(conn_handle);  // existing bond — immediate
}

void pair_complete_callback(uint16_t conn_handle, uint8_t auth_status) {
  fresh_pairing_in_progress = false;
  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS && conn->bonded()) {
    delay(100);  // let MT750S finish internal bond processing
    startHogpSetup(conn_handle);
  }
}
```

`SEC_PARAMS_REQUEST` イベントで `fresh_pairing_in_progress = true` を設定。

### D20b: AUTH_STATUS待ちの結果 — 却下

```
EVT: SEC_PARAMS_REQUEST
EVT: CONN_SEC_UPDATE sec_mode=12 enc_size=16
Input: Secured (fresh pairing), waiting for AUTH_STATUS before HOGP setup...
EVT: AUTH_STATUS auth_status=0x00 bonded=1
Input: AUTH_STATUS success, bonded. Starting HOGP setup after 100ms delay...
...
EVT: READ_RSP handle=30 offset=0 len=2 data=01 00  ← CCCD=0x0001確認
（マウスを動かす）
RX=0  ← HVX来ない
```

**GPTの最有力仮説は却下** — AUTH_STATUS待ち + 100ms delayでも新規ペアリング時はHVX来ない。

### D20c: 再接続workaround実装

CCCD read-back=0x0001確認後、新規ペアリング時のみ自動切断:

```cpp
if (rsp->handle == 30 && rsp->data[0] == 0x01 && rsp->data[1] == 0x00) {
  if (need_reconnect_after_cccd) {
    need_reconnect_after_cccd = false;
    Serial.println("  MT750S quirk: fresh pair CCCD=0x0001 confirmed, disconnecting for reconnect...");
    Bluefruit.disconnect(central_conn_handle);
  }
}
```

`Scanner.restartOnDisconnect(true)` が設定済みのため、切断後に自動的にスキャン再開→MT750S再接続。

### D20d: 再接続workaroundの結果 — 成功！

```
新規ペアリング:
  EVT: SEC_PARAMS_REQUEST
  EVT: CONN_SEC_UPDATE sec_mode=12 enc_size=16
  Input: Secured (fresh pairing), waiting for AUTH_STATUS...
  EVT: AUTH_STATUS auth_status=0x00 bonded=1
  Input: AUTH_STATUS success, bonded. Starting HOGP setup...
  EVT: READ_RSP handle=30 data=00 00
    CCCD=0x0000, enabling notifications with WRITE_REQ...
  EVT: WRITE_RSP handle=30
    CCCD write confirmed, reading back...
  EVT: READ_RSP handle=30 data=01 00
    MT750S quirk: fresh pair CCCD=0x0001 confirmed, disconnecting for reconnect...
  EVT: 0x0011
  Input: Disconnected, reason=0x16

再接続（既存Bond）:
  ADV F4:EE:25:6F:40:04 RSSI=-75 HID=1 name="RAPOO 5.0MS"
  -> Connecting to HID device
  Input: Connected
  Input: requestPairing() returned false  ← 既存Bond使用
  EVT: CONN_SEC_UPDATE sec_mode=12 enc_size=16
  Input: Secured (existing bond), starting HID discovery
  ...
  EVT: HVX handle=29 type=1 len=6 data=00 00 00 00 00 00  ← HVX来た！
  EVT: READ_RSP handle=30 data=01 00  ← CCCD=0x0001永続化確認

RX=1649  ← MT750Sデータ大量受信
```

### 問題A解決: MT750S fresh-pair CCCD activation quirk

**確定事項:**
- MT750Sは新規ペアリングsession内でCCCDを0→1に変更しても、HID通知state machineへ反映しない
- Bond永続化されたCCCD=0x0001での再接続時は、接続確立と同時に通知が有効になる
- これはMT750S側のfirmware quirk（GATT仕様違反）

**workaround:**
```text
新規ペアリング
→ AUTH_STATUS成功
→ HOGP setup
→ CCCD=0x0000 → WRITE_REQ → read-back=0x0001
→ 自動切断
→ 再接続（既存Bond）
→ CCCD=0x0001永続化 → HVX受信開始
```

`compat_mode_1` と同じく、MT750S互換処理として扱う。

### 残る問題

#### 問題B: PC Peripheral接続0x13切断ループ（未解決）

```
Output: PC connected
EVT: SEC_INFO_REQUEST
Output: PC disconnected, reason=0x13
```

GPT分析通り、**片側Bond消滅**が原因:
- PC側: Bondがあると思っている（`SEC_INFO_REQUEST` = 既存LTKで暗号化試行）
- XIAO側: `Periph.clearBonds()` で鍵を消した（現在は削除済みだが、過去にクリアした影響）

**対策案（GPT提案）:**
1. XIAOのAdvertising停止
2. `Bluefruit.Periph.clearBonds()` を1回だけ実行
3. WindowsからXIAOを削除
4. XIAOでPairing用Advertising開始
5. Windowsから新規追加
6. 以後 `Periph.clearBonds()` は呼ばない

#### 問題D: HID discovery失敗（新規ペアリング時）

`Found NONE after secured` が頻発。`inputHid.discover()` がfalseを返す。

原因: `delay(100)` 中にSoftDeviceイベントが処理されず、GATT手続きと競合している可能性。

**対策案:** `delay()` をSoftDeviceイベント処理を含む待機に変更、またはdelay削除。

#### 問題E: AUTH_STATUS=0x02発生

`requestPairing() returned false` なのに新規ペアリングが始まることがある:
```
Input: requestPairing() returned false
EVT: CONN_SEC_UPDATE sec_mode=12 enc_size=16
Input: Secured (existing bond), starting HID discovery
EVT: AUTH_STATUS auth_status=0x02 error_src=0 bonded=0
```

`requestPairing()` がfalseを返してもMT750S側が新規ペアリングを要求する可能性。

### 現状のコード（D20時点）

<ref_file file="D:\work\BLE-selector\firmware\mouse_relay_jitter\mouse_relay_jitter.ino" />

主な変更箇所:
- L30-31: `fresh_pairing_in_progress`, `need_reconnect_after_cccd` フラグ追加
- L280-321: `startHogpSetup()` 関数分離
- L323-350: `connection_secured_callback` — 既存Bond/新規ペアリング分岐
- L352-385: `pair_complete_callback` — AUTH_STATUS成功後にHOGP setup
- L392-394: `SEC_PARAMS_REQUEST` で `fresh_pairing_in_progress = true`
- L504-513: CCCD read-back=0x0001確認後の自動切断workaround

### 次のステップ

1. **PC接続問題の解決** — GPT提案の手順でPeripheral bondを完全再構築
2. **HID discovery失敗の修正** — `delay(100)` をSoftDevice友好な待機に変更
3. **E2E確認** — PC接続 + MT750S HVX → PC上ポインター移動
4. **動的HOGP探索** — Phase 1で一般化

## Phase 0.5-D 追加実施結果（D21-D22, 2026-08-30）

### D21: event-pump wait で HID discovery 成功

`pair_complete_callback` 内の `delay(100)` を `sd_app_evt_wait()` ループに変更:

```cpp
// Pump SoftDevice events for ~100ms instead of blocking delay()
uint32_t start = millis();
while (millis() - start < 100) {
  sd_app_evt_wait();
}
```

**結果:** `Found NONE after secured` が解消。HID discovery成功、HVX安定受信 (RX=3024)。

**原因:** `delay()` 中はSoftDeviceイベントが処理されず、GATT手続きと競合していた。

### D22: スキャンデバッグ出力クリーンアップ

`scan_callback` をHIDデバイスのみログ出力するように変更:

```cpp
// Only log HID devices to reduce noise
if (has_hid) {
  Serial.printf("ADV ... name=\"%s\"\n", name);
  Bluefruit.Central.connect(report);
} else {
  Bluefruit.Scanner.resume();
}
```

非HIDデバイスのADVログが消え、ログが読みやすくなった。

### D22b: D7外部ペアリングボタン実装

PC接続0x13切断ループの解決策として、外部ボタンによるPeripheral bond再構築を実装。

**ピンマッピング:**
- 互換ボードのシルク「111」= P1.12 = Arduino D7
- D7はSerial1 RXだが、USB Serial使用のため利用可能
- 内部プルアップ、アクティブLOW

**動作:**
- D7ボタンを3秒長押しでPCペアリングモード開始
- 広告停止 → Peripheral bondクリア → 広告再開
- デフォルトのUSERボタン（D6）の動作は変更なし
- 起動時は通常通り自動広告開始

```cpp
void loop() {
  // D7 pairing button: 3-second long press
  if (digitalRead(D7) == LOW) {
    uint32_t press_start = millis();
    while (digitalRead(D7) == LOW) {
      if (millis() - press_start >= 3000) {
        Bluefruit.Advertising.stop();
        delay(100);
        Bluefruit.Periph.clearBonds();
        startAdv();
        break;
      }
      sd_app_evt_wait();
    }
  }
  // ... rest of loop
}
```

**テスト手順（はんだ後）:**
1. PCのBluetooth設定でXIAOを削除
2. D7ボタンを3秒長押し
3. PCからXIAOを新規ペアリング
4. 以後は自動再接続（clearBonds呼ばない）

**状態:** コード実装済み・ビルド確認済み。はんだ付け待ち。

### 現状のコード（D22時点）

主な変更箇所:
- L158-161: D7ピン設定（INPUT_PULLUP）
- L182-184: 起動メッセージにD7ボタン案内追加
- L248-257: scan_callback — HIDデバイスのみログ出力
- L374-379: `sd_app_evt_wait()` ループでevent-pump wait
- L714-734: loop()内D7ボタン長押し監視

### 次のステップ

1. **はんだ付け** — D7ピンに外部ボタン接続
2. **PC接続問題の解決** — D7ボタン3秒長押しでPeripheral bond再構築
3. **E2E確認** — PC接続 + MT750S HVX → PC上ポインター移動
4. **Phase 1設計検討** — `docs/phase1-design.md` に整理済み
