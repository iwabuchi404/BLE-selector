# Bluefruit PoC 計画

## 目的

BLE HID Routerの成立性を最短で確認する。

```
Logi POP Mouse
    ↓ BLE
XIAO nRF52840 (Bluefruit Central HID)
    ↓
XIAO nRF52840 (Bluefruit Peripheral HID)
    ↓ BLE
PC
```

## なぜBluefruitか

### NCS PSA Crypto問題の回避

NCS v3.4.0でPSA CryptoのECC鍵生成が`-147` (NOT_SUPPORTED)で失敗し、
SMP LE Secure Connectionsペアリングができない問題が未解決。

BluefruitはNordic SoftDevice S140を使うため、PSA Crypto層を経由しない。
SMP/ECC鍵生成はSoftDevice内部で処理される。

### 必要なAPIが揃っている

- `BLEClientHidAdafruit` — BLEキーボード・マウスを受ける（Central側）
- `BLEHidAdafruit` — PCにBLEキーボード・マウスとして送る（Peripheral側）
- `Bluefruit.begin(peripheral_count, central_count)` — Central/Peripheral同時動作
- Bonding / Security — ライブラリ内蔵

### 公式サンプルが存在する

- `central_hid` — scan → connect → discover → pairing → notification まで実装済み
- `blehid` — Keyboard + Consumer Control + Mouseの複合HID Descriptor

## 制限事項

### Boot Protocolのみ

`BLEClientHidAdafruit`はBoot Protocolのみ対応：
- Boot Mouse ✓
- Boot Keyboard ✓
- 独自Report Descriptor ✗
- Consumer Control (Client側) ✗

### PoCには適している

Logi POP MouseがBoot Mouse Reportを持っていれば、そのまま中継できる。
特殊Reportが必要になった時点でNCSへ戻る。

## Phase 0: 最小中継PoC

### 構成

```
Bluefruit.begin(1, 1);  // 1 Peripheral (PC) + 1 Central (Mouse)
```

### 確認項目

1. POP Mouseとpairできる
2. Mouse Reportを受信できる
3. 同じReportをPCへ送れる
4. PCで操作できる
5. 直結とのレイテンシ差を測れる

### 実装の概要

```cpp
BLEClientHidAdafruit inputHid;
BLEHidAdafruit outputHid;

void setup() {
    Bluefruit.begin(1, 1);

    inputHid.begin();
    outputHid.begin();

    inputHid.setMouseReportCallback([](hid_mouse_report_t* r) {
        outputHid.mouseReport(r);
    });

    // scan / connect / discover / pairing...
}
```

## Phase 1: 3入力化（成功した場合）

```
Bluefruit.begin(1, 3);  // 1 Peripheral (PC) + 3 Central
```

- Mouse A
- Mouse B
- Keyboard

## 今後の判断分岐

| 状況 | 次のアクション |
|------|-------------|
| 全機器がBoot Protocolで取れる | Bluefruitで継続、3入力化へ |
| 特殊Reportが必要な機器が出る | NCS公式Central HIDSベースへ戻る |
| レイテンシが問題になる | nRF DesktopのReport pipeline設計を参考にする |

## NCSへ戻る場合の教訓

NCS v3.4.0の公式Central HIDSサンプルの`prj.conf`にはPSA Crypto設定が一切書かれていない：

```text
CONFIG_BT=y
CONFIG_BT_CENTRAL=y
CONFIG_BT_SMP=y
CONFIG_BT_GATT_CLIENT=y
CONFIG_BT_GATT_DM=y
CONFIG_BT_HOGP=y
CONFIG_BT_SCAN=y
CONFIG_BT_PRIVACY=y
CONFIG_BT_SETTINGS=y
```

つまり個別PSA設定（`CONFIG_PSA_WANT_...`、`CONFIG_CC3XX...`、`CONFIG_OBERON...`）を
アプリ側で大量に指定するのは本来の使い方ではない。

NCS 3.4.0ではCrypto構成が大きく変更され、`CONFIG_PSA_CRYPTO`を使う方式へ統合された。
個別PSA設定を追加 → PSA構成が中途半端になる → RNGがNOT_SUPPORTED、という経路で迷い込んだ可能性が高い。

NCSへ戻る場合は：
1. 公式Central HIDSサンプルをそのまま使う
2. PSA Crypto設定は個別に指定しない
3. `CONFIG_BT_SMP`が必要なECCを自動選択する仕組みに任せる

## XIAO nRF52840 + Bluefruitの環境構築

### 要確認事項

- Adafruit Arduino CoreのXIAO nRF52840対応状況
- Bootloaderの確認（Adafruit nRF52 Bootloaderが既に焼かれているか）
- Arduino IDE / Arduino CLIでのビルド環境

### 参考リンク

- Adafruit nRF52 Bootloader supported boards: xiao_nrf52840_ble, xiao_nrf52840_ble_sense
- Bluefruit52Lib central_hid example
- BLEHidAdafruit source (Keyboard + Consumer + Mouse複合Descriptor)

---

## Phase 0 実施結果（2025-01）

### 環境構築完了

- Arduino CLI 1.5.2-rc.1
- Seeeduino:nrf52 1.1.13 (Adafruit nRF52 Arduino core + SoftDevice S140 7.3.0)
- Bluefruit52Lib (BSP同梱)
- UF2書き込みパイプライン確立 (uf2conv.py + family ID 0xADA52840)

環境構築の詳細は `docs/bluefruit-setup.md` を参照。

### Phase 0 結果

```
Logi POP mouse --BLE Central--> XIAO nRF52840 --BLE Peripheral--> PC
```

| 確認項目 | 結果 |
|---------|------|
| Logi POPマウスとペアリング | ✅ Secured |
| HIDサービスdiscover | ✅ |
| Boot Protocol Mode設定 | ✅ |
| マウスレポート受信 | ✅ x/y移動データを確認 |
| PCへBLE HID Mouseとしてアドバタイズ | ✅ |
| PCとペアリング | ✅ (端末位置調整で安定接続) |
| PC上でポインター移動 | ✅ (継続動作確認) |
| クリック・ホイール | ⚠️ btn値が変化せず、未確認 |

### 確認できたこと

- **PSA Crypto問題はBluefruitで完全に回避された。** SoftDevice S140がSMP/ECCを内部処理するため、NCSのPSA Crypto層を経由しない。
- **Central受信 → Peripheral送信の中継パスが動く。** `BLEClientHidAdafruit.getMouseReport()` → `BLEHidAdafruit.mouseReport()` でレポート転送が成功。
- **Boot Protocol Mouseの中継が成立する。** Logi POPマウスはBoot Mouse Reportを持っている。

### 残課題

1. **PC側ペアリング/ボンディングが不安定** — 「もう一度接続してください」エラー
   - 原因候補: 電波環境、ペアリングIO Cap設定、ボンディング設定
   - 対策候補: 端末位置調整（効果あり）、`Bluefruit.Security.setIOCaps()`、ボンディング永続化

2. **ラグが大きい** — ポインターは動くが遅延が目立つ
   - 原因候補: ポーリング間隔(5ms)、接続間隔、SoftDevice SRAM割り当て
   - 対策候補: `Bluefruit.Periph.setConnInterval()`、`Bluefruit.configPrphBandwidth()`

3. **クリック・ホイール未確認** — btn値が変化せず
   - 原因候補: Boot Protocolのbtnフィールドが更新されていない、ポーリングタイミング
   - 対策候補: callback版での確認、Report Protocolへの切り替え検討

4. **切断の繰り返し** — Central側（Logi POP）も`reason=0x13`で切断が繰り返される場合あり
   - 端末位置調整で改善

### 実装ファイル

- 中継スケッチ: `firmware/mouse_relay/mouse_relay.ino`
- Central HIDテスト（マウスレポートprint追加）: `firmware/bluefruit_central_hid/bluefruit_central_hid.ino`
- 最小動作確認: `firmware/bluefruit_min/bluefruit_min.ino`
- Bluefruit.begin確認: `firmware/bluefruit_step2/bluefruit_step2.ino`
- DTRテスト: `firmware/bluefruit_dtr_test/bluefruit_dtr_test.ino`
- Serialテスト: `firmware/bluefruit_serial_test/bluefruit_serial_test.ino`

### 次のステップ

1. PC側ペアリング安定化（Peripheral単体テストで切り分け）
2. ボタン・ホイール動作確認
3. ラグ測定・最適化
4. 3入力化（Phase 1）への準備
