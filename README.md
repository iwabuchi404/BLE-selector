# BLE-selector

既製の BLE キーボード・マウスが持つ「ペアリング先 3 台まで」という上限を、**デバイスを買い替えずに外す**ための BLE HID ルーター。

nRF52840 が BLE Central として複数の HID 入力デバイス（キーボード・マウス）に接続し、同時に BLE Peripheral として複数ホスト（PC / タブレット等）の Bond を保持。入力デバイスはルーター 1 台とだけペアリングすればよく、接続先ホストの切り替えはルーター側で行う。

```
BLE Keyboard ──┐
BLE Mouse A ───┤
BLE Mouse B ───┤      ┌──────────────┐
                ├───▶ │  BLE Router  │ ───▶ Active Host 1台
BLE Gamepad ────┘     │  (this repo) │      (PC1/PC2/Tablet/...)
                      └──────────────┘
                         ▲ Bond保存
```

## ハードウェア（現行: selector_unit）

| 部品 | 型番 |
|---|---|
| マイコン | Seeed Studio XIAO nRF52840（USB-C 給電） |
| 表示 | WeAct Studio 2.13" E-Ink（250x122、SPI。**実物は SSD1680 系**。`GxEPD2_213_BN` ドライバ） |
| 入力 | ロータリーエンコーダ（プッシュスイッチ付き）+ タクトスイッチ x2 |

### ピン割り当て（確定、変更不要）

| XIAO ピン | 機能 | 方向 |
|---|---|---|
| D0 | 左ボタン | 入力（INPUT_PULLUP、アクティブ Low） |
| D1 | 右ボタン | 同上 |
| D2 | エンコーダ SW（押し込み） | 同上 |
| D3 | E-Ink SCK | 出力（**非標準 SPI 位置**） |
| D4 | E-Ink DC | 出力 |
| D5 | E-Ink BUSY | 入力 |
| D6 | E-Ink RES | 出力 |
| D7 | E-Ink CS | 出力 |
| D8 | E-Ink MOSI | 出力（**非標準 SPI 位置**） |
| D9 | エンコーダ B相 | 入力 |
| D10 | エンコーダ A相 | 入力 |

注意点：

- SPI は標準ピン（SCK=D8/MOSI=D10）**ではなく** D3/D8 に配線済み。`SPI1.setPins()` で SPIM2 をリマップして使用（MISO は未接続）
- D4/D5（I2C）と D6/D7（UART）は E-Ink が占有するため I2C/UART は使用不可。デバッグは USB CDC
- エンコーダの回転方向が逆なら `PIN_ENC_A`/`PIN_ENC_B` の define を入れ替え

### 操作

| 操作 | 機能 |
|---|---|
| エンコーダ回転 | フォーカス / ペアリング候補の移動 |
| エンコーダ短押し | 選択確定 / ペアリング・解除実行 |
| エンコーダ長押し | デバイスペアリングモード ON/OFF |
| 左ボタン短押し | デバイスモード ⇔ PC モード切替 |
| 左ボタン長押し or 右ボタン短押し | PC ペアリングモード |

## ファームウェア構成

| パス | 内容 |
|---|---|
| `firmware/selector_unit/` | **現行ファーム**（v2 基板）。汎用 HOGP クライアント（`hogp.cpp`）で機種非依存に入力を処理 |
| `firmware/triple_relay/` | 初代プロトタイプ（XIAO nRF52840 Sense + IL3895 パネル）。機種別実装の名残あり |
| `firmware/epd_pin_test/` | 配線導通確認専用のミニファーム（ボタンでピン順送りトグル） |
| その他の `firmware/*` | 開発過程の PoC スケッチ群（段階的リスク潰しの記録） |

## ビルド & 書き込み

依存: [arduino-cli](https://arduino.github.io/arduino-cli/) + Seeed nRF52 コア + GxEPD2 / Adafruit nRFCrypto 等

```sh
# ビルド（XIAO nRF52840 非Sense）
arduino-cli compile -b Seeeduino:nrf52:xiaonRF52840 \
  --build-path build/selector_unit firmware/selector_unit

# UF2 変換（tools/uf2conv.py）
python tools/uf2conv.py build/selector_unit/selector_unit.ino.hex \
  -f 0xADA52840 -o build/selector_unit/selector_unit.ino.uf2
```

書き込み方法は 2 通り：

1. **UF2**: RESET ダブルタップ（または 1200bps タッチ）でブートローダに入り、MSC ドライブへ `.uf2` をコピー
2. **シリアル DFU**（UF2 ドライブが出ないときの確実な代替手段）:

   ```sh
   adafruit-nrfutil dfu serial -pkg build/selector_unit/selector_unit.ino.zip \
     -p COMxx -b 115200 --singlebank
   ```

   DFU zip は `adafruit-nrfutil dfu genpkg --dev-type 0x0052 --sd-req 0x0123 --application <hex>` で生成

## デバッグ

- `tools/serial_reconnect.py` — 自動再接続つきシリアルロガー（リセットを挟んでも追跡）
- ファームのシリアルコマンド: `b`=ブートローダ / `s`=統計 / `i`=ピン状態ダンプ / `e`=EPD強制更新 / `d`=BUSY診断 / `o <pin>`=任意ピントグル / `p`=PCペアリング 他

## ドキュメント

`docs/` に開発過程の設計メモ・フェーズレポート・調査記録あり：

- `design.md` — 全体構想（SSOT）
- `phase0-report.md` 〜 `phase2-generic-hogp-plan.md` — 段階的 PoC の計画と結果
- `thinkbook-pairing-analysis.md` — 機種固有のペアリング挙動の解析記録

## ステータス / 既知の注意点

- v2 基板（selector_unit）は E-Ink 表示・エンコーダ UI・BLE ペアリングが実機動作確認済み。マウスのモーション精度について計測・調整中
- 対象は **BLE HID のみ**。Bluetooth Classic HID は対象外
- 機種ごとのペアリングのクセ（レガシーペアリング限定・IRK 配布による再接続障害等）は個別に回避実装あり。詳細は `docs/` 参照
- これは個人の実験プロジェクトであり、動作は保証しません
