# Phase 0.5: NCS Stack Evaluation Plan

## 背景

Phase 0.6のBluefruit調査により、以下が判明した:

- **新規ペアリング**: 60秒以上安定
- **既存bond再接続**: 暗号化成功後、必ず約2秒でsupervision timeout (reason=0x08)
- **暗号化タイミングテスト**: 即時/300ms遅延/SEC_REQUEST待ち、全て同じ結果
- **暗号化前は2.3秒以上リンク維持**: Link Layer通信は正常
- **暗号化後は2.2秒で切断**: 暗号化が境界
- **LTK fingerprint**: lesc=0 (Legacy Pairing), len=16

GPT分析: BluefruitのGeneric HOGP自作化は今後の汎用化で負荷が大きい。
NCS 3.4 LTSには `bt_hogp` / `bt_hids` / GATT Discovery Manager があり、
複数HID Peripheral対応の `central_hids` 公式サンプルが存在する。

## 目的

NCS 3.4の公式HOGP stackで手持ち機器が扱えるか検証する。
特に **ThinkBook KB Proのbond再接続問題がNCSでも再現するか** が最重要。

## 環境

- NCS v3.4.0 (インストール済み: `C:\ncs\v3.4.0`)
- Toolchain: `C:\ncs\toolchains\dcbdc366a1`
- Board: `xiao_ble/nrf52840/sense`
- Sample: `nrf/samples/bluetooth/central_hids`

## Phase構成

```
Phase 0     Bluefruit relay PoC              完了
Phase 0.5   NCS stack evaluation             ← 今ここ
Phase 1     NCS Router Core (3 inputs, 1 host)
Phase 2     Profile/host switching, bond persistence, device quirk layer
```

## Spike テスト計画

### Spike 1a: ThinkBook KB Pro Fresh Pair

**手順:**
1. `central_hids` サンプルを `xiao_ble/nrf52840/sense` 向けにビルド
2. XIAOへフラッシュ
3. ThinkBook KB Proをペアリングモードへ
4. 接続 → ペアリング → HOGP discovery → Report notification確認

**確認項目:**
- 接続成功
- ペアリング成功
- GATT discovery成功
- Report Protocol対応（Report ID 1/5/8/16）
- Notification受信

### Spike 1b: ThinkBook KB Pro Bond Reconnect ★最重要

**手順:**
1. Spike 1a完了後、XIAOをリセット
2. ThinkBookをスリープ解除またはペアリングモードへ
3. 既存bondで再接続されるか確認

**判定基準:**
- **成功 (GO)**: NCSのbond再接続が安定 → Bluefruit固有問題確定、NCSへ移行
- **失敗 (NO-GO)**: NCSでも同じ現象 → ThinkBook固有quirk、Snifferへ進む

### Spike 1c: Logi POP Mouse

**手順:**
1. POP MouseでFresh Pair + Bond Reconnect
2. 複数デバイス対応の確認

### Spike 2: 複数HID同時接続 (オプション)

**手順:**
1. `CONFIG_SAMPLE_BT_CENTRAL_HIDS_PERIPHERAL_COUNT=2` または3
2. ThinkBook + POP Mouseを同時接続

## ビルド手順

```powershell
# NCS toolchain環境取得
nrfutil sdk-manager toolchain env --ncs-version v3.4.0

# westビルド
west build -b xiao_ble/nrf52840/sense C:\ncs\v3.4.0\nrf\samples\bluetooth\central_hids

# フラッシュ (UF2またはnrfjprog)
west flash
```

## 注意事項

- Bluefruitの `BLECentral.cpp` の自動暗号化コメントアウトは **元に戻す**
- v2/v3ファームウェアは保持（参照用）
- このSpikeではPCへのrelayは作らない
- `central_hids` はDKボタン依存があるため、XIAOのボタン設定を確認する必要あり
