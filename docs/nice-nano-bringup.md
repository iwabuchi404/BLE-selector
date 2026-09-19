# nice!nano 移行・USB-COM復活の記録

**日付:** 2026-09-03
**対象:** `firmware/ncs_central_hids_spike/` → `promicro_nrf52840/nrf52840/uf2` (nice!nano)
**状態:** 双方向COMシェル確立、リモートUF2移行（`b`）動作中

## 背景・目的

開発効率のため、COMからコマンド一発でブートローダ（UF2書込モード）へ移行できる環境が必要。
手動ダブルリセットとの差は数倍〜十数倍。

## XIAOでの経緯（要約）

1. `b`コマンド実装（GPREGRET直書き→nrfx HAL化、`NVIC_SystemReset`→`sys_reboot`、
   `CONFIG_REBOOT=y`、`v`コマンド追加）→ ビルド成功 → 書込後にリセットループ
2. 旧ビルドに戻してもループ継続 → 修正が原因ではないと確定
3. 原因切り分け（LED点滅ステージ1〜8 + 一要素ずつ無効化）：
   - BTコールバック内の`k_sleep(5s)`をworkqueue委譲＋起動時スキャン停止に修正
   - クラッシュは`bt_enable`完了後約2秒 → `console_getchar`受信経路が犯人と確定
   - 受信スレッド無効化で安定（待機0.20A）。送信（printk-console）は無害だが無音
4. 結論：XIAO + NCS 3.4.0 usbd_nextはデータ相が壊れている（受信で落ちる・送信届かない）。
   Bluefruitスタックでは正常なので物理層ではなくソフト要因。ボード定義側の問題と判断。

## nice!nanoへの移行

- NCS公式ボード定義 `promicro_nrf52840/nrf52840/uf2` を使用
  （Adafruit nRF52 Bootloader前提、`BUILD_OUTPUT_UF2=y`、CDC ACMデフォルト有効）
- 実機ブートローダ確認：UF2 0.6.0 / nice!nano / S140 6.1.1
- リセットボタンなし → RST—GNDダブルタップでUF2モード。タクトスイッチ増設予定
- 公式`cdc_acm`サンプルで送受信正常を確認（エコー成功）
  - 注意：COM番号ゴースト（使用済みCOMが残る）に惑わされないこと。エコー応答で判定する

## spikeの移植とシェル確立

- `DT_ALIAS(led1)`→`led0`（promicro定義に合わせる）
- `console_getchar`撤去 → IRQ駆動シェル（`uart_fifo_read`＋workqueueでコマンド実行）
- `printk`→自前`shell_printf`（リングバッファ＋`uart_fifo_fill`）に付け替え
- DCD/DSR=1設定、ハンドラ内直接エコー（TX生死確認用、後に維持）
- ハマりどころ（対策済み）：
  - `uart_irq_tx_enable`だけでは転送開始しない。初回は`fifo_fill`キックが必要
  - `uart_line_ctrl_get(DTR)`は常時0を返す環境あり。DTRゲートを付けると全出力が破棄される
  - 受信があるとflushされるため、無操作時はログが遅延して見える（backlog）
- `b`コマンドでリモートUF2移行が複数回成功。以後の書込はリモート運用

## 現在の動作状態（2026-09-03時点）

- 起動ログ・heartbeat・コマンド応答（b/s/r/i/v/h）すべて疎通
- `settings_load`有効化済み（ハングなし）
- `r`でスキャン開始確認。70秒監視で広告ゼロ → ペアリングモード機器での検証待ち
- 起動時スキャン停止中（周辺HIDへの自動接続ループ防止）

## ドライバ知見（usbd_next / cdc_acm）

- `fifo_fill`はリング投入のみ。送信実働はirq_cb post-check経由のtx_fifo_work
- `tx_enable`はirq_cb_workを投げるだけで転送開始しない。初回fillキック必須
- echoはハンドラ内直接fillが最確実
- DTRのline_ctrlポーリングは信用しない（DTRセマフォはサンプル方式参照）

## 残課題（2026-09-03時点）

1. ペアリングモード機器での検出→接続→ペアリング（GO/NO-GO本試験）
2. ThinkBook既存bond問題のnice!nanoでの再現確認
3. backlog flush挙動の改善（必要ならTXポンプ用タイマ追加）
4. XIAO用ファームの扱い（当面nice!nanoに一本化）
5. 診断用LED点滅・heartbeat等の一時コードの整理（Phase完了時）

---

# NCS評価結果（2026-09-04追記）

## 前提

- ボード：nice!nano（Pro Micro nRF52840、Adafruit UF2 0.6.0）
- ターゲット：`promicro_nrf52840/nrf52840/uf2`
- FW：`firmware/ncs_central_hids_spike/`（公式central_hidsベース＋IRQシェル等）
- リモートUF2（`b`コマンド）で開発ループ確立済み

## 機器別結果

| 機器 | 接続 | ペアリング | bond再接続 | HOGP/通知 | 備考 |
|---|---|---|---|---|---|
| POPマウス | ✅ | ✅ LESC成功 | ✅ 自動再暗号化 | ✅ id2/17購読・受信 | io 0x01/0x03どちらも成功 |
| ThinkBook KB Pro | ✅ | ❌ 要求無応答→err9→0x3e | — | — | io/interval/update変更で不変 |
| MT750S | ✅ | ❌ 同上 | — | — | 同上 |

## 解決した設定問題

- `CONFIG_BT_MAX_PAIRED`既定1 → ENOMEM枯渇（`bt_keys_get_addr failed`）。10に拡張＋`OVERWRITE_OLDEST`で解決
- `PERIPHERAL_COUNT`上限2（サンプル仕様）。`BT_MAX_CONN`も連動。Phase 1の3入力には別途対応が必要
- authコールバック未登録でNoInputNoOutput（io=0x03）にできる。POPは両方で成功

## ThinkBook/MT750S失敗の切り分け履歴

1. io 0x01→0x03：不変（IO条件説棄却）
2. interval 50ms→30ms固定：不変（interval説棄却）
3. 接続後param update追加：逆に悪化（1秒未満で切断）。撤去
4. 共通点：失敗2台は既知のLL脆弱な旧コントローラ、成功1台は標準品
5. sdcのWinOffset互換API（`hci_vs_sdc_compat_mode_window_offset_set`）を試験：
   - API自体は存在する（`nrf/include/bluetooth/hci_vs_sdc.h`、既定無効、Central発呼時に作用）
   - 起動直後（bt_enable直後）の呼び出し → リセットループを観測（reset reason／fault内容は未取得）
   - `w`コマンド（system workqueue）からの呼び出し → 同期HCI呼び出しから復帰せず、
     同じworkqueueに依存するCDC TXも停止。Bluetooth/CPU全体の停止・faultは未確定
   - API戻り値は未観測、MT750S陽性対照は未実施。現行の呼び出し方法では安全に評価できず。
     詳細は下記「WinOffset試験記録」

## WinOffset試験記録（2026-09-04追記）

- sdcのWinOffset互換APIが存在することを確認（当初「互換ノブなし」とした記述は訂正）
- `CONFIG_BT_HCI_VS=y`、`CONFIG_BT_LL_SOFTDEVICE=y`、`hci_vs_sdc.c`ビルド済みを確認の上で実装
- 結果：
  - 起動直後（bt_enable直後）の呼び出し → リセットループを観測（reset reason未取得）
  - system workqueue（`w`コマンド）からの呼び出し → 同期HCI呼び出しから復帰せずCDCも停止
  - 専用スレッドからの呼び出し → 送信後にUSB malfunction（デバイス応答停止）
  - 3形態すべてでAPI戻り値の観測に至らず。MT750S陽性対照は未実施
- NCS継続の最終施策として実施したが不成立。これをもってNCS経路を閉じ、
  Bluefruit Phase 1へ移行する（時間制約とBluefruit側の単体実績に基づく実務判断）

## 結論

- POPでNCSの基本経路は正常と確認。ThinkBook/MT750Sでは、旧Peripheralのquirkと
  NCS SDCの相互運用性の組み合わせで失敗している可能性が高い
  （Bluefruitでは同機器が動作するため、相手側単独の問題とは断定しない）
- Bluefruitは3機種すべて単体中継に成功済みのため、Router本体はBluefruit Phase 1へ戻すことを推奨
- NCS知見（IRQシェル、鍵プール、リモートUF2）は保持

## 未解決・次候補

- ThinkBookの3ch登録状況とbond整理（ユーザー確認待ち）
- M720は両スタックとも未検証
- スニファ（nRF52840 DK等）があればLL層の確定診断が可能
