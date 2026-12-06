# Phase 2 計画：入力デバイスの汎用HOGP化

**開始日:** 2026-12-06
**対象FW:** `firmware/selector_unit/selector_unit.ino`（v2ハード）。`triple_relay`は旧ハード用として凍結
**ベースコミット:** `2d179ce`

## 背景（現状調査の結論）

- PCとのペアリング・接続は動作している
- 入力側は機種決め打ち実装：
  - ThinkBook：GATTハンドル固定（28/32/36/40/47, Map=51）
  - MT750S：handle 29固定＋12bitデコード
  - POP：`BLEClientHidAdafruit`のBoot Mouse
  - kind判定は広告名ベース。該当しない機器は中継されない
- 実測された不具合（logs/cap3.log）：
  1. POP：ペアリング成功後に`popHid.discover`失敗 → 中継されない
  2. MX Master 3S：ペアリング成功・HVX受信まで到達するが分類失敗で中継されない
  3. 無関係な周辺機器（ペイロード極小のconnectable広告）へ自動接続し、
     0x88/0x3E失敗を数秒おきに繰り返す → 本命機器のペアリングを阻害
  4. E-Inkに途中状態（ペアリング中/設定中/失敗）が出ず状態が分からない

## ゴール

特定機種ではなく、標準HOGP（HID over GATT）に従う機器をできるだけ多く中継する。
検証機：ThinkBook KB Pro（KB）、Rapoo MT750S（マウス）。追加でPOP / MX Master 3S / M720。

## ステップ

| Step | 内容 | 完了条件 |
|---|---|---|
| 0 | 本計画書の作成 | 本ファイル |
| 1 | 名前なし広告への自動接続を bond済み（identity一致 or IRKでRPA解決）／自分宛directed のみに制限 | 無関係機器への接続・0x88連発がログから消える |
| 2 | 汎用HOGPクライアント：リンク毎の非同期GATTステートマシン（全char列挙→ReportRef/CCCD→Report Map→CCCD有効化）、Report Mapパーサ、汎用デコーダ（マウス/キーボード/Consumer）、Boot Protocol fallback | MT750S・ThinkBookが中継される |
| 3 | 機種クセを例外表へ集約（ThinkBook: legacy+IRK非配布、MT750S: fresh後CCCD→再接続）。ペアリングはLESC→legacy→鍵なしのフォールバックに統一 | Step 2と同時確認 |
| 4 | E-Inkにスロット毎の状態表示（接続中/ペアリング中/設定中/動作中/失敗、受信マーク） | 実機で目視確認 |
| 5 | 旧kind別経路（KB固定ハンドル、MT750S専用、popHid、GP、probe）を削除 | ビルド＋回帰確認 |

## 設計メモ

- SoftDeviceのGATTC手続きは「接続ごとに1本」。リンク毎にステートマシンを持てば並行可能
  （旧実装の`gp_*`グローバル1本や`popHid`ライブラリ同期discoverの競合を解消）
- Report Mapのロングリード終了判定はATT MTU依存（`len < MTU-1`で終了）。旧実装の`len>=20`固定は誤り得る
- 出力（PC向け）形式は現状維持：マウスX/Y int8（累積器で分割送信）、KB 6KRO、Consumer 16bit
- 複数KBの同時押しは各リンクのキー状態を合成して送信。マウスボタンはリンク毎にORで合成

## 進捗ログ

- 2026-12-06 Step 0 完了（本ファイル作成）
- 2026-12-06 Step 1 実装：central bondのRAMキャッシュ（identity＋IRK）を追加し、名前なし広告の自動接続を
  bond済み（RPAは`Bluefruit.Security.resolveAddress`で解決）に限定。書込み後45秒、無関係機器への接続ゼロを確認。
  bond済み機器（ThinkBook/MT750S）の再接続確認はStep 2の実機テストでまとめて行う。
  書込み用に`tools/flash.py`（hex→uf2変換、'b'送信、UF2ドライブへコピー）を追加
- 2026-12-06 Step 2 実装：`hid_report.{h,cpp}`（Report Mapパーサ＋デコーダ、ホストテスト7件合格
  `tools/tests/test_hid_report.cpp`）、`hogp.{h,cpp}`（リンク毎の非同期HOGPステートマシン）を追加し、
  POPライブラリ/MT750S handle29/ThinkBook固定ハンドル/GP経路を削除（約1500行減）。
  **実機：ThinkBook KB Pro が汎用経路で動作**（HID svc 21-60、map 179B、KB+CONS、READY→入力中継OK）
- 2026-12-06 発見：v2基板でD0/D1/D2が短絡（どのボタンでも3本同時LOW）。エンコーダ押下で
  UIモード切替＋PCペアリング切替（=PC切断）が同時発火していた。暫定で`BTN_LINES_SHORTED=1`で左右ボタン無効化。
  **ハード修正後に0へ戻すこと**
- 2026-12-06 修正：候補リストから名前もHIDも無い機器を除外。HIDサービスの無い機器のbondは自動削除
  （誤って選んだ無名機器が再接続ループしたため）
- 未確認：MT750S（テスト中に広告を受信せず。ペアリングモードで再試行予定）
- 2026-12-06 D0/D1/D2短絡はハード修正済み（'q'短絡テストで3本独立を確認）。`BTN_LINES_SHORTED`暫定コードは削除。
  ボタン線短絡テスト用シリアルコマンド`q`を追加（1本ずつLOW出力→他線の追従を表示）
- 2026-12-06 **MT750S 動作確認**。原因2点を修正：(1) 自機IRK配布(kdist_own.id=1)で相手のresolving listに登録され、
  staticアドレスのCONNECT_INDが捨てられ再接続0x3E連発 → 全機器 kdist_own.id=0。(2) RAPOO専用「3秒無入力で再接続」quirkが
  動作中のマウスを切断していた → 削除。E-Inkパネルが途中で無反応化する事象あり（全画面更新139ms=未描画、USB再投入で復帰）。
  ハード接触不良疑い。「全画面更新<500msなら再init」保険は判断待ち
