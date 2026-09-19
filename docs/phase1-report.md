# Phase 1 報告：2入力マウス中継PoC（Bluefruit）

**日付:** 2026-09-04
**FW:** `firmware/dual_mouse_relay/dual_mouse_relay.ino`
**構成:** POP＋MT750S（Central×2）→ XIAO → PC（Peripheral×1）

## アーキテクチャ（ハイブリッド）

- POP：`BLEClientHidAdafruit`単一インスタンス（Boot Mouse、library callback）
- MT750S：raw HVX＋自前12bit decode（compat_mode_1、pair-first、AUTH_STATUS待ち、
  CCCD永続化＋fresh時再接続quirkはPhase 0.5資産を流用）
- 出力：共有single-slot accumulator → `mouseReport`（Phase 0.5確定方式）
- `Bluefruit.begin(1, 2)`、BANDWIDTH_NORMAL、Periph interval 6-12＋timeout 10s
- シリアルコマンド：`b`=UF2移行（GPREGRET）、`s`=状態、`x`=slot修復

## 結果

- 2 Central同時接続を達成（slot[0]=POP、slot[1]=MT750S、重複なし）
- MT750S→PC中継を確認（TX_OK増、TX_FAIL 1〜7%）
- POP単独の接続・受信は確認。修正後のPOP操作E2Eは再確認待ち
- PC bond永続化＋自動再接続を確認

## 判明した実装知見

1. **`Serial.flush()`は起動時厳禁**：ホスト未接続で永久ブロックし無音ハングになる。
   P1MIN/P1TWO/P1THREEの3段階bisectで特定。`delay(500)`のみ残す
2. **名前ベースkind解決が必須**：`popHid.discover＋mousePresent`プローブは
   MT750Sにも成立してしまう（Boot Mouse characteristicを持つため）。誤判定でhijackされる。
   ADV名（POP/RAPOO）を第一判定、probeはfallbackに格下げ
3. **ゴーストslot**：短時間の二重ADV→二重connect_callbackで同一handleが2slotに登録され、
   解放漏れで「2台目が繋がらない」になる。connect時重複排除＋切断時kindクリア＋`x`修復コマンドで対応
4. **スキャナ管理**：`Central.connect`でスキャン停止するため接続後に明示再開が必要。
   満杯時は停止（radio 50%消費の回避）。切断時は明示再開（`restartOnDisconnect`のみでは戻らない場合あり）
5. **directed広告対応**：bond済み機器の再接続は名前なしdirectedで来る。セッション内アドレス学習テーブルで解決
6. **library discoverは省略不可**：名前判定でも`popHid.discover`によるhandle解決なしに
   `enableMouse`は効かない（無音リンクになる）
7. **リモートUF2**：`b`コマンド（GPREGRET 0x57＋reset）がBluefruitでも動作。以後の書込はリモート運用

## 未解決・次作業

- [ ] 修正後のPOP操作E2E再確認（カーソル反映）
- [ ] 遅延・欠落の劣化カーブ測定（design.md 10.1の手法、1→2入力）
- [ ] ThinkBookを3台目入力に追加（keyboard_relay_v2資産の移植）
- [ ] 動的HOGP探索・handleキャッシュ（現状handle 29/30固定）
- [ ] directed再接続のkind解決の堅牢化（現状は学習テーブル＋probe）
- [ ] 診断用コードの整理（`x`、`s`、detailed logは維持）

---

# 品質改善（2026-09-17追記）

## 症状と原因

- キー入力の意図せぬリピート → release取りこぼし→PCが押下中と誤認→OS自動リピート
- 切断直前の入力リピート → 同上（リンク断でrelease未達）
- マウスのカクつき・低FPS感 → HVN輻輳による欠落＋遅延到達（stale backlogの一気吐き出し）

## 対策（`firmware/triple_relay/`）

1. **keyboard/consumer FIFO化**（depth 16/4）：連打時のtap欠落を解消。成功まで保持＋リトライ
2. **切断時リリース送信**：入力切断時に全リリース報告をPCへ即送（stuckキー解消）
3. **マウス送信失敗時の非減算**：欠落ゼロ（遅延と交換）
4. **同一レポート重複排除**：無線負荷削減
5. **マウス送信ペーシング14ms**：PCリンク律速（15ms）に合わせキュー溢れ抑制
6. **MT750S interval緩和要求**（20ms）：無線負荷軽減。受容可否は要確認
7. **スキャン3段階制御**：0リンク通常／1〜2リンク低デューティ（400/20ms）／満杯時停止
8. **directed誤接続ペナルティ**：他者宛てリンクの即死を60秒無視（ループ防止）
9. **計測分離**：TX_FAILをmouse/kbd/consumer別集計＋per-link interval表示

## 測定値

- PCリンク：15ms固定（7.5ms要求はWindowsが拒否、維持）
- POPリンク：7.5msで交渉される場合あり
- MT750S→PC：TX_FAIL 1〜7%（改善後）。体感20FPS相当まで改善
- キーボード：直接接続と遜色ないレベルに到達

## 残課題

- M720は両スタックとも未検証
- 3入力同時の劣化カーブ本測定
- 診断コード整理

---

# ハードニング（2026-09-19追記）

## 症状
- 2台目接続でXIAOごと応答停止（USB死、要ダブルリセット）
- アイドル放置で切断に見える

## 原因（Web調査含む確定分）
- `pair_complete`コールバック内の100ms event-pump＋同期GATTがada_callbackを塞ぐ
- `Central.connect()`不成立時にinitiatorが残留し無線を占有（Adafruit issue #789と同型）
- MT750S再接続時の重複`pair_complete(0x02, secured=1)`をfail-fastで殺していた
- 他者宛てdirected広告への接続ループ（DF系RPA）

## 対策（`firmware/triple_relay/`）
1. pair_completeは記録のみ、HOGP setupはloopへ委譲（`pending_setup`）
2. initiatorタイムアウト6秒（`sd_ble_gap_connect_cancel`＋スキャン再開）
3. secured済みリンクのfail-fast除外（0x02でもsetup継続）
4. 他者宛てdirectedのペナルティボックス（60秒無視）
5. kind解決・setupの共通関数化（`setup_link_by_kind`）

## 検証結果
- POP（7.5ms）＋MT750S（8.75ms）＋PC（15ms）の3リンク同時維持
- 両マウス同時ストリーミング、TX_FAIL=0で中継継続
- ハング再発なし。MT750S初回リンクの0x08（1回のみ、再接続で安定）は要観察
