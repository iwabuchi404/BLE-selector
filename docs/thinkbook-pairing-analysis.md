# ThinkBookペアリング問題の分析記録

**日付:** 2026-09-19
**対象:** ThinkBook KB Pro ⇔ XIAO（Bluefruit triple_relay）

## 確定事実（ログ根拠あり）

- 9/01（v2）：新規ペアリング→HOGP→中継TX_OK=6。成功
- 9/17（triple正規品）：新規ペアリング→NKROデコード＋TX_OK=3〜4。成功
- 現在：`requestPairing()`が即時falseを返す。SEC_PARAMS／AUTH交換なし。無音→0x08切断
- マウス（POP／MT750S）は同一開始経路でペアリング成功する。開始機構自体は正常
- `c`（Central bondクリア）は「cleared」表示あり。効果の裏付けはなし

## 検証済み・棄却済み

| 仮説 | 結果 |
|---|---|
| IO条件（0x01/0x03） | 不変。棄却（NCS側の試験） |
| interval 50→30ms | 不変。棄却（NCS側の試験） |
| 接続後param update | 逆効果のため撤去 |
| FWリグレッション | マウスが同経路で成功するため不成立。失敗は要求開始前のfalse |
| WinOffset互換API | 存在するが3形態すべて使用不可。経路閉鎖 |

## 未決着事項

1. `requestPairing()` falseの直接原因（S140の`sd_ble_gap_authenticate`拒否理由の内訳不明。
   候補：他手続きとの衝突、peer駆動手続きとの競合。要コード確認または再現時の詳細ログ）
2. ThinkBook側bond状態（長押し操作の意味：広告開始のみか消去込みか不明。説明書未確認）
3. D9機種の正体（無名HID、常時広告、RSSI変動。directedでは0x85／0x3e）
4. DF系RPAループ（ペナルティで抑制中。 bonded/directed待機→0x85が定型）

## 注意：stale bond説の扱い

- 非対称stale bond（ThinkBookが旧bond保持＋こちら空）が衝突を起こす仮説は、
  ユーザー指摘によりキーボード側要因として採用しない
- 代替として要求開始前のfalse要因（S140状態・競合）を直接調査する

---

# bondゾンビの発見（2026-09-19追記）

## 経緯

- `bonded=1`が接続時に出続けるため`bond_print_list`相当の`l`コマンドを追加
- 結果：`23D16F6765FE : ThinkBook KB Pro`が残存。`c`全消去は効いていなかった
  （GPT指摘通り、消去結果の無確認が原因。接続中に開いていたファイルの削除失敗が濃厚）
- `bond_remove_key`直指定も初回はバイト順誤りで失敗。正順（ファイル名通り）で削除成功、`l`で空を確認

## 再発事象

- 削除確認後もbondが**復活**する（`l`で再表示）。新規ペアリング成功なしに復活するため、
  成功ペアリングによる再作成ではない
- 未確定要因：LittleFSの削除不徹底、別領域への保存、再起動時の復元など
- `k`コマンド（ThinkBook個別削除）は現行FWに実装済み

## ThinkBookリンクの現在形

- `requestPairing()` → 生err=8（INVALID_STATE）
- peer側からのSEC_PARAMS／SEC_INFOなし
- `CONN_SEC_UPDATE sec=12 keysize=16`は出る（暗号化は成立）
- その後GATT無応答→0x08。無音再接続モードでも自発通知なし
- 暗号化は成立するのにATT層が沈黙する。再接続では毎回この形

## 次の試験候補

1. `requestPairing()` false直前後のS140状態ダンプ（advertising／initiator／他リンク状態の記録）
2. 再現時のSEC_PARAMS_REQUEST有無の確認（peer駆動の有無）
3. ThinkBookペアリングモード直後・時間をおいた場合の比較（ウィンドウ要因）
4. 上記で解が出なければSniffer調達

## 追記（2026-09-19）：セレクター側競合の直接検証

- Seeeduino 1.1.13の`central_sec_count = 1`を確認。Central同時認証は1枠
- `requestPairing()`を自前化し`sd_ble_gap_authenticate()`の生戻り値を時刻・ハンドル付きで記録
  （NO_MEM／INVALID_STATE／TIMEOUTで原因切り分け）
- 同時認証の直列化ゲート（進行中は遅延）、SEC_PARAMS_REQUESTのログ出力を追加
- `pending_pair`単一スロット問題は再延期方式で回避（上書きロストなし）

## 解決（2026-09-20）：根本原因はidentity(IRK)配布

実機検証でbonded再接続が動作することを確認。根本原因と修正の内訳：

### 根本原因

1. **0x3E（接続確立失敗）の原因＝identity配布**：ペアリング時に
   `kdist_own.id=1`で我々のIRK+アドレスを配布していたため、ThinkBookは我々を
   resolving listに登録。再接続時のCONNECT_IND（staticアドレス）を解決失敗で
   落としていたと推定。`lesc=0`（ThinkBook）時に`kdist_own.id=0`へ変更し、
   fresh pair後のoff/on再接続が成功（2回連続確認、キー中継も正常）
2. **err=8は症状でなく副作用**：bondファイル存在時、`BLE_GAP_EVT_CONNECTED`で
   ライブラリが`sd_ble_gap_encrypt`を自動発火。後続の`authenticate`はINVALID_STATEを返す
3. **do_setupゲートのリグレッション**：bonded再接続では`AUTH_STATUS`が来ないため
   pair-complete待機で沈黙→peerタイムアウト。`conn->bonded()`なら広告経路を問わず
   自動暗号化を待機するよう修正し、secured時に即setup実行へ復帰

### 補助修正

- 無名HID広告のbond照合（`bond_lookup_name`でファイル名→機種名を逆引き）＋負キャッシュ
- 同一peerへの重複接続防止（`addr_busy`）と0x3Eバックオフ（undirected 5s / directed 60s）
- 接続直後のスキャン再開を800ms遅延（新規リンクのアンカー確立を優先）
- 「directed」と判定していた広告は実際は`type.directed=0`の空undirected広告だった
  （len<=2ヒューリスティックの誤判定。診断ログ`dir=`で判明）

### bond「復活」の真相

LittleFS削除不徹底ではなく、削除後の再接続でfresh pairingが成功してファイルが
再作成されていただけ（`AUTH_STATUS 0x00`→`bond_save_keys`の正常経路）。
ThinkBookはペアリング毎にrandom staticアドレスを更新するようで、bondファイルが
複数identity分累積する（6件確認）。

### 残件

- POP/MT750Sの回帰確認（kdist変更はlesc=0のみに限定済み）
- ch1（PC直結）とのチャンネル切替運用の確認
- PC側bond（Peripheral側）の確認
