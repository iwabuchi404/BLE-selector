HID / Audio Matrix Router 構想メモ

現在の方向性（2026-08-25 改訂）
最優先は、既製のBLEキーボード・マウスが持つペアリング先台数の上限を外す、電池式・完全無線のBLE HID Router。nRF52840を使い、複数BLE HID入力を受け、複数ホストのBondを保持しながらActive Host 1台へ中継する。
Linux版は後続の高機能ラインとして、有線給電、高UX、USB HID、将来のAudio Matrixを担う。Bluetooth Classicは両系統とも対象外とする。

0. このドキュメントの目的

0.1 目的の一文（SSOT）

既製の BLE 入力デバイスが持つ「ペアリング先3台」という上限を、デバイスを買い替えずに外す。

現状、キーボードは3台までのペアリング上限がある。

マウスは3台ペアリング可能なものを2台運用して上限を回避している。

本装置をBLE HIDの中継点にすることで、入力デバイス側のペアリング先数ではなく、本装置が保持できるホスト数まで接続先を増やす。

複数入力が同時に同じホストへ移る「一括切替」は副次的な利益であり、主目的ではない。

最終的にはキーボード自作と本装置の両方を作る前提は維持する。ただし、技術的な未知を先に潰せるRouterから着手する。

0.2 この文書で扱う範囲

電池式・完全無線のBLE HID Router。

後続のLinux高機能版。

将来のAudio Matrix構想。

最初のPoCで確認する技術リスクと、開発順序。

1. 基本コンセプト

初期実装では、Many-to-Manyの自由なRouting Matrixを作らない。

基本モデルは以下とする。

BLE Keyboard ──┐
BLE Mouse A ────┤
BLE Mouse B ────┤
                ▼
          ┌─────────────┐
          │ BLE Router  │
          │             │
          │ Profile     │
          │ = Input Set │
          │ × Host      │
          └──────┬──────┘
                 │
          Active Host 1台

Bond保存:
PC1 / PC2 / PC3 / Tablet / Phone / ...

1.1 初期Routingモデル

初期段階では、次の単純なモデルとする。

Profile = 入力セット × Active Host 1台

例:

Profile: Main PC
- Keyboard
- Mouse A
- Mouse B
→ PC1

Profile: Tablet
- Keyboard
- Mouse A
→ Tablet

これにより、UI上はMatrix的に入力セットと接続先を管理できる一方、Bluetooth出力リンクは常に1台に限定できる。

1.2 将来拡張

Many-to-Many Routing、複数Active Host、Broadcastは当面スコープ外とする。

内部設計で完全に不可能にする必要はないが、初期PoCの要件やデータモデルを複雑化させない。

2. 現時点の要件

項目

完全無線版

高機能版

主目的

BLE入力機器のペアリング先上限を外す

高UXな据え置きRouter / 将来Audio

本体

nRF52840中心

Linux SBC

給電

電池 / 充電池

USB-C等の有線給電

HID入力

BLE HID × 最大3台を初期目標

BLE HID / USB HID

HID出力

複数Bond保持、Active Host 1台

USB HID Gadget中心。無線が必要な場合のみBLE HOGP

Classic Bluetooth

対象外

対象外

Routing

入力セット × Active Host

Profile中心。必要なら後から拡張

UI

物理ボタン + 小型表示、外部設定UI

画面・タッチ・Web UI等

Audio

対象外

将来候補。まずUSB Audio入力 → 有線DAC出力

3. 複数Bluetooth通信は可能か

BLEでは、1個のBluetooth Radioが複数Connectionを時分割で維持できる。

物理的に複数通信を同時送受信しているわけではなく、各Connectionのイベントを時間方向に配置して処理する。

時間 →
Keyboard ──■────────■────────■────
Mouse A  ─────■────────■────────■─
Mouse B  ───────■────────■────────
Host     ─────────■────────■──────

            1個のRadioで時分割

HIDは帯域自体は小さいため複数リンクの維持は可能だが、リンク数が増えるほどConnection IntervalとRadio schedulingの制約が厳しくなる。

3.1 初期ターゲット

想定する入力は3台。

Keyboard × 1
Mouse    × 2

出力はActive Host 1台。

したがって最大リンク数は、

入力3 + 出力1 = 4 links

を初期上限とする。

3.2 リンク数とConnection Interval

1個のBluetooth Radioは複数Connection Eventを時分割で処理するため、概念的には以下が制約になる。

同時リンク数 × Connection Interval

入力4 + 出力1 = 5リンクをすべて7.5ms級で維持するのは、スケジューリング余裕が小さくなるため初期目標から外す。

入力3 + 出力1 = 4リンクであれば、5リンクより余裕を確保しやすい。

Keyboardより高頻度にイベントが発生するMouseを基準に設計・評価する。

実際の成立性はController / Stack / Connection parameter / Packet length等にも依存するため、PoCで実測する。

4. Bluetooth Classic と BLE

Bluetoothには大きくClassic（BR/EDR）とBluetooth Low Energy（BLE）がある。



Bluetooth Classic

Bluetooth Low Energy

別名

BR/EDR

BLE / Bluetooth LE

主な性格

従来型、連続通信にも利用

低消費電力、小さな断続通信に適する

HID

HIDP

HOGP（HID over GATT）

nRF52840

非対応

対応

今回の対象

対象外

対象

Bluetoothのバージョン番号とClassic / BLEの区別は別軸である。Bluetooth 5.x対応機器でも、実際にどちらを使用しているかは製品によって異なる。

4.1 本プロジェクトでの判断

完全無線版、Linux版ともBluetooth Classicは対象外とする。

手持ちの入力機器はほぼBLEであると見込んでいる。

Classic専用機器が見つかった場合、その機器は原則として本Routerでは対応せず、対象機器を諦める。

Classic対応のためだけにESP32等の追加Radioを搭載することはしない。

5. 完全無線版: BLE HID Router

BLE Keyboard ──┐
BLE Mouse A ────┤
BLE Mouse B ────┤
                ▼
        ┌────────────────┐
        │ nRF52840       │
        │                │
        │ HOGP Central   │
        │ Minimal Relay  │
        │ Profile        │
        │ HOGP Peripheral│
        └───────┬────────┘
                │ BLE
                ▼
          Active Host 1台

Bond保存:
PC1 / PC2 / PC3 / Tablet / Phone / ...

5.1 電池版で優先する設計

BLE HIDのみに限定する。

入力は最大3台を初期目標とする。

出力先は多数のBondを保存できるようにする。

実通信する出力先はActive Host 1台のみ。

ホストを切り替える際は、現在のHostを切断して次のBond済みHostへ接続する。

UI上のProfileは「入力セット × Host」として保存する。

本体にLinuxは載せない。

設定はUSBまたはBLE経由の外部UIを候補とする。

5.2 想定UI

最初は最小限でよい。

Host切替ボタン。

Profile切替。

接続状態LED。

必要になれば以下を追加する。

ロータリーエンコーダ。

小型LCD / Memory LCD / E Ink。

USB接続のWeb設定UI。

BLE設定アプリ。

電池寿命を優先するため、表示は常時点灯させず、操作時のみ表示する方式を優先する。

6. 高機能版: Linux HID Router

Linux版は、完全無線版より後に着手する。

目的は電池寿命ではなく、高機能・高UX・有線I/O・将来のAudio Matrixである。

BLE HID ──────┐
USB HID ──────┤
              ▼
       ┌──────────────────┐
       │ Linux SBC        │
       │ BlueZ            │
       │ evdev / hidraw   │
       │ Routing Core     │
       │ Rich UI          │
       └───────┬──────────┘
               │
        ┌──────┴────────┐
        ▼               ▼
USB HID Gadget      BLE HOGP
有線Host            無線必須Host

6.1 入力側

LinuxはBluetooth HIDを受ける側では扱いやすい。

想定入力:

BLE HID。

USB HID。

Bluetooth Classicは技術的にLinuxで扱える場合があるが、本プロジェクトのスコープからは外す。

6.2 出力側

LinuxからBluetooth HID Deviceとして安定して振る舞わせることは、入力側より複雑である。

そのため出力は非対称にする。

有線接続できるHost → USB HID Gadget。

無線が必要なHost → BLE HOGP。

Classic HID出力 → 実装しない。

Linux版でも、Bluetoothで何でも吸収して何でもBluetoothで送り返す構成は目標にしない。

6.3 Linux版の価値

画面・タッチUI・Web UI。

デバイス名、接続状態、Profileの視覚化。

ログとデバッグ。

USB HID Gadget。

将来のAudio Matrix。

ソフトウェアアップデートや設定管理。

7. 将来拡張: Audio Matrix

AudioはHIDとは別に、Linux版で検討する。

ただし初期案のようにBluetooth Audioを出力の中心にはしない。

7.1 現実的な初期構成

PC1 USB Audio ───┐
PC2 USB Audio ───┤
PC3 USB Audio ───┤
                 ▼
          ┌──────────────┐
          │ Linux SBC    │
          │ PipeWire     │
          │ Mix / Route  │
          │ Resampling   │
          └──────┬───────┘
                 │
                 ▼
             有線DAC
                 │
                 ▼
          Headphone / Amp

基本方針:

複数 USB Audio入力
→ PipeWireでMix / Route / Resample
→ 有線DAC出力

7.2 USB Audio Gadgetの注意点

複数PCをUSB Audio Gadgetとして受ける場合、各Hostと本体側のAudio clockは独立する。

そのため長時間Mixするとclock driftが発生し得る。複数Host Audioを同時に扱うなら、常時リサンプリングやclock補正を前提に設計する。

7.3 Bluetooth Audio出力を当面使わない理由

A2DP出力は一般に大きなbuffering / codec latencyを持つため、ゲームなど低遅延用途には適さない。

したがって、以前想定した

ゲームPCの音 + 通話PCの音
→ Bluetooth Headphone

をAudio Matrixの初期目標にはしない。

まずは有線DAC出力を使用する。

Bluetooth Audioは別途検討対象とし、既存の「Bluetooth audio switcher（ESP32 + CSR8675）」構想へ寄せる可能性も残す。

7.4 Audio Matrixで当面狙う例

PC1とPC2のUSB AudioをMixして有線ヘッドホンへ出す。

PCごとの音量を独立調整する。

Profileで音声入力セットを切り替える。

必要ならUSB Micの分配を後から検討する。

8. 共通アーキテクチャ

初期HID版ではNormalize層を大きく作らない。

Device Discovery
      ↓
Input Adapter
      ↓
Minimal HID Relay
      ↓
Profile / Active Host
      ↓
Output Adapter

Wireless版:

BLE HOGP Central
→ Minimal HID Relay
→ BLE HOGP Peripheral

Linux版:

BLE / USB Input
→ Routing Core
→ USB HID Gadget / BLE HOGP

Audio版:

USB Audio
→ PipeWire
→ Mix / Resample / Route
→ Wired DAC

8.1 共通化する概念

概念

役割

Device

入力・出力デバイスを識別する

Capability

Keyboard / Mouse / Consumer Control等

Input Set

そのProfileで使用する入力機器群

Host

接続先PC / Tablet / Phone等

Profile

Input Set × Active Host のプリセット

Backend / Adapter

BLE、USB、PipeWire等の実装差を吸収する

Many-to-ManyのMatrix自体は当面の共通モデルに含めない。

8.2 Normalize層の最小化

出力側を複合HID Deviceとして固定定義する。

想定Collection:

Keyboard。

Mouse。

Consumer Control。

入力Reportは、対応するCollectionへ可能な限り単純に中継する。

初期PoCでは汎用HID変換エンジンを作らない。

後回しにする境界ケース

複数キーボードの同時押しをどう合成するか。

マウス2台が同時に動いた場合の扱い。

Report Descriptorの動的パースによる汎用HID透過。

Gamepad等の追加Capability。

9. 開発ロードマップ

RouterのPhase 1〜2を最優先する。

理由は、Router PoCの結果がキーボード自作側の判断にも影響する一方、キーボードを先に作ってもRouterの成立性について新しい情報が得られないため。

Phase 1 - Central / Peripheral単体確認 + 1入力中継

nRF Connect SDKのCentral HIDSサンプルを単体で焼く。

手持ちのBLE Keyboard / Mouseが接続できるか確認する。

Peripheral HIDSサンプルを単体で焼き、PC側からHIDとして認識できることを確認する。

Central + Peripheralを同居させる。

最初はMouse 1台をPC 1台へ中継する。

同じMouseをPCへ直結した場合と中継した場合の差分を測る。

Mouseを最初の中継対象にするのは、Keyboardより高頻度でイベントが発生し、遅延や欠落の問題が先に現れやすいため。

Phase 2 - 3入力 + 1出力

入力を最終想定の3台へ増やす。

Keyboard × 1
Mouse A  × 1
Mouse B  × 1
Active Host × 1

合計4 links

確認すること:

3 links → 4 linksへ増やしたときのレイテンシ変化。

HID Reportの到着間隔。

Mouseイベントの欠落。

Connection維持の安定性。

RAM使用量。

平均消費電力。

この段階でRouter方式を継続するか判断する。

Phase 3 - 複数Host Bond / Profile / 電池化

多数のHost Bond保存。

Active Host切替。

Input Set × Active Host Profile。

再接続時間の評価。

物理ボタン。

電池・電源回路。

実使用での電池寿命評価。

Phase 4 - 完全無線版UI / 設定

必要性を見て追加する。

小型表示。

USB設定UI。

BLE設定アプリ。

ケース。

Firmware update。

Phase 5 - Linux高機能版

Wireless Routerが成立した後に着手する。

Linux SBC上のHID Router Core。

BlueZ BLE Input。

evdev / hidraw。

USB HID Gadget Output。

無線必須Host向けBLE HOGP Output。

Rich UI / Web UI。

Many-to-Manyや複数Active Hostは、この段階でも必要性を再評価してから実装する。

Phase 6 - Audio Matrix

Audioを本構想へ含めると判断した場合に着手する。

USB Audio入力。

PipeWire Routing。

複数SourceのMix。

Clock drift対策とResampling。

有線DAC出力。

Bluetooth Audio出力は初期スコープに含めない。

10. 最初に検証すべきリスク

リスク

PoCで確認すること

判断への影響

手持ちHIDの接続可否

Central HIDSでKeyboard / Mouseが正常接続できるか

接続不可機器があれば構想全体へ直接影響

nRF52840の複数HID接続

1→3入力、合計2→4 links時の安定性、RAM、接続維持

1チップ継続可否

中継レイテンシ

同一Mouseの直結時との差分。HID Report到着間隔とイベント欠落を記録し、リンク数1→4で劣化カーブを取る

Connection Interval / リンク数 / Router成立可否

消費電力

待機、Mouse操作中、4 links維持時、Host切替時の平均電流

電池容量・実用性

HID Report差異

Keyboard / Mouse / Consumer Controlが最小Relayで扱えるか

Normalize層の必要範囲

Host再接続

PC / Tablet / Phone間の切替時間

1 Active Host方式のUX

Linux HID Output

USB Gadgetを中心に据え、BLE HOGP Outputが必要なHostのみで成立するか

Linux版I/O構成

USB Audio clock drift

複数Host Audioの長時間Mixで必要な補正量

Audio Matrix設計

10.1 中継レイテンシの評価方法

絶対レイテンシのみでは判断しない。

基準は常に同一デバイスを同一PCへ直結した場合とする。

Baseline:
Mouse → PC

Test:
Mouse → Router → PC

比較する項目:

HID Report到着間隔。

平均差分。

P95 / P99等の揺らぎ。

Event欠落。

Cursor挙動の乱れ。

Link数増加に対する劣化。

測定は概ね以下の順で増やす。

1 input + 1 output
        ↓
2 inputs + 1 output
        ↓
3 inputs + 1 output

最大4 linksで実用性を判断する。

11. 現時点での決定事項

SSOTは「既製BLE入力デバイスのペアリング先3台上限を外す」。

一括切替は副次的な利益であり、主目的ではない。

Routerをキーボード自作より先に検証する。

完全無線版はnRF52840を中心とする。

Bluetooth Classicは完全無線版・Linux版とも対象外。

初期入力はKeyboard 1 + Mouse 2の3台。

初期最大リンク数は入力3 + 出力1の4 links。

出力HostはBondを多数保存できるようにするが、Active接続は1台。

Routingは当面 Profile = Input Set × Active Host に単純化する。

Many-to-Many / Broadcast / 複数Active Hostは当面スコープ外。

Normalize層は最小化し、汎用HID Descriptor変換は後回し。

Linux版は有線給電・高UX・USB I/O・将来Audioを担う。

Linux版HID出力はUSB Gadgetを基本とし、無線が必要なHostのみBLE HOGPを使う。

Classic HID出力は実装しない。

Audio Matrixを実装する場合、まず複数USB Audio入力 → PipeWire → 有線DAC出力とする。

Bluetooth Audio出力は当面スコープ外。

次の実作業

nRF Connect SDKのCentral HIDS / Peripheral HIDSサンプルをそれぞれ単体で焼き、動作確認する。手持ちのKeyboard / MouseがCentral側に接続できるかを最優先で確認する。

Central / Peripheralを同居させ、Mouse 1台の中継を実装する。同じMouseをPCへ直結した場合との差分を測定する。

リンクを増やし、最終的に入力3 + 出力1 = 4 linksで劣化カーブを取る。

12. 改訂ノート（2026-08-25）

本章は、0〜11章を現在の方針へ改訂した際の判断記録である。本文には変更内容を反映済み。

12.1 変更点サマリ

対象

変更

目的（0章）

「複数入力の一括切替」は目的ではない。目的は接続先ホスト数の上限を外すことに確定

Routing（1章・8章）

Many-to-Manyを当面スコープ外。Profile = 入力セット × Active Host 1台 に単純化

Bluetooth Classic（4章・11章）

両系統とも対象外に確定

想定入力数（3章・Phase 2）

4 → 3（Keyboard 1 + Mouse 2）。最大リンク数は4

開発順序（9章）

Phase 1〜2を最優先。Linux版は後

Normalize（8章）

最小実装へ縮小

Audio（7章）

出力側の無線を当面放棄し、有線DACを基本とする

12.2 Router先行の根拠

技術的な優劣ではなく、得られる情報の非対称性による。

RouterのPoCは購入済みのnRF52840ボード1枚のFirmwareだけで核心を検証でき、その結果がKeyboard側の判断も同時に決める。

Routerが成立した場合

既製Keyboard / Mouseの接続先台数上限が消える。

Keyboard自作の動機から「接続台数」が抜ける。

Keyboard自作は配列・ロープロファイル等を目的とした独立プロジェクトになる。

接続先Profile数についてはZMK等の既存基盤で足りる。

Routerが成立しない場合

Keyboard自作がKeyboard側の接続先上限を外す唯一の解になる。

Mouse側の問題は別途解決策が必要になる。

Keyboardを先に作る場合の問題

PCB、Case、Assemblyの工数が先に発生する。

Mouseの接続先上限は残る。

ZMKのProfile数拡張自体は技術的な未知が少なく、新しい情報がほとんど得られない。

このためRouter PoCを先行する。

12.3 未確定事項

手持ち機器にClassic専用HIDが存在するかは未把握。存在しても原則対応しない。

Mouse 2台の現在の具体的なHost割り当てと、最終的に必要なHost数。

Audioを本構想へ統合するか、既存のBluetooth audio switcher（ESP32 + CSR8675）側へ寄せるか。

