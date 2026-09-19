# PSA Crypto ECC 鍵生成問題の調査記録

## 概要

nRF52840 (Seeed XIAO BLE Sense) でBLE SMP LE Secure Connectionsペアリングに必要なECC P-256鍵生成が失敗する問題の調査記録。

NCS v3.4.0 / Zephyr v4.4.0環境で、`psa_generate_key()`がエラーを返し、ECC公開鍵が生成できない。

> **2026-01: 方針転換 — PSA調査は停止、Bluefruitへ移行**
>
> この調査は原因切り分けとしては正しかったが、PoC作成としては深すぎた。
> PSA Cryptoの内部実装やリンク順序は本来Bluetoothスタック側が面倒を見る領域。
>
> **Bluefruit (Adafruit nRF52 Arduino + SoftDevice S140)** に切り替えて、
> PSA Crypto層を丸ごとバイパスする。
>
> 詳細は [docs/poc-bluefruit-plan.md](poc-bluefruit-plan.md) を参照。

---

## 症状

### ペアリングの挙動

Logi POPマウスとのペアリング時：

```
SMP: Pairing Request sent (io=0x03 auth=0x09 key=16)
SMP: Pairing Response received (io=0x03 auth=0x09 key=16)
SMP: rsp OK local_dist=0x00 remote_dist=0x03
SMP: sc_public_key not ready, deferring (PKEY_SEND)
SMP: smp_timeout ...
```

- Pairing Request/Responseの交換は成功
- LE Secure Connectionsの公開鍵交換ステップで失敗
- ローカルのECC公開鍵が生成されていないためタイムアウト

### ECC鍵生成エラー

```
ECC: key type=0x7112 bits=256 usage=0x00004001 alg=0x09020000
ECC: psa_generate_key FAILED status=-147
```

- 鍵属性は全て正しい（SECP_R1 / 256bit / EXPORT|DERIVE / ECDH）
- `status=-147` = `PSA_ERROR_NOT_SUPPORTED`

---

## 調査過程

### Phase 1: CC3XX vs Oberonドライバ切り替え

| 設定 | 結果 | 備考 |
|------|------|------|
| CC3XX無効・Oberon有効 | `-147` (NOT_SUPPORTED) | OberonのECC鍵生成が呼ばれるが失敗 |
| CC3XX有効 | `-141` (INVALID_ARGUMENT) | CC3XXが鍵属性を拒否 |
| CC3XX有効 + PSA_CRYPTO_SYS_INIT | `-141` | SYS_INITで自動初期化しても同じ |
| p256mドライバ有効 | `-147` | 変化なし |

### Phase 2: デバッグキーでの確認

`CONFIG_BT_USE_DEBUG_KEYS=y`でECC鍵生成をバイパス：

```
SMP: sc_public_key ready, sending
SMP: sc_send_public_key called
SMP: Public Key sent
SMP: smp_pairing_failed peer reason=0x0b
```

- SMPフロー自体は正常に進行
- デバッグキーは固定公開鍵のためDHKey checkで失敗（予想通り）
- **結論**: SMP実装に問題なし、ECC鍵生成のみが blocker

### Phase 3: Oberonドライバ内部のトレース

グローバル変数を使ってOberonドライバ内部の実行パスを追跡：

```
ECC: oberon called=1 type=0x7112 gen_def=1 is_ecc=1
ECC: ec_key called=1 bits=256 secp=1 secp256=1
ECC: ec buf_small=0 rand_failed=1 rand_status=-147
```

**判明したこと:**
- `oberon_generate_key()`は呼ばれている ✓
- `PSA_NEED_OBERON_KEY_TYPE_ECC_KEY_PAIR_GENERATE`マクロは定義済み ✓
- `oberon_generate_ec_key()`は呼ばれている ✓
- `PSA_NEED_OBERON_KEY_TYPE_ECC_KEY_PAIR_GENERATE_SECP_R1_256`マクロは定義済み ✓
- `psa_generate_random()`が`-147`で失敗 ← **ここが根本原因**

### Phase 4: psa_generate_random()の追跡

`psa_generate_random()`のどの実装が使われているか追跡：

```
ECC: wrapper called=0 ctr=0 hmac=0
ECC: tfpsa called=0 ext_rng=0 ext_status=0
ECC: oberon_psa_gen_random=1
```

**判明したこと:**
- `oberon-psa-crypto/core/psa_crypto.c`の`psa_generate_random()`が呼ばれている
- しかし`psa_driver_wrapper_get_random()`は呼ばれていない（`wrapper called=0`）
- `tf-psa-crypto`の`psa_generate_random_internal()`も呼ばれていない

### Phase 5: GUARD_MODULE_INITIALIZEDの確認

`GUARD_MODULE_INITIALIZED`（初期化状態チェック）をスキップしてテスト：

```
ECC: oberon_psa_gen_random=1 past_guard=1
ECC: wrapper called=0 ctr=0 hmac=0
```

- GUARDを通過しても`psa_driver_wrapper_get_random()`が呼ばれない
- `psa_generate_random()`内で直接`wrapper_get_random_called = 1`を設定しても`0`のまま

**推定される原因:**
- `oberon-psa-crypto`と`tf-psa-crypto`の両方がコンパイルされている
- リンク順序により、`psa_generate_random()`の本体は`oberon-psa-crypto`の実装が使われるが、その中の`psa_driver_wrapper_get_random()`呼び出しが別の実装（または最適化で削除された実装）にリンクされている
- `global_data`（初期化状態）が`oberon-psa-crypto`と`tf-psa-crypto`で別変数になっている可能性

### Phase 6: Kconfig設定の試行

以下の設定を追加しても問題未解決：

```text
CONFIG_PSA_CSPRNG_GENERATOR=y
CONFIG_MBEDTLS_PSA_CRYPTO_EXTERNAL_RNG_ALLOW_NON_CSPRNG=y
CONFIG_PSA_CRYPTO_SYS_INIT=y
CONFIG_MBEDTLS_PSA_P256M_DRIVER_ENABLED=y
```

---

## 現在の理解

### 問題の構造

```
psa_crypto_init() → tf-psa-crypto の実装がリンク（global_data A を初期化）
psa_generate_random() → oberon-psa-crypto の実装がリンク（global_data B をチェック → 未初期化）
```

NCS v3.4.0では以下の両方が有効になっている：

```text
CONFIG_ZEPHYR_OBERON_PSA_CRYPTO_MODULE=y
CONFIG_ZEPHYR_TF_PSA_CRYPTO_MODULE=y
```

`TF_PSA_CRYPTO_MODULE_DIR`は`oberon-psa-crypto`を指しているため、実質的に同じモジュールの2つの実装がコンパイルされている可能性がある。

### Nordic公式サンプルの設定

`nrf/samples/crypto/rng`（nRF52840DK向け）の設定：

```text
# prj.conf
CONFIG_PSA_CRYPTO=y
CONFIG_PSA_WANT_GENERATE_RANDOM=y

# boards/nrf52840dk_nrf52840.conf
CONFIG_PSA_CRYPTO_DRIVER_OBERON=n
CONFIG_PSA_CRYPTO_DRIVER_CC3XX=y
CONFIG_MBEDTLS_ENABLE_HEAP=y
CONFIG_MBEDTLS_HEAP_SIZE=8192
```

**重要な違い:**
- 公式サンプルは`CONFIG_PSA_CRYPTO=y`（umbrella config）を使う
- CC3XXを有効化、Oberonを無効化
- ヒープ設定がある
- 我々の設定にはヒープ設定がなく、個別のPSA設定を手動で組み合わせていた

---

## 未解決事項

1. **公式crypto/rngサンプルのxiao_bleでの動作確認**
   - ビルドは成功したが、USB CDCコンソール設定がないためログが見えない
   - xiao_bleはデフォルトコンソールを持たない
   - USB CDCオーバーレイが必要

2. **正しいPSA Crypto設定の特定**
   - 公式サンプルの設定（CC3XX + ヒープ）をcentral_minにコピーしてECC鍵生成が成功するか未確認

3. **NCS v3.4.0のリンク問題**
   - `oberon-psa-crypto`と`tf-psa-crypto`の重複コンパイルが原因か確認が必要
   - Nordic DevZoneでの質問を検討

---

## 一時的なNCSソース改変

以下のファイルにデバッグ用コードを追加した（現在は大部分を削除済み）：

- `C:\ncs\v3.4.0\zephyr\subsys\bluetooth\host\ecc.c`
  - `psa_generate_key()`の結果ログ（残存）
  - `psa_generate_key OK`ログ（残存）
- `C:\ncs\v3.4.0\zephyr\subsys\bluetooth\host\smp.c`
  - SMP Pairing Request/Responseログ
  - SMP channel接続/切断ログ
  - 公開鍵準備/送信ログ
  - SMP失敗理由ログ
  - SMPタイムアウトログ

これらは最終的に元に戻す必要がある。

---

## 次のステップ

1. **公式crypto/rngサンプルにUSB CDC設定を追加してxiao_bleで動作確認**
   - `CONFIG_PSA_CRYPTO=y` + CC3XX設定で`psa_generate_random()`が成功するか

2. **成功した場合、その設定をcentral_minのprj.confにコピー**
   - `CONFIG_PSA_CRYPTO=y`（umbrella config）
   - `CONFIG_PSA_CRYPTO_DRIVER_CC3XX=y`
   - `CONFIG_PSA_CRYPTO_DRIVER_OBERON=n`
   - `CONFIG_MBEDTLS_ENABLE_HEAP=y`
   - `CONFIG_MBEDTLS_HEAP_SIZE=8192`

3. **ECC鍵生成成功後、Logi POPマウスとのSCペアリングを再テスト**

4. **ThinkBookキーボードのテスト**
   - マウスでペアリングパスが確認できた後、キーボードを再テスト

5. **Nordic DevZoneでの質問（必要な場合）**
   - NCS v3.4.0で`oberon-psa-crypto`と`tf-psa-crypto`が両方コンパイルされるのは正常か
   - xiao_bleでのPSA Crypto設定のベストプラクティス
