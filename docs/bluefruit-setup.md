# Bluefruit (Seeeduino:nrf52) 環境構築記録

## 概要

NCS v3.4.0のPSA Crypto ECC鍵生成問題（`docs/psa-crypto-ecc-investigation.md`参照）を回避するため、Adafruit Bluefruit nRF52 Arduino (SoftDevice S140) へ移行した際の環境構築記録。

## 環境

| 項目 | 値 |
|------|-----|
| ボード | Seeed XIAO nRF52840 Sense |
| Arduino CLI | 1.5.2-rc.1 (`C:\tools\arduino-cli\arduino-cli.exe`) |
| ボードパッケージ | Seeeduino:nrf52 1.1.13 |
| FQBN | `Seeeduino:nrf52:xiaonRF52840Sense` |
| Bluefruit52Lib | BSP同梱 (`packages\Seeeduino\hardware\nrf52\1.1.13\libraries\Bluefruit52Lib`) |
| SoftDevice | S140 7.3.0 |
| ブートローダ | Adafruit nRF52 Bootloader 0.6.2 |
| UF2 family ID | `0xADA52840` |
| Application開始アドレス | `0x27000` |

## 環境構築手順

### 1. arduino-cliインストール

```powershell
# zip版をダウンロード（MSI版はwingetに見つからない）
Invoke-WebRequest -Uri "https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Windows_64bit.zip" -OutFile "$env:TEMP\arduino-cli.zip"
Expand-Archive -Path "$env:TEMP\arduino-cli.zip" -DestinationPath "C:\tools\arduino-cli"
```

### 2. ボードマネージャURL追加

```powershell
arduino-cli config set board_manager.additional_urls https://adafruit.github.io/arduino-board-index/package_adafruit_index.json
arduino-cli config add board_manager.additional_urls https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
```

### 3. Seeed nRF52 Boardsインストール

```powershell
arduino-cli core update-index
arduino-cli core install Seeeduino:nrf52
```

XIAO nRF52840 Senseのボード定義が含まれる：
```
Seeeduino:nrf52:xiaonRF52840Sense
```

### 4. ビルド

```powershell
arduino-cli compile --fqbn Seeeduino:nrf52:xiaonRF52840Sense --build-path <出力先> <スケッチパス>
```

### 5. UF2変換と書き込み

```powershell
# uf2conv.pyをダウンロード
Invoke-WebRequest -Uri "https://raw.githubusercontent.com/microsoft/uf2/master/utils/uf2conv.py" -OutFile "tools\uf2conv.py"
Invoke-WebRequest -Uri "https://raw.githubusercontent.com/microsoft/uf2/master/utils/uf2families.json" -OutFile "tools\uf2families.json"

# HEX → UF2変換
python tools\uf2conv.py <hexファイル> --family 0xADA52840 --convert --output <uf2ファイル>

# XIAOをブートローダモード（リセット2回押し）にしてUF2ドライブへコピー
Copy-Item <uf2ファイル> F:\
```

## 重要なポイント

### Serial (USB CDC) を使うには

Seeed nRF52 Boards (Adafruit nRF52 core) では、USB CDC Serialを使うために`Adafruit_TinyUSB.h`のincludeが必要：

```cpp
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>
```

これがないと`Serial`がUSB CDCとして初期化されない。

Seeed wikiの注記：
> If you use the onboard package of Seeed nRF52 Boards, the Serial function may not compile. The solution is to add the line `#include <Adafruit_TinyUSB.h>` in your code.

### `while (!Serial)` は入れない

USB CDCが列挙されていない状態で`while (!Serial)`を入れると永久停止する。タイムアウト付きにするか、入れない。

### Seeed nRF52 mbed-enabled Boards は使わない

Bluefruit/SoftDeviceを使う目的では`Seeeduino:mbed`（mbed core）は使わない。Seeed自身も2026年7月更新ドキュメントで旧mbed coreは保守されていないと案内している。Bluefruitライブラリは`Seeeduino:nrf52`（Adafruit nRF52 core）でのみ動作する。

---

## Serial (USB CDC) データが受信できない問題と解決

### 症状

- `Serial.begin(115200)` + `Serial.println("alive")` を呼んでもデータが受信できない
- WindowsデバイスマネージャでCOM18 (VID_2886 PID_8045) は Status=OK で認識されている
- LED点滅はしている = Applicationは動いている
- `Adafruit_TinyUSB.h`のinclude済み
- `Serial.flush()`を明示的に呼んでも同じ

### 原因

**Windows側がCOMポートを開いたときにDTRをONにしていない。**

TinyUSB CDCの実装では、`Serial`の真偽判定と`Serial.write()`の送信可否は`tud_cdc_n_connected()`（DTR状態）に依存する：

```
COM18は存在する
Windowsからopenもできる
↓
しかしDTR = OFF
↓
TinyUSB側では「CDC未接続」
↓
Serial.println() は実質0 byte
↓
Serial.flush()しても何も来ない
```

### 解決策

**シリアルポートを開く時にDTRを明示的にONにする。**

#### PowerShellの場合

```powershell
$p = New-Object System.IO.Ports.SerialPort "COM18",115200,None,8,one
$p.DtrEnable = $true    # ← これが必要
$p.RtsEnable = $true    # ← これも推奨
$p.Open()
```

`System.IO.Ports.SerialPort`のデフォルトは`DtrEnable=false`のため、明示的に`$true`を設定しないとTinyUSB CDCがデータを送信しない。

#### arduino-cli monitorの場合

```powershell
arduino-cli monitor -p COM18 --config baudrate=115200,dtr=on,rts=on
```

arduino-cli monitorのデフォルトはDTR=on, RTS=onだが、明示的に指定してもよい。

### 確認方法

`Serial.dtr()`でDTR状態を確認できる：

```cpp
bool connected = Serial.dtr();
// DTR=ON → true
// DTR=OFF → false
```

### この問題にハマった時の切り分け手順

1. **COMポートが認識されているか確認**
   ```powershell
   [System.IO.Ports.SerialPort]::GetPortNames()
   ```

2. **DTR=ONで開いてデータが来るか確認**
   ```powershell
   $p = New-Object System.IO.Ports.SerialPort "COM18",115200,None,8,one
   $p.DtrEnable = $true
   $p.Open()
   # ...読み取り...
   $p.Close()
   ```

3. **DTR=ONでデータが来る場合** → 単にホスト側がDTRを立てていなかっただけ。ファームウェアは正常。

4. **DTR=ONでもデータが来ない場合** → TinyUSB CDC TX経路の問題。ライブラリのバージョン混在などを疑う。

---

## SoftDevice再フラッシュ

NCSファームウェアを書き込んでいたXIAOにBluefruitファームウェアを書き込む場合、SoftDevice S140 7.3.0がフラッシュされている必要がある。

### SoftDevice + ブートローダのhexファイル

```
%LOCALAPPDATA%\Arduino15\packages\Seeeduino\hardware\nrf52\1.1.13\bootloader\Seeed_XIAO_nRF52840_Sense\Seeed_XIAO_nRF52840_Sense_bootloader-0.6.2_s140_7.3.0.hex
```

### UF2に変換して書き込み

```powershell
python tools\uf2conv.py "<hexファイル>" --family 0xADA52840 --convert --output bootloader_sd.uf2
# ブートローダモードでUF2ドライブへコピー
Copy-Item bootloader_sd.uf2 F:\
```

注意：これはSoftDevice + ブートローダを上書きする操作。失敗すると文鎮化リスクあり。

---

## Bluefruit動作確認ステップ

### ステップ1: 最小コード（LED + Serial）

```cpp
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.begin(115200);
    Serial.println("BOOT");
}

void loop() {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.println("alive");
    delay(1000);
}
```

確認：LEDが1秒間隔で点滅するか。

### ステップ2: Bluefruit.begin()追加

```cpp
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.begin(115200);
    delay(500);

    // 1 blink = setup entered
    // 2 blinks = before Bluefruit.begin
    // 3 blinks = Bluefruit.begin passed

    Bluefruit.begin(1, 1);  // 1 Peripheral + 1 Central

    // 3 blinks = success
}

void loop() {
    static uint32_t last = 0;
    if (millis() - last >= 1000) {
        last = millis();
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        Serial.println("alive");
    }
}
```

確認：LED 3回点滅 → 1秒間隔点滅。

### ステップ3: central_hidサンプル

BSP同梱の`central_hid`サンプルに`#include <Adafruit_TinyUSB.h>`を追加してビルド。

---

## XIAO nRF52840 SenseのLED

| LED色 | 意味 |
|-------|------|
| 赤 | 電源ON |
| 緑 | User LED (LED_BUILTIN) |
| 青 | 充電中 |

LED_BUILTINの論理：
- `LOW` → 点灯
- `HIGH` → 消灯

---

## COMポート番号について

XIAO nRF52840 SenseのUSB PID：
- `0x0045` — ブートローダモード
- `0x8045` — Applicationモード (Seeeduino:nrf52)

COMポート番号はブートローダとApplicationで異なる場合がある。`[System.IO.Ports.SerialPort]::GetPortNames()`で実際のポート一覧を確認すること。

---

## 参考リンク

- Seeed XIAO BLE Wiki: https://wiki.seeedstudio.com/XIAO_BLE/
- Seeed-Studio/Adafruit_nRF52_Arduino: https://github.com/seeed-studio/adafruit_nrf52_arduino
- Adafruit Bluefruit52Lib: https://github.com/adafruit/Adafruit_nRF52_Arduino/tree/master/libraries/Bluefruit52Lib
- TinyUSB CDC実装: https://github.com/adafruit/Adafruit_TinyUSB_Arduino/blob/master/src/arduino/Adafruit_USBD_CDC.cpp
- uf2conv.py: https://github.com/microsoft/uf2/blob/master/utils/uf2conv.py
