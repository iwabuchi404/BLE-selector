#!/usr/bin/env python3
"""ファームウェア書き込み（リモート運用用）

使い方: python tools/flash.py <hexファイル> [COMポート]
  1. hex → uf2 変換（tools/uf2conv.py）
  2. 実行中ファームへ 'b' を送信して UF2 ブートローダへ移行
  3. INFO_UF2.TXT を持つドライブを検出して uf2 をコピー
"""
import os
import shutil
import string
import subprocess
import sys
import time

import serial

HERE = os.path.dirname(os.path.abspath(__file__))


def find_uf2_drive():
    # INFO_UF2.TXT があるドライブ = UF2ブートローダ
    for letter in string.ascii_uppercase[3:]:
        root = f'{letter}:\\'
        if os.path.exists(os.path.join(root, 'INFO_UF2.TXT')):
            return root
    return None


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    hex_path = sys.argv[1]
    port = sys.argv[2] if len(sys.argv) > 2 else 'COM7'
    uf2_path = os.path.splitext(hex_path)[0] + '.uf2'

    subprocess.run([sys.executable, os.path.join(HERE, 'uf2conv.py'), hex_path,
                    '--family', '0xADA52840', '--convert', '--output', uf2_path],
                   check=True, stdout=subprocess.DEVNULL)
    print(f'converted: {uf2_path}')

    drive = find_uf2_drive()
    if drive is None:
        try:
            s = serial.Serial(port, 115200, timeout=0.5)
            s.dtr = True
            s.write(b'b')
            time.sleep(0.3)
            s.close()
            print(f"sent 'b' to {port}")
        except serial.SerialException as e:
            # ブートローダ移行でポートが即座に消えることがあるので致命的にしない
            print(f'serial: {e}')
        deadline = time.time() + 20
        while drive is None and time.time() < deadline:
            time.sleep(0.5)
            drive = find_uf2_drive()
    if drive is None:
        print('UF2 drive not found (double-tap reset to enter bootloader)')
        sys.exit(2)

    print(f'copying to {drive} ...')
    try:
        shutil.copyfile(uf2_path, os.path.join(drive, 'firmware.uf2'))
    except OSError as e:
        # 書き込み完了直後にデバイスが再起動してドライブが消えるとエラーになるが正常
        print(f'copy finished with: {e}')
    print('done')


if __name__ == '__main__':
    main()
