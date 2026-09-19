#!/usr/bin/env python3
"""Read COM port and print output. Usage: python read_com.py [PORT] [BAUD] [SECONDS]"""
import sys
import serial
import time

port = sys.argv[1] if len(sys.argv) > 1 else "COM17"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
duration = int(sys.argv[3]) if len(sys.argv) > 3 else 30

try:
    ser = serial.Serial(port, baud, timeout=1)
    # DTR/RTS handshake
    ser.dtr = True
    ser.rts = True
    start = time.time()
    while time.time() - start < duration:
        data = ser.read(4096)
        if data:
            try:
                sys.stdout.write(data.decode('utf-8', errors='replace'))
                sys.stdout.flush()
            except:
                sys.stdout.buffer.write(data)
                sys.stdout.flush()
    ser.close()
except Exception as e:
    print(f"Error: {e}", file=sys.stderr)
