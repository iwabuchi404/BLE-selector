#!/usr/bin/env python3
"""Persistent serial capture that survives device resets/disconnects.
Logs to a timestamped file under tools/logs and forwards commands dropped
into tools/cmd_pending (one line = one command)."""
import serial, time, os, sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM7"
BASE = os.path.dirname(os.path.abspath(__file__))
CMDFILE = os.path.join(BASE, "cmd_pending")
LOGDIR = os.path.join(BASE, "logs")
os.makedirs(LOGDIR, exist_ok=True)
logpath = os.path.join(LOGDIR, time.strftime("serial_%Y%m%d_%H%M%S.log"))
logf = open(logpath, "a", encoding="utf-8", errors="replace")
print(f"Logging to {logpath}", flush=True)

ser = None
while True:
    if ser is None:
        try:
            ser = serial.Serial(PORT, 115200, timeout=0.2)
            ser.dtr = True; ser.rts = True
            mark = "\n[port opened]\n"
            sys.stdout.write(mark); sys.stdout.flush()
            logf.write(mark); logf.flush()
        except (serial.SerialException, OSError):
            time.sleep(0.3)
            continue
    try:
        data = ser.read(4096)
        if data:
            txt = data.decode("utf-8", errors="replace")
            sys.stdout.write(txt); sys.stdout.flush()
            logf.write(txt); logf.flush()
        if os.path.exists(CMDFILE):
            with open(CMDFILE, "rb") as f:
                cmd = f.read()
            os.remove(CMDFILE)
            ser.write(cmd)
            mark = f"\n>>> sent {cmd!r}\n"
            sys.stdout.write(mark); sys.stdout.flush()
            logf.write(mark); logf.flush()
    except (serial.SerialException, OSError) as e:
        mark = f"\n[port lost: {e}]\n"
        sys.stdout.write(mark); sys.stdout.flush()
        logf.write(mark); logf.flush()
        try:
            ser.close()
        except Exception:
            pass
        ser = None
    time.sleep(0.05)
