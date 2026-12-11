"""后台串口日志器：自动找 CH340、掉线自动重连，按连接分文件写日志。

用法：python serial_logger.py [baud]
日志：tools/logs/serial_YYYYmmdd_HHMMSS.txt（每次连接一个文件）
"""
import os
import sys
import time
from datetime import datetime

import serial
from serial.tools import list_ports

BAUD = int(sys.argv[1]) if len(sys.argv) > 1 else 115200
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def find_port():
    for p in list_ports.comports():
        desc = (p.description or "").upper()
        if "CH340" in desc or "USB-SERIAL" in desc:
            return p.device
    return None


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    print(f"[logger] watching for USB-SERIAL CH340 @ {BAUD}", flush=True)

    while True:
        port = find_port()
        if port is None:
            time.sleep(2)
            continue

        try:
            ser = serial.Serial(port, BAUD, timeout=0.5)
        except Exception as e:
            print(f"[logger] open {port} failed: {e}", flush=True)
            time.sleep(2)
            continue

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(LOG_DIR, f"serial_{stamp}.txt")
        print(f"[logger] {port} -> {path}", flush=True)

        try:
            with open(path, "a", encoding="utf-8") as f:
                f.write(f"# port={port} baud={BAUD} start={datetime.now().isoformat()}\n")
                f.flush()
                buf = b""
                while True:
                    data = ser.read(256)
                    if not data:
                        continue
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode("utf-8", "replace").rstrip("\r")
                        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        out = f"{ts}  {text}"
                        print(out, flush=True)
                        f.write(out + "\n")
                        f.flush()
        except Exception as e:
            print(f"[logger] disconnected: {e}", flush=True)
        finally:
            try:
                ser.close()
            except Exception:
                pass

        time.sleep(1)


if __name__ == "__main__":
    main()
