"""
串口监视器：实时打印 + 自动写日志。

用法：
  python serial_monitor.py                      # 自动选串口，一直读
  python serial_monitor.py COM10                # 指定串口
  python serial_monitor.py COM10 115200         # 指定波特率
  python serial_monitor.py COM10 115200 10      # 只读 10 秒，自动退出

日志：
  tools/logs/serial_YYYYmmdd_HHMMSS.txt
  每一行带毫秒时间戳，跑完可以把文件发给我分析。

依赖：pyserial
"""
import os
import sys
import time
from datetime import datetime

import serial
from serial.tools import list_ports

for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8")
    except Exception:
        pass

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def pick_port():
    ports = list(list_ports.comports())
    if not ports:
        print("没有找到串口。检查 CH340 是否插好、驱动是否安装。")
        sys.exit(1)

    print("可用串口：")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    print()

    if len(ports) == 1:
        return ports[0].device

    idx = input("选择序号（直接回车=0）：").strip() or "0"
    try:
        return ports[int(idx)].device
    except (ValueError, IndexError):
        print("序号无效")
        sys.exit(1)


def main():
    port_name = sys.argv[1] if len(sys.argv) > 1 else pick_port()
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0

    os.makedirs(LOG_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(LOG_DIR, f"serial_{stamp}.txt")

    try:
        ser = serial.Serial(port_name, baud, timeout=0.2)
    except Exception as e:
        print(f"打开串口失败：{e}")
        print("如果提示拒绝访问，说明另一个程序占着串口，先关掉它。")
        sys.exit(1)

    print(f"打开 {port_name} @ {baud} 8N1")
    print(f"日志：{log_path}")
    print("Ctrl+C 退出\n" if seconds <= 0 else f"读取 {seconds} 秒\n")

    log = open(log_path, "w", encoding="utf-8")
    log.write(f"# port={port_name} baud={baud} start={datetime.now().isoformat()}\n")
    log.flush()

    buf = b""
    start = time.time()
    line_count = 0
    try:
        while True:
            if seconds > 0 and time.time() - start >= seconds:
                break

            data = ser.read(256)
            if not data:
                continue

            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").rstrip("\r")
                now = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                line = f"{now}  {text}"
                print(line)
                log.write(line + "\n")
                log.flush()
                line_count += 1
    except KeyboardInterrupt:
        print("\n已退出")
    finally:
        ser.close()
        log.write(f"# end={datetime.now().isoformat()} lines={line_count}\n")
        log.close()
        if line_count == 0:
            print("没有收到任何数据。检查：板子是否上电、程序是否在跑、TX/RX 是否交叉、GND 是否共地。")
        print(f"日志已保存：{log_path}")


if __name__ == "__main__":
    main()
