#!/usr/bin/env python3
import argparse
import threading
import time
import sys
import signal
import binascii

try:
    import serial
except ImportError:
    print("缺少 pyserial，请先安装: pip install pyserial", file=sys.stderr)
    sys.exit(1)


def open_serial(port: str, baud: int, timeout: float):
    try:
        ser = serial.Serial(
            port,
            baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
            write_timeout=1.0,
        )
        time.sleep(0.1)
        ser.reset_input_buffer()
        return ser
    except serial.SerialException as e:
        print(f"[ERR] 无法打开串口 {port}: {e}", file=sys.stderr)
        return None


def reader_loop(name: str, ser: "serial.Serial", stop_evt: threading.Event, chunk: int):
    try:
        while not stop_evt.is_set():
            data = ser.read(chunk)
            if data:
                ts = time.strftime("%H:%M:%S") + f".{int((time.time()%1)*1000):03d}"
                hex_str = binascii.hexlify(data).decode()
                try:
                    ascii_str = data.decode("utf-8", errors="replace")
                except Exception:
                    ascii_str = ""
                print(f"[{ts}] [{name}] RX {len(data)}B HEX: {hex_str}", flush=True)
                if ascii_str.strip():
                    print(f"[{ts}] [{name}] RX ASCII: {ascii_str.rstrip()}", flush=True)
    except serial.SerialException as e:
        print(f"[ERR] [{name}] 读取异常: {e}", file=sys.stderr)


def keyboard_monitor(stop_evt: threading.Event):
    print("[INFO] 监听中。输入 Q 后回车，或按 Ctrl+C 结束。", flush=True)
    while not stop_evt.is_set():
        line = sys.stdin.readline()
        if not line:
            continue
        if line.strip().lower() == 'q':
            stop_evt.set()
            break


def main():
    ap = argparse.ArgumentParser(description="多串口监听器：持续监听一个或多个串口，输入 Q 退出。")
    ap.add_argument("-p", "--port", dest="ports_append", action="append",
                    help="可重复指定串口，如 -p /dev/rfcomm0 -p /dev/rfcomm1")
    ap.add_argument("--ports", nargs="+", help="一次性指定多个串口")
    ap.add_argument("--baud", type=int, default=460800, help="波特率，默认 460800（所有端口共用）")
    ap.add_argument("--timeout", type=float, default=0.2, help="串口读超时秒，默认 0.2")
    ap.add_argument("--rx-chunk", type=int, default=256, help="每次读取最大字节数")
    args = ap.parse_args()

    ports = []
    if args.ports_append:
        ports.extend(args.ports_append)
    if args.ports:
        ports.extend(args.ports)
    if not ports:
        ports = ["/dev/rfcomm0", "/dev/rfcomm1"]
    # 去重
    seen = set()
    ports = [p for p in ports if not (p in seen or seen.add(p))]

    serials = []
    for p in ports:
        ser = open_serial(p, args.baud, args.timeout)
        if ser:
            serials.append((p, ser))
    if not serials:
        print("[ERR] 没有任何串口打开成功。", file=sys.stderr)
        sys.exit(2)

    stop_evt = threading.Event()
    threads = []
    for name, ser in serials:
        t = threading.Thread(target=reader_loop, args=(name, ser, stop_evt, args.rx_chunk), daemon=True)
        t.start()
        threads.append(t)
    kb_thread = threading.Thread(target=keyboard_monitor, args=(stop_evt,), daemon=True)
    kb_thread.start()

    def on_sigint(signum, frame):
        stop_evt.set()
    signal.signal(signal.SIGINT, on_sigint)

    try:
        while not stop_evt.is_set():
            time.sleep(0.1)
    finally:
        stop_evt.set()
        kb_thread.join(timeout=1.0)
        for t in threads:
            t.join(timeout=1.0)
        for name, ser in serials:
            try:
                ser.close()
            except Exception:
                pass
            print(f"[INFO] 已关闭串口 {name}", flush=True)

if __name__ == "__main__":
    main()
