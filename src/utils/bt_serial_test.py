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


def parse_hex_bytes(s: str) -> bytes:
    """
    将类似 "A5 50" / "0xA5,0x50" / "a5:50" / "A550" 的字符串解析为字节序列
    """
    s = s.strip().replace(",", " ").replace(":", " ").replace("-", " ")
    parts = []
    for tok in s.split():
        tok = tok.strip().lower()
        if tok.startswith("0x"):
            tok = tok[2:]
        parts.append(tok)
    joined = "".join(parts)
    # 如果是纯偶数字符串，直接按 hex 解析；否则尝试空格分隔解析
    try:
        if all(c in "0123456789abcdef" for c in joined) and len(joined) % 2 == 0:
            return bytes.fromhex(joined)
    except Exception:
        pass
    # 回退为按分词解析
    out = bytearray()
    for p in parts:
        if len(p) > 2:
            # 分块
            if len(p) % 2 != 0:
                p = "0" + p
            out.extend(bytes.fromhex(p))
        else:
            out.append(int(p, 16))
    return bytes(out)


def build_payload(msg: str, use_hex: bool, eol: str) -> bytes:
    if use_hex:
        payload = parse_hex_bytes(msg)
    else:
        payload = msg.encode("utf-8", errors="ignore")
    if eol == "cr":
        payload += b"\r"
    elif eol == "lf":
        payload += b"\n"
    elif eol == "crlf":
        payload += b"\r\n"
    return payload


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
        print(f"[ERR] [{name}] 串口读取异常: {e}", file=sys.stderr)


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
        time.sleep(0.2)
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        return ser
    except serial.SerialException as e:
        print(f"[ERR] 无法打开串口 {port}: {e}", file=sys.stderr)
        return None


def keyboard_monitor(stop_evt: threading.Event):
    print("[INFO] 按 Q 后回车可结束监听（或使用 Ctrl+C）", flush=True)
    while not stop_evt.is_set():
        line = sys.stdin.readline()
        if not line:
            continue
        if line.strip().lower() == 'q':
            stop_evt.set()
            break


def main():
    ap = argparse.ArgumentParser(description="多串口发送/接收测试：可同时打开多个串口并监听，且只在指定端口发送。")
    # 多端口：-p 可重复；或 --ports 空格分隔
    ap.add_argument("-p", "--port", dest="ports_append", action="append",
                    help="串口设备，可重复指定，如 -p /dev/rfcomm0 -p /dev/rfcomm1")
    ap.add_argument("--ports", nargs="+", help="一次性指定多个串口，如 --ports /dev/rfcomm0 /dev/rfcomm1")
    ap.add_argument("--tx-port", default="/dev/rfcomm0",help="仅在该端口发送，其余端口只监听（未指定则默认对所有端口发送）")
    ap.add_argument("-b", "--baud", type=int, default=460800, help="波特率，默认 460800（应用于所有端口）")
    ap.add_argument("-m", "--msg", default="A5 20", help="要发送的消息（文本或十六进制，见 --hex）")
    ap.add_argument("--hex", action="store_true", help="将 --msg 按十六进制解析（如 'A5 50' 或 '0xA5,0x50'）")
    ap.add_argument("-e", "--eol", choices=["none", "cr", "lf", "crlf"], default="none", help="结尾追加行结束符，默认 none")
    ap.add_argument("-r", "--repeat", type=int, default=1, help="重复发送次数，默认 1（对选定的发送端口）")
    ap.add_argument("--loop", action="store_true", help="无限循环发送（忽略 --repeat）")
    ap.add_argument("-i", "--interval", type=float, default=0.5, help="每次发送间隔秒，默认 0.5")
    ap.add_argument("-t", "--timeout", type=float, default=10.0, help="串口读超时秒，默认 0.3")
    ap.add_argument("--rx-chunk", type=int, default=512, help="每次读取的最大字节数，默认 512")
    ap.add_argument("--rx-only", action="store_true", help="只接收不发送")
    args = ap.parse_args()

    # 汇总端口列表
    ports = []
    if args.ports_append:
        ports.extend(args.ports_append)
    if args.ports:
        ports.extend(args.ports)
    if not ports:
        # 默认同时监听 rfcomm0 和 rfcomm1
        ports = ["/dev/rfcomm0", "/dev/rfcomm1"]
    # 去重并保持顺序
    seen = set()
    ports = [p for p in ports if not (p in seen or seen.add(p))]

    payload = build_payload(args.msg, args.hex, args.eol)

    # 打开所有串口
    serials = []
    for p in ports:
        ser = open_serial(p, args.baud, args.timeout)
        if ser:
            serials.append((p, ser))
    if not serials:
        print("[ERR] 没有任何串口打开成功，退出。", file=sys.stderr)
        sys.exit(2)

    # 计算发送目标：若指定了 --tx-port，则仅向该端口发送；否则默认对所有端口发送
    tx_targets = serials
    if args.tx_port:
        tx_targets = [(name, ser) for (name, ser) in serials if name == args.tx_port]
        if not tx_targets:
            print(f"[ERR] 未找到指定的发送端口: {args.tx_port}，已打开端口: {', '.join([n for n,_ in serials])}", file=sys.stderr)
            # 选择：仅监听不发送
            args.rx_only = True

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
        if not args.rx_only:
            count = 0
            open_list = ", ".join([n for n,_ in serials])
            tx_list = ", ".join([n for n,_ in tx_targets])
            print(f"[INFO] 打开 {open_list} @ {args.baud}", flush=True)
            print(f"[INFO] 仅在 [{tx_list}] 发送，payload {len(payload)}B（{'hex' if args.hex else 'text'}，EOL={args.eol}）", flush=True)
            while True:
                ts = time.strftime("%H:%M:%S") + f".{int((time.time()%1)*1000):03d}"
                for name, ser in tx_targets:
                    print(f"[{ts}] [{name}] TX {len(payload)}B: {binascii.hexlify(payload).decode()}", flush=True)
                    try:
                        ser.write(payload)
                        ser.flush()
                    except serial.SerialException as e:
                        print(f"[ERR] [{name}] 写入失败: {e}", file=sys.stderr, flush=True)
                count += 1
                if not args.loop and count >= args.repeat:
                    break
                if stop_evt.is_set():
                    break
                time.sleep(args.interval)
        # 发送后留时间读取回包
        while not stop_evt.is_set():
            time.sleep(min(0.1, args.interval if args.interval > 0 else 0.1))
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