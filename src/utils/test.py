#!/usr/bin/env python3
import argparse, socket, threading, time, sys, binascii, signal

def parse_hex_bytes(s: str) -> bytes:
    s = s.strip().replace(",", " ").replace(":", " ").replace("-", " ")
    parts = []
    for tok in s.split():
        tok = tok.strip().lower()
        if tok.startswith("0x"):
            tok = tok[2:]
        parts.append(tok)
    joined = "".join(parts)
    try:
        if all(c in "0123456789abcdef" for c in joined) and len(joined) % 2 == 0:
            return bytes.fromhex(joined)
    except Exception:
        pass
    out = bytearray()
    for p in parts:
        if len(p) > 2:
            if len(p) % 2 != 0:
                p = "0" + p
            out.extend(bytes.fromhex(p))
        else:
            out.append(int(p, 16))
    return bytes(out)

def build_payload(msg: str, use_hex: bool, eol: str) -> bytes:
    payload = parse_hex_bytes(msg) if use_hex else msg.encode("utf-8", errors="ignore")
    if eol == "cr": payload += b"\r"
    elif eol == "lf": payload += b"\n"
    elif eol == "crlf": payload += b"\r\n"
    return payload

def reader_loop(sock: socket.socket, stop_evt: threading.Event, chunk: int):
    sock.settimeout(0.2)
    try:
        while not stop_evt.is_set():
            try:
                data = sock.recv(chunk)
            except socket.timeout:
                continue
            if not data:
                print("[INFO] 连接已关闭", flush=True)
                break
            ts = time.strftime("%H:%M:%S") + f".{int((time.time()%1)*1000):03d}"
            print(f"[{ts}] RX {len(data)}B HEX: {binascii.hexlify(data).decode()}", flush=True)
            try:
                txt = data.decode("utf-8", errors="replace")
                if txt.strip():
                    print(f"[{ts}] RX ASCII: {txt.rstrip()}", flush=True)
            except Exception:
                pass
    except Exception as e:
        print(f"[ERR] 接收异常: {e}", file=sys.stderr)

def main():
    ap = argparse.ArgumentParser(description="Bluetooth RFCOMM 客户端（无需 /dev/rfcommX），发送并接收数据")
    ap.add_argument("--mac", required=True, help="目标设备 MAC，例如 04:25:01:20:02:93")
    ap.add_argument("--channel", type=int, default=1, help="RFCOMM 通道（用 sdptool 查询），默认 1")
    ap.add_argument("-m", "--msg", default="A", help="要发送的消息（文本或十六进制，见 --hex）")
    ap.add_argument("--hex", action="store_true", help="将 --msg 以十六进制发送（如 'A5 50'）")
    ap.add_argument("-e", "--eol", choices=["none","cr","lf","crlf"], default="none", help="追加结尾")
    ap.add_argument("-r", "--repeat", type=int, default=1, help="重复发送次数，默认 1")
    ap.add_argument("--loop", action="store_true", help="无限循环发送（忽略 --repeat）")
    ap.add_argument("-i", "--interval", type=float, default=0.5, help="发送间隔秒，默认 0.5")
    ap.add_argument("--rx-only", action="store_true", help="只接收不发送")
    ap.add_argument("--rx-chunk", type=int, default=512, help="每次接收最大字节数，默认 512")
    args = ap.parse_args()

    payload = build_payload(args.msg, args.hex, args.eol)

    # 连接 RFCOMM（无需 root，需已配对/信任）
    try:
        sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        sock.connect((args.mac, args.channel))
    except Exception as e:
        print(f"[ERR] 无法连接到 {args.mac} ch{args.channel}: {e}", file=sys.stderr)
        sys.exit(2)

    stop_evt = threading.Event()
    t = threading.Thread(target=reader_loop, args=(sock, stop_evt, args.rx_chunk), daemon=True)
    t.start()

    def on_sigint(sig, frm):
        stop_evt.set()
    signal.signal(signal.SIGINT, on_sigint)

    try:
        if not args.rx_only:
            cnt = 0
            print(f"[INFO] 已连接 {args.mac} ch{args.channel}，发送 {len(payload)}B（{'hex' if args.hex else 'text'}，EOL={args.eol})", flush=True)
            while True:
                ts = time.strftime("%H:%M:%S") + f".{int((time.time()%1)*1000):03d}"
                print(f"[{ts}] TX {len(payload)}B: {binascii.hexlify(payload).decode()}", flush=True)
                sock.sendall(payload)
                cnt += 1
                if not args.loop and cnt >= args.repeat:
                    break
                time.sleep(args.interval)
        # 给接收线程一点时间
        time.sleep(max(1.0, args.interval))
    finally:
        stop_evt.set()
        try: sock.shutdown(socket.SHUT_RDWR)
        except Exception: pass
        sock.close()
        t.join(timeout=1.0)
        print("[INFO] 连接已关闭", flush=True)

if __name__ == "__main__":
    main()