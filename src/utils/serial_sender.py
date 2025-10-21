#!/usr/bin/env python3
import argparse
import sys
import binascii
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial，请先: pip install pyserial", file=sys.stderr)
    sys.exit(1)


def open_serial(port: str, baud: int, timeout: float = 0.2):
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
        ser.reset_output_buffer()
        return ser
    except serial.SerialException as e:
        print(f"[ERR] 无法打开串口 {port}: {e}", file=sys.stderr)
        return None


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


def main():
    ap = argparse.ArgumentParser(description="交互式串口发送器：持续打开终端，接收输入并发送。")
    ap.add_argument("--port", default="/dev/rfcomm0", help="默认串口设备")
    ap.add_argument("--baud", type=int, default=460800, help="波特率")
    ap.add_argument("--hex", action="store_true", help="默认以十六进制解析输入")
    ap.add_argument("--timeout", type=float, default=0.2, help="串口超时秒")
    args = ap.parse_args()

    ser = open_serial(args.port, args.baud, args.timeout)
    if not ser:
        sys.exit(2)

    hex_mode = args.hex
    print("[INFO] 串口发送器已启动。命令：")
    print("  :q                退出")
    print("  :port /dev/xxx    切换串口")
    print("  :hex true|false   切换十六进制模式")
    print(f"[INFO] 当前串口 {args.port}@{args.baud}, HEX 模式={hex_mode}")
    try:
        while True:
            line = input("> ").strip()
            if not line:
                continue
            if line == ":q":
                break
            if line.startswith(":port "):
                new_port = line.split(maxsplit=1)[1]
                new_ser = open_serial(new_port, args.baud, args.timeout)
                if new_ser:
                    ser.close()
                    ser = new_ser
                    print(f"[INFO] 已切换到 {new_port}")
                continue
            if line.startswith(":hex "):
                val = line.split(maxsplit=1)[1].lower()
                hex_mode = val in ("1", "true", "yes", "on")
                print(f"[INFO] HEX 模式={hex_mode}")
                continue

            payload = parse_hex_bytes(line) if hex_mode else line.encode("utf-8", errors="ignore")
            try:
                ser.write(payload)
                ser.flush()
                print(f"[TX] {len(payload)}B HEX:{binascii.hexlify(payload).decode()}")
            except serial.SerialException as e:
                print(f"[ERR] 写入失败: {e}", file=sys.stderr)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        ser.close()
        print("[INFO] 已退出")

if __name__ == "__main__":
    main()
    