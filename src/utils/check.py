#!/usr/bin/env python3
import serial, time, binascii, sys

PORT = "/dev/rfcomm1"
BAUD = 460800

def read_exact(ser, n, timeout=2.0):
    buf = b""
    t0 = time.time()
    while len(buf) < n and (time.time() - t0) < timeout:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf += chunk
    return buf

def drain_input(ser, idle_ms=200, max_ms=2000):
    # 连续 idle_ms 毫秒都无新数据则认为清空完成，最多等 max_ms
    deadline = time.time() + max_ms/1000.0
    empty_since = None
    while time.time() < deadline:
        d = ser.read(512)
        if d:
            empty_since = None
            continue
        if empty_since is None:
            empty_since = time.time()
        elif (time.time() - empty_since) * 1000 >= idle_ms:
            break

def get_device_info(ser):
    # 1) 停扫
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    ser.write(b"\xA5\x25")  # stop
    ser.flush()
    time.sleep(0.1)

    # 2) 彻底清空旧数据（把残留扫描/噪声读光）
    drain_input(ser, idle_ms=200, max_ms=2000)
    ser.reset_input_buffer()

    # 3) 发 getDeviceInfo
    ser.write(b"\xA5\x50")
    ser.flush()

    # 4) 读取 7 字节描述头 + 20 字节负载（读满为止）
    hdr = read_exact(ser, 7, timeout=2.0)
    print("HDR:", binascii.hexlify(hdr))
    if len(hdr) != 7 or hdr[:2] != b"\xA5\x5A":
        print("unexpected header")
        return

    payload_len = int.from_bytes(hdr[2:6], "little")  # 0x14 = 20
    mode = hdr[6]
    print(f"LEN={payload_len} MODE=0x{mode:02x}")

    payload = read_exact(ser, payload_len, timeout=2.0)
    print("PAY:", binascii.hexlify(payload), "len=", len(payload))
    if len(payload) == 20:
        model = payload[0]
        fw_minor = payload[1]
        fw_major = payload[2]
        hw = payload[3]
        sn = payload[4:]
        print(f"Model={model} FW={fw_major}.{fw_minor} HW={hw} SN={binascii.hexlify(sn).decode()}")

def main():
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.2,
                            xonxoff=False, rtscts=False, write_timeout=1.0)
    except serial.SerialException as e:
        print(f"open fail: {e}", file=sys.stderr); sys.exit(2)

    time.sleep(0.2)
    try:
        get_device_info(ser)
    finally:
        ser.close()

if __name__ == "__main__":
    main()
