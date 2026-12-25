"""NUEPIACi serial helper. No COM port is opened unless --port is given."""
import argparse
import binascii
import struct
import time


def packet(kind, seq, data=b""):
    if len(data) > 64:
        raise ValueError("payload too long")
    body = struct.pack("<BBHB", 1, kind, seq & 65535, len(data)) + data
    return bytes.fromhex("A5 5A") + body + struct.pack("<H", binascii.crc_hqx(body, 65535))


def frames(buffer):
    while len(buffer) >= 9:
        if buffer[:3] != b"\xa5\x5a\x01" or buffer[6] > 64:
            del buffer[:1]
            continue
        end = buffer[6] + 7
        if len(buffer) < end + 2:
            break
        if binascii.crc_hqx(buffer[2:end], 65535) != struct.unpack_from("<H", buffer, end)[0]:
            del buffer[:1]
            continue
        yield buffer[3], struct.unpack_from("<H", buffer, 4)[0], bytes(buffer[7:end])
        del buffer[:end + 2]


def scenario():
    # Seconds, type, payload. The controller must ACK simulation before any action.
    yield 0, 1, bytes([3, 1])
    yield 0.20, 0x12, struct.pack("<Bhh", 1, 0, 0)
    for i in range(50):
        t = 0.25 + i * 0.05
        status = 1 if i < 5 else 2 if i < 12 or i >= 38 else 0
        yield t, 0x11, struct.pack("<HHBhh", 1, i, status, 350 if status else 0, 0)
        if status == 2 and i < 12:
            yield t, 0x10, struct.pack("<hhBH", 0, -400, 1, 1)
    yield 2.80, 0x13, struct.pack("<HBB", 1, 0, 1)
    yield 2.85, 0x22, bytes([1])
    yield 2.87, 0x14, struct.pack("<HBHB", 1, 0, 1, 0)
    yield 3.01, 0x14, struct.pack("<HBHB", 1, 0, 2, 1)
    yield 3.5, 0x13, struct.pack("<HBB", 1, 0, 2)
    yield 3.7, 2, b""


def monitor(dev, simulate):
    buf = bytearray()
    schedule = iter(scenario() if simulate else [])
    step = next(schedule, None)
    start = time.monotonic()
    seq = int(start * 1000) & 65535
    mode_seq = seq
    beat = 0.08
    active = False
    events = set()
    confirmed = False
    try:
        while True:
            elapsed = time.monotonic() - start
            buf.extend(dev.read(dev.in_waiting or 1))
            for kind, number, data in frames(buf):
                if kind == 0x82 and len(data) == 4:
                    request, orig, result = struct.unpack("<BHB", data)
                    print("ACK", request, orig, result)
                    if simulate and request == 1 and orig == mode_seq and not result:
                        active = True
                    if simulate and result:
                        raise SystemExit("Command rejected")
                elif kind == 0x80 and len(data) == 33:
                    print("mode=%d fault=%d head=%d claw=%d ir=%d" %
                          (data[0], int.from_bytes(data[2:4], "little"), *data[30:33]))
                    if simulate and active:
                        if data[0] == 3:
                            confirmed = True
                        elif confirmed:
                            raise SystemExit("Not in simulation")
                elif kind == 0x83 and len(data) == 36:
                    print("counts, delta", struct.unpack_from("<iihh", data),
                          "PC0", data[34], "calibrated", data[35])
                elif kind == 0x81 and len(data) == 5:
                    print("EVENT", struct.unpack("<HBBB", data))
                    if simulate and active:
                        events.add(data[3])
                        dev.write(packet(0x82, seq, struct.pack("<BHB", kind, number, 0)))
                        seq += 1
            if simulate and elapsed >= beat and active:
                dev.write(packet(3, seq))
                seq += 1
                beat = elapsed + 0.1
            if step and elapsed >= step[0]:
                if step[1] != 1 and not confirmed:
                    raise SystemExit("No simulation ACK")
                dev.write(packet(step[1], seq, step[2]))
                seq += 1
                step = next(schedule, None)
                if step is None:
                    if not {1, 4}.issubset(events):
                        raise SystemExit("Missing close/release event")
                    print("PASS simulation")
                    return
    finally:
        if simulate and active:
            dev.write(packet(2, seq))


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--port", help="USART1 COM port, monitor only by default")
    cli.add_argument("--simulate", action="store_true")
    cli.add_argument("--frame", nargs=3, metavar=("TYPE", "SEQ", "HEX"))
    args = cli.parse_args()
    if args.frame:
        kind, seq, data = args.frame
        print(packet(int(kind, 0), int(seq, 0), bytes.fromhex(data)).hex(" "))
    elif args.port:
        import serial
        with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.1) as dev:
            monitor(dev, args.simulate)
    else:
        for i, (delay, kind, data) in enumerate(scenario()):
            raw = packet(kind, i, data)
            assert list(frames(bytearray(raw))) == [(kind, i, data)]
            print(f"{delay:.2f}", raw.hex(" "))


if __name__ == "__main__":
    main()
