"""Split a vocoder bitstream into modem frames and put it back.

Frame layout: 2 byte sequence number, 1 byte payload length, payload, 2 byte CRC16 CCITT
over everything before it. The receiver drops bad frames and reports the gaps.
"""
import struct
import sys

PAYLOAD = 32


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack(stream, payload=PAYLOAD):
    frames = []
    for seq, off in enumerate(range(0, len(stream), payload)):
        chunk = stream[off:off + payload]
        head = struct.pack(">HB", seq & 0xFFFF, len(chunk)) + chunk
        frames.append(head + struct.pack(">H", crc16(head)))
    return frames


def unpack(frames):
    """Returns the stream and the list of missing or bad sequence numbers."""
    good = {}
    bad = 0
    for f in frames:
        if len(f) < 5 or crc16(f[:-2]) != struct.unpack(">H", f[-2:])[0]:
            bad += 1
            continue
        seq, n = struct.unpack(">HB", f[:3])
        good[seq] = f[3:3 + n]
    top = max(good) + 1 if good else 0
    missing = [s for s in range(top) if s not in good]
    return b"".join(good.get(s, b"") for s in range(top)), missing, bad


def selftest():
    import os
    data = os.urandom(1000)
    frames = pack(data)
    out, missing, bad = unpack(frames)
    assert out == data and not missing and not bad
    flipped = bytearray(frames[3])
    flipped[5] ^= 1
    out, missing, bad = unpack(frames[:3] + [bytes(flipped)] + frames[4:])
    assert missing == [3] and bad == 1
    print("vframes selftest PASS frames=%d" % len(frames))


if __name__ == "__main__":
    if sys.argv[1:] == ["selftest"]:
        selftest()
