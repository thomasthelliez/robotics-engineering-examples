from collections import Counter
from zlib import crc32

MAX_PAYLOAD = 64
MAX_RAW = 2 + MAX_PAYLOAD + 4
MAX_ENCODED = MAX_RAW + 1  # This example stays below 254 raw bytes.


def encode(raw):
    if len(raw) >= 254:
        raise ValueError("short-frame encoder only")
    return b"".join(bytes([len(run) + 1]) + run
                    for run in raw.split(b"\x00"))


def decode(encoded):
    if not 1 <= len(encoded) <= MAX_ENCODED or 0 in encoded:
        raise ValueError("encoded size or embedded delimiter")
    raw = bytearray()
    i = 0
    while i < len(encoded):
        end = i + encoded[i]
        if end > len(encoded):
            raise ValueError("truncated COBS block")
        raw.extend(encoded[i + 1:end])
        i = end
        if i < len(encoded):
            raw.append(0)
    return bytes(raw)


def frame(payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = bytes([1, len(payload)]) + payload
    return encode(body + crc32(body).to_bytes(4, "little")) + b"\x00"


def validate(encoded):
    raw = decode(encoded)
    if not 6 <= len(raw) <= MAX_RAW:
        raise ValueError("raw size")
    body, check = raw[:-4], raw[-4:]
    if crc32(body) != int.from_bytes(check, "little"):
        raise ValueError("CRC")
    if body[0] != 1 or body[1] != len(body) - 2:
        raise ValueError("version or length")
    return body[2:]


class Receiver:
    def __init__(self, deadline=0.050):
        self.deadline = deadline
        self.buf = bytearray()
        self.started = None
        self.dropping = True  # Startup may be in the middle of a frame.
        self.errors = Counter()

    def discard(self, reason):
        self.errors[reason] += 1
        self.buf.clear()
        self.started = None
        self.dropping = True

    def feed(self, chunk, now):
        # Caller supplies monotonic seconds, even for an empty read.
        if self.started is not None and now - self.started >= self.deadline:
            self.discard("deadline")
        accepted = []
        for byte in chunk:
            if byte == 0:
                if not self.dropping and self.buf:
                    try:
                        accepted.append(validate(bytes(self.buf)))
                    except ValueError as error:
                        self.errors[str(error)] += 1
                self.buf.clear()
                self.started = None
                self.dropping = False
            elif self.dropping:
                continue
            elif len(self.buf) == MAX_ENCODED:
                self.discard("oversize")
            else:
                if self.started is None:
                    self.started = now
                self.buf.append(byte)
        return accepted


if __name__ == "__main__":
    a, b, c = frame(b"A\x00B"), frame(b"second"), frame(b"third")
    stream = b"\x00" + a + b
    for split in range(len(stream) + 1):
        rx = Receiver()
        got = rx.feed(stream[:split], 0.0)
        got += rx.feed(stream[split:], 0.001)
        assert got == [b"A\x00B", b"second"]
    rx = Receiver()
    # Lost delimiter merges two candidates; the third is recoverable.
    assert rx.feed(b"\x00" + a[:-1] + b + c, 0.0) == [b"third"]
    rx = Receiver()
    assert rx.feed(b"\x00" + a[:3], 0.0) == []
    assert rx.feed(b"", 0.050) == []
    assert rx.errors["deadline"] == 1
    assert rx.feed(a[3:] + b, 0.051) == [b"second"]
    rx = Receiver()
    assert rx.feed(b"\x00" + b"x" * 1000, 0.0) == []
    assert len(rx.buf) == 0 and rx.dropping
    assert rx.feed(b"\x00" + c, 0.001) == [b"third"]
    print(f"PASS: {len(stream) + 1} read splits; delimiter, deadline, overflow recovery")
