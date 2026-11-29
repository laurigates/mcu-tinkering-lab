"""A baseline grayscale JPEG encoder in numpy, integer arithmetic throughout.

The behaviour twin sends the planner a JPEG of the plant's render, and its
cassettes are keyed by the hash of the request body that carries it
(ADR-041). The bytes therefore have to be the same on every machine. Pillow
would add a core dependency (the plant's environment stays light, ADR-036
section 3), and a float DCT depends on the platform's ``cos``. This encoder
uses IJG's integer DCT (``jfdctint.c``, the "slow-but-accurate" LL&M
algorithm), sign-symmetric integer quantization and the standard Huffman
tables of ITU-T T.81 Annex K, so every step is exact integer arithmetic.

One component, 8-bit, 4:0:0, baseline sequential, with a JFIF APP0 header.
"""

from __future__ import annotations

import numpy as np

# ITU-T T.81 Annex K, table K.1: the luminance quantization table, natural order.
_LUMA_QUANT = np.array(
    [
        [16, 11, 10, 16, 24, 40, 51, 61],
        [12, 12, 14, 19, 26, 58, 60, 55],
        [14, 13, 16, 24, 40, 57, 69, 56],
        [14, 17, 22, 29, 51, 87, 80, 62],
        [18, 22, 37, 56, 68, 109, 103, 77],
        [24, 35, 55, 64, 81, 104, 113, 92],
        [49, 64, 78, 87, 103, 121, 120, 101],
        [72, 92, 95, 98, 112, 100, 103, 99],
    ],
    dtype=np.int64,
)

# Annex K.3, tables K.3 and K.5: the luminance DC and AC Huffman tables, as the
# count of codes of each length 1..16 and the symbols in code order.
_DC_BITS = (0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0)
_DC_VALS = tuple(range(12))
_AC_BITS = (0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D)
_AC_VALS = (
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
)  # fmt: skip


def _zigzag() -> tuple[int, ...]:
    """The natural-order index of each zig-zag position (T.81 figure A.6)."""
    order = sorted(
        ((r, c) for r in range(8) for c in range(8)),
        key=lambda rc: (rc[0] + rc[1], rc[0] if (rc[0] + rc[1]) % 2 else rc[1]),
    )
    return tuple(r * 8 + c for r, c in order)


ZIGZAG = _zigzag()


def _codes(bits: tuple[int, ...], vals: tuple[int, ...]) -> dict[int, tuple[int, int]]:
    """Symbol -> (code, length), generated as in T.81 Annex C."""
    table: dict[int, tuple[int, int]] = {}
    code = 0
    k = 0
    for length, count in enumerate(bits, start=1):
        for _ in range(count):
            table[vals[k]] = (code, length)
            code += 1
            k += 1
        code <<= 1
    return table


_DC_CODES = _codes(_DC_BITS, _DC_VALS)
_AC_CODES = _codes(_AC_BITS, _AC_VALS)

# jfdctint.c's fixed-point constants (CONST_BITS 13) and pass scaling.
_CONST_BITS = 13
_PASS1_BITS = 2
_FIX_0_298631336 = 2446
_FIX_0_390180644 = 3196
_FIX_0_541196100 = 4433
_FIX_0_765366865 = 6270
_FIX_0_899976223 = 7373
_FIX_1_175875602 = 9633
_FIX_1_501321110 = 12299
_FIX_1_847759065 = 15137
_FIX_1_961570560 = 16069
_FIX_2_053119869 = 16819
_FIX_2_562915447 = 20995
_FIX_3_072711026 = 25172


def quant_table(quality: int) -> np.ndarray:
    """The luminance table scaled for an IJG quality of 1..100, natural order."""
    if not 1 <= quality <= 100:
        raise ValueError(f"quality must be 1..100, got {quality}")
    scale = 5000 // quality if quality < 50 else 200 - 2 * quality
    return np.clip((_LUMA_QUANT * scale + 50) // 100, 1, 255)


def _descale(x: np.ndarray, n: int) -> np.ndarray:
    return (x + (1 << (n - 1))) >> n


def _fdct_pass(d: list[np.ndarray], first: bool) -> list[np.ndarray]:
    """One 1-D pass of jfdctint.c over eight int64 arrays, one per sample."""
    tmp0, tmp7 = d[0] + d[7], d[0] - d[7]
    tmp1, tmp6 = d[1] + d[6], d[1] - d[6]
    tmp2, tmp5 = d[2] + d[5], d[2] - d[5]
    tmp3, tmp4 = d[3] + d[4], d[3] - d[4]

    tmp10, tmp13 = tmp0 + tmp3, tmp0 - tmp3
    tmp11, tmp12 = tmp1 + tmp2, tmp1 - tmp2
    odd_shift = _CONST_BITS - _PASS1_BITS if first else _CONST_BITS + _PASS1_BITS

    out: list[np.ndarray] = [np.empty(0, dtype=np.int64)] * 8
    if first:
        out[0] = (tmp10 + tmp11) << _PASS1_BITS
        out[4] = (tmp10 - tmp11) << _PASS1_BITS
    else:
        out[0] = _descale(tmp10 + tmp11, _PASS1_BITS)
        out[4] = _descale(tmp10 - tmp11, _PASS1_BITS)
    z1 = (tmp12 + tmp13) * _FIX_0_541196100
    out[2] = _descale(z1 + tmp13 * _FIX_0_765366865, odd_shift)
    out[6] = _descale(z1 - tmp12 * _FIX_1_847759065, odd_shift)

    z1 = tmp4 + tmp7
    z2 = tmp5 + tmp6
    z3 = tmp4 + tmp6
    z4 = tmp5 + tmp7
    z5 = (z3 + z4) * _FIX_1_175875602
    tmp4 = tmp4 * _FIX_0_298631336
    tmp5 = tmp5 * _FIX_2_053119869
    tmp6 = tmp6 * _FIX_3_072711026
    tmp7 = tmp7 * _FIX_1_501321110
    z1 = z1 * -_FIX_0_899976223
    z2 = z2 * -_FIX_2_562915447
    z3 = z3 * -_FIX_1_961570560 + z5
    z4 = z4 * -_FIX_0_390180644 + z5
    out[7] = _descale(tmp4 + z1 + z3, odd_shift)
    out[5] = _descale(tmp5 + z2 + z4, odd_shift)
    out[3] = _descale(tmp6 + z2 + z3, odd_shift)
    out[1] = _descale(tmp7 + z1 + z4, odd_shift)
    return out


def fdct(blocks: np.ndarray) -> np.ndarray:
    """jfdctint.c on (..., 8, 8) level-shifted samples; the result is scaled by 8."""
    b = blocks.astype(np.int64)
    rows = _fdct_pass([b[..., :, x] for x in range(8)], first=True)
    b = np.stack(rows, axis=-1)  # (..., y, u)
    cols = _fdct_pass([b[..., y, :] for y in range(8)], first=False)
    return np.stack(cols, axis=-2)  # (..., v, u)


def quantize(coef: np.ndarray, table: np.ndarray) -> np.ndarray:
    """jcdctmgr.c's sign-symmetric rounding of fdct() output by ``table * 8``."""
    divisor = table.astype(np.int64) * 8
    magnitude = (np.abs(coef) + (divisor >> 1)) // divisor
    return np.where(coef < 0, -magnitude, magnitude)


class _BitWriter:
    def __init__(self) -> None:
        self.out = bytearray()
        self._acc = 0
        self._n = 0

    def write(self, code: int, length: int) -> None:
        self._acc = (self._acc << length) | code
        self._n += length
        while self._n >= 8:
            self._n -= 8
            byte = (self._acc >> self._n) & 0xFF
            self.out.append(byte)
            if byte == 0xFF:
                self.out.append(0x00)  # byte stuffing, T.81 F.1.2.3
        self._acc &= (1 << self._n) - 1

    def flush(self) -> bytes:
        if self._n:
            self.write((1 << (8 - self._n)) - 1, 8 - self._n)  # pad with ones
        return bytes(self.out)


def _magnitude(value: int) -> tuple[int, int]:
    """(size category, the low ``size`` bits) of a coefficient, T.81 F.1.2.1."""
    size = abs(value).bit_length()
    bits = value if value >= 0 else value + (1 << size) - 1
    return size, bits


def _segment(marker: int, payload: bytes) -> bytes:
    return bytes((0xFF, marker)) + (len(payload) + 2).to_bytes(2, "big") + payload


def _dht(cls_id: int, bits: tuple[int, ...], vals: tuple[int, ...]) -> bytes:
    return _segment(0xC4, bytes((cls_id,)) + bytes(bits) + bytes(vals))


def encode_gray(image: np.ndarray, quality: int = 80) -> bytes:
    """Encode a (height, width) uint8 image as a baseline grayscale JPEG.

    A side that is not a multiple of 8 is padded by repeating the last row or
    column, as libjpeg does. The same pixels and quality give the same bytes.
    """
    img = np.asarray(image)
    if img.ndim != 2 or img.dtype != np.uint8:
        raise ValueError("image must be a 2-D uint8 array")
    height, width = img.shape
    if not (0 < height < 65536 and 0 < width < 65536):
        raise ValueError(f"image size {width}x{height} out of range")
    table = quant_table(quality)

    padded = np.pad(img, ((0, -height % 8), (0, -width % 8)), mode="edge")
    by, bx = padded.shape[0] // 8, padded.shape[1] // 8
    blocks = padded.reshape(by, 8, bx, 8).swapaxes(1, 2).astype(np.int64) - 128
    coef = quantize(fdct(blocks), table).reshape(by * bx, 64)[:, ZIGZAG]

    writer = _BitWriter()
    previous_dc = 0
    for block in coef.tolist():
        diff = block[0] - previous_dc
        previous_dc = block[0]
        size, bits = _magnitude(diff)
        writer.write(*_DC_CODES[size])
        if size:
            writer.write(bits, size)
        run = 0
        for value in block[1:]:
            if value == 0:
                run += 1
                continue
            while run > 15:
                writer.write(*_AC_CODES[0xF0])  # ZRL: sixteen zeros
                run -= 16
            size, bits = _magnitude(value)
            writer.write(*_AC_CODES[(run << 4) | size])
            writer.write(bits, size)
            run = 0
        if run:
            writer.write(*_AC_CODES[0x00])  # EOB
    scan = writer.flush()

    jfif = b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    dqt = bytes((0x00,)) + bytes(int(v) for v in table.reshape(64)[list(ZIGZAG)])
    sof = (
        bytes((8,)) + height.to_bytes(2, "big") + width.to_bytes(2, "big") + bytes((1, 1, 0x11, 0))
    )
    sos = bytes((1, 1, 0x00, 0, 63, 0))
    return b"".join(
        (
            b"\xff\xd8",
            _segment(0xE0, jfif),
            _segment(0xDB, dqt),
            _segment(0xC0, sof),
            _dht(0x00, _DC_BITS, _DC_VALS),
            _dht(0x10, _AC_BITS, _AC_VALS),
            _segment(0xDA, sos),
            scan,
            b"\xff\xd9",
        )
    )
