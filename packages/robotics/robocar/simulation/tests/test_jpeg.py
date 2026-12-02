"""The integer baseline JPEG encoder, ``robocar_sim.jpeg`` (ADR-041).

The twin keys its cassettes by the hash of a request body that carries this
encoder's bytes, so the tests pin the bytes as well as their meaning. Where
Pillow is installed (the ``viz`` extra) the frames are also decoded, and the
entropy-coded scan is compared with libjpeg's own at the same quality: the
encoder follows libjpeg's integer DCT and rounding, so the two are identical.
"""

import io
import itertools
import subprocess
import sys

import numpy as np
import pytest

from robocar_sim import jpeg


def gradient(height: int = 240, width: int = 320) -> np.ndarray:
    y, x = np.mgrid[0:height, 0:width]
    img = ((x * 3 + y * 2) % 256).astype(np.uint8)
    img[40:90, 60:150] = 250
    return img


def markers(data: bytes) -> list[int]:
    """The marker codes before the scan, in order."""
    found = []
    i = 2
    while data[i] == 0xFF and data[i + 1] != 0xDA:
        found.append(data[i + 1])
        i += 2 + int.from_bytes(data[i + 2 : i + 4], "big")
    found.append(0xDA)
    return found


class TestTables:
    def test_the_ac_table_codes_every_baseline_symbol_once(self):
        expected = {0x00, 0xF0} | {r << 4 | s for r in range(16) for s in range(1, 11)}
        assert len(jpeg._AC_VALS) == sum(jpeg._AC_BITS) == 162
        assert set(jpeg._AC_VALS) == expected

    def test_the_chroma_ac_table_codes_every_baseline_symbol_once(self):
        expected = {0x00, 0xF0} | {r << 4 | s for r in range(16) for s in range(1, 11)}
        assert len(jpeg._CAC_VALS) == sum(jpeg._CAC_BITS) == 162
        assert set(jpeg._CAC_VALS) == expected

    def test_huffman_codes_are_prefix_free(self):
        for table in (jpeg._DC_CODES, jpeg._AC_CODES, jpeg._CDC_CODES, jpeg._CAC_CODES):
            words = sorted(
                format(code, f"0{length}b") for code, length in table.values()
            )
            assert all(not b.startswith(a) for a, b in itertools.pairwise(words))

    def test_zigzag_is_the_t81_order(self):
        assert jpeg.ZIGZAG[:10] == (0, 1, 8, 16, 9, 2, 3, 10, 17, 24)
        assert jpeg.ZIGZAG[-3:] == (55, 62, 63)
        assert sorted(jpeg.ZIGZAG) == list(range(64))

    def test_quality_scales_the_annex_k_table(self):
        assert np.array_equal(jpeg.quant_table(50), jpeg._LUMA_QUANT)
        assert jpeg.quant_table(100).max() == 1
        assert jpeg.quant_table(1).max() == 255
        assert jpeg.quant_table(50, chroma=True)[0, 0] == 17
        assert jpeg.quant_table(50, chroma=True)[7, 7] == 99
        for bad in (0, 101):
            with pytest.raises(ValueError):
                jpeg.quant_table(bad)


class TestTransform:
    def test_a_flat_block_has_only_a_dc_term(self):
        coef = jpeg.fdct(np.full((8, 8), 40, dtype=np.int64))
        # Scaled by 8: the DC term of a flat block is 8 * 8 * value.
        assert coef[0, 0] == 8 * 8 * 40
        assert np.count_nonzero(coef) == 1

    def test_quantization_rounds_half_away_from_zero(self):
        table = np.ones((8, 8), dtype=np.int64)
        coef = np.array([[12, -12, 11, -11, 4, -4, 3, -3]] * 8, dtype=np.int64)
        assert jpeg.quantize(coef, table)[0].tolist() == [2, -2, 1, -1, 1, -1, 0, 0]


class TestColour:
    def test_grey_converts_to_its_own_y_and_neutral_chroma(self):
        grey = np.arange(256, dtype=np.uint8)[:, None].repeat(3, axis=1)
        y, cb, cr = jpeg.rgb_to_ycbcr(grey)
        assert y.tolist() == list(range(256))
        assert set(cb.tolist()) == {128} and set(cr.tolist()) == {128}

    def test_primaries_convert_as_libjpeg_does(self):
        y, cb, cr = jpeg.rgb_to_ycbcr(
            np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], np.uint8)
        )
        assert y.tolist() == [76, 150, 29]
        assert cb.tolist() == [85, 44, 255]
        assert cr.tolist() == [255, 21, 107]

    def test_downsampling_alternates_its_rounding_bias(self):
        plane = np.array([[0, 1, 0, 1], [0, 1, 0, 1]])
        # Each 2x2 cell sums to 2: (2 + 1) >> 2 = 0, then (2 + 2) >> 2 = 1.
        assert jpeg.downsample_2x2(plane).tolist() == [[0, 1]]

    def test_the_stream_is_ycbcr_420(self):
        data = jpeg.encode_rgb(np.zeros((32, 48, 3), np.uint8))
        assert markers(data) == [0xE0, 0xDB, 0xDB, 0xC0, 0xC4, 0xC4, 0xC4, 0xC4, 0xDA]
        sof = data.index(b"\xff\xc0")
        assert data[sof + 9 : sof + 19] == bytes(
            (3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1)
        )

    def test_bad_colour_images_are_refused(self):
        for bad in (
            np.zeros((16, 16), np.uint8),
            np.zeros((16, 16, 4), np.uint8),
            np.zeros((16, 16, 3), np.int16),
            np.zeros((24, 16, 3), np.uint8),
        ):
            with pytest.raises(ValueError):
                jpeg.encode_rgb(bad)


class TestEncode:
    def test_the_stream_is_baseline_grayscale(self):
        data = jpeg.encode_gray(gradient(), 80)

        assert data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"
        assert markers(data) == [0xE0, 0xDB, 0xC0, 0xC4, 0xC4, 0xDA]
        sof = data.index(b"\xff\xc0")
        assert data[sof + 5 : sof + 9] == (240).to_bytes(2, "big") + (320).to_bytes(
            2, "big"
        )
        assert data[sof + 9] == 1  # one component

    def test_the_scan_is_byte_stuffed(self):
        data = jpeg.encode_gray(
            np.random.default_rng(3).integers(0, 256, (64, 64), np.uint8)
        )
        scan = data[data.index(b"\xff\xda") + 10 : -2]
        assert all(scan[i + 1] == 0 for i in range(len(scan) - 1) if scan[i] == 0xFF)

    def test_bad_images_are_refused(self):
        bad_images = (
            np.zeros((8, 8, 3), np.uint8),
            np.zeros((8, 8), np.int16),
            np.zeros((0, 8), np.uint8),
        )
        for bad in bad_images:
            with pytest.raises(ValueError):
                jpeg.encode_gray(bad)

    def test_bytes_match_across_processes_and_the_golden_digest(self):
        """A change to the encoder or its tables moves the digest, and with it
        every cassette key the twin records against a plant render."""
        digests = {
            subprocess.run(
                [sys.executable, "-c", GOLDEN_SCRIPT],
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            for _ in range(2)
        }
        assert digests == {GOLDEN_DIGEST}


GOLDEN_SCRIPT = """
import hashlib
import numpy as np
from robocar_sim.jpeg import encode_gray
y, x = np.mgrid[0:240, 0:320]
img = ((x * 3 + y * 2) % 256).astype(np.uint8)
img[40:90, 60:150] = 250
odd = np.random.default_rng(5).integers(0, 256, (17, 23), dtype=np.uint8)
h = hashlib.sha256()
for q in (15, 50, 80, 95):
    h.update(encode_gray(img, q))
    h.update(encode_gray(odd, q))
print(h.hexdigest())
"""

COLOUR_SCRIPT = """
import hashlib
import numpy as np
from robocar_sim.jpeg import encode_rgb
y, x = np.mgrid[0:240, 0:320]
img = np.stack([x * 255 // 319, y * 255 // 239, (x + y) % 256], axis=-1).astype(np.uint8)
img[40:90, 60:150] = (250, 30, 30)
h = hashlib.sha256()
for q in (15, 50, 80, 95):
    h.update(encode_rgb(img, q))
print(h.hexdigest())
"""
COLOUR_DIGEST = "1d8ae33c95673b32d1ab6e8c5b27f0936a1eea1c5a4c359c597f56014d7cc837"


def test_colour_bytes_match_across_processes_and_the_golden_digest():
    digests = {
        subprocess.run(
            [sys.executable, "-c", COLOUR_SCRIPT],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
        for _ in range(2)
    }
    assert digests == {COLOUR_DIGEST}


GOLDEN_DIGEST = "c8da84be81e210f8d953958d7c9ff8c2d4ba0cb790bef1c3c8211df2a0c1900c"


class TestAgainstLibjpeg:
    @pytest.fixture(autouse=True)
    def _pil(self):
        self.Image = pytest.importorskip("PIL.Image")

    def test_pillow_decodes_close_to_the_source(self):
        for img in (gradient(), gradient(17, 23)):
            decoded = np.asarray(self.Image.open(io.BytesIO(jpeg.encode_gray(img, 80))))
            assert decoded.shape == img.shape
            assert np.abs(decoded.astype(int) - img).mean() < 4

    @pytest.mark.parametrize("quality", [15, 50, 80, 95])
    def test_the_scan_equals_libjpeg_s(self, quality):
        img = np.random.default_rng(1).integers(0, 256, (48, 72), dtype=np.uint8)
        ours = jpeg.encode_gray(img, quality)
        buf = io.BytesIO()
        self.Image.fromarray(img).save(buf, "JPEG", quality=quality)
        theirs = buf.getvalue()
        assert ours[ours.index(b"\xff\xda") :] == theirs[theirs.index(b"\xff\xda") :]

    @pytest.mark.parametrize("quality", [15, 50, 80, 95])
    def test_the_colour_scan_equals_libjpeg_s_at_420(self, quality):
        img = np.random.default_rng(2).integers(0, 256, (48, 64, 3), dtype=np.uint8)
        ours = jpeg.encode_rgb(img, quality)
        buf = io.BytesIO()
        self.Image.fromarray(img).save(buf, "JPEG", quality=quality, subsampling=2)
        theirs = buf.getvalue()
        assert ours[ours.index(b"\xff\xda") :] == theirs[theirs.index(b"\xff\xda") :]

    def test_pillow_decodes_colour_close_to_the_source(self):
        y, x = np.mgrid[0:240, 0:320]
        img = np.stack([x * 255 // 319, y * 255 // 239, (x + y) % 256], -1).astype(
            np.uint8
        )
        decoded = np.asarray(self.Image.open(io.BytesIO(jpeg.encode_rgb(img, 80))))
        assert decoded.shape == img.shape
        assert np.abs(decoded.astype(int) - img).mean() < 3
