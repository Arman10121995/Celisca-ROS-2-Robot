"""TrueColor screenshots may have row padding, pixel padding, or both."""
import struct

import pytest

from xwd_capture import decode_xwd

pytest.importorskip('PIL.Image')


def dump(bits, order, row):
    fields = [104, 7, 2, 24, 2, 2, 0, order, 32, order, 8, bits, 8, 5,
              0xff0000, 0xff00, 0xff, 8, 256, 1, 2, 2, 0, 0, 0]
    return struct.pack('>25I', *fields) + b'win\x00' + bytes(12) + row * 2


@pytest.mark.parametrize('bits, order, row', [
    (24, 0, [3, 2, 1, 6, 5, 4, 99, 99]),
    (24, 1, [1, 2, 3, 4, 5, 6, 99, 99]),
    (32, 0, [3, 2, 1, 99, 6, 5, 4, 99]),
    (32, 1, [99, 1, 2, 3, 99, 4, 5, 6]),
])
def test_capture_respects_bits_per_pixel_and_stride(bits, order, row):
    image = decode_xwd(dump(bits, order, bytes(row)))
    assert image.size == (2, 2)
    assert image.tobytes() == bytes([1, 2, 3, 4, 5, 6] * 2)


def test_capture_rejects_truncated_pixels_and_unsupported_format():
    with pytest.raises(ValueError, match='truncated'):
        decode_xwd(dump(24, 0, bytes(8))[:-1])
    with pytest.raises(ValueError, match='Unsupported'):
        decode_xwd(dump(16, 0, bytes(8)))
