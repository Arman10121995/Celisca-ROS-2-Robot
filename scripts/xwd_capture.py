"""X11 screenshots for the GUI qualification scripts."""
import struct
import subprocess


def decode_xwd(data):
    """Decode packed TrueColor XWD pixels with the server's actual row stride."""
    from PIL import Image

    if len(data) < 100:
        raise ValueError('Truncated XWD header')
    fields = struct.unpack_from('>25I', data)
    header, version, fmt, _, width, height, xoffset, order = fields[:8]
    bits, stride, visual, red, green, blue = fields[11:17]
    offset = header + 12 * fields[19]
    if (version != 7 or fmt != 2 or xoffset or order not in (0, 1)
            or bits not in (24, 32) or visual not in (4, 5)
            or (red, green, blue) != (0xff0000, 0xff00, 0xff)):
        raise ValueError('Unsupported XWD pixel format')
    if (header < 100 or not width or not height or stride < width * (bits // 8)
            or offset + stride * height > len(data)):
        raise ValueError('Invalid XWD dimensions or truncated pixels')
    # Xvfb on the Jetson packs BGR pixels into rows padded to 4 * width.
    # The stride alone cannot distinguish that from 32-bit BGRX.
    mode = {24: ('BGR', 'RGB'), 32: ('BGRX', 'XRGB')}[bits][order]
    return Image.frombytes('RGB', (width, height), data[offset:], 'raw', mode, stride, 1)


def screenshot(path):
    data = subprocess.run(['xwd', '-root', '-silent'], check=True, capture_output=True).stdout
    decode_xwd(data).save(path)
