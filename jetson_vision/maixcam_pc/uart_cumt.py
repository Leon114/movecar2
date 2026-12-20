"""CUMT / XAUT bidirectional STM32 UART protocol for Jetson & MaixCAM (Python 3.6+).

Matches movecar2/vision.c exactly:
  - STM32 -> Vision (4 bytes): [0x66, unit, color_id, (unit + color_id) & 0xFF]
  - Vision -> STM32:
      0x01: 66 01 xH xL yH yL 77                          (turntable center)
      0x02: 66 02 cid xH xL yH yL 77                      (single color material)
      0x03: 66 03 x2H x2L y2H y2L dyH dyL 77              (3 rings center & tilt)
      0x08: 66 08 mxH mxL myH myL dyH dyL ord 77          (3 materials stack + order)
      0x09: 66 09 d0..d11 77                              (CUMT 12-digit task code, 15B)
"""
import os
import re
import struct

try:
    import termios
except ImportError:
    termios = None


# CUMT rules: 1=Red, 2=Blue, 3=Green
CUMT_COLOR_IDS = {'red': 1, 'blue': 2, 'green': 3}
CUMT_ID_TO_COLOR = {1: 'red', 2: 'blue', 3: 'green'}

# Legacy XAUT wire IDs (used when H7 vis_swap_bg=1)
XAUT_COLOR_IDS = {'red': 1, 'green': 2, 'blue': 3}
XAUT_ID_TO_COLOR = {1: 'red', 2: 'green', 3: 'blue'}

ORDER_CODES = {
    ('red', 'green', 'blue'): 1,
    ('red', 'blue', 'green'): 2,
    ('green', 'red', 'blue'): 3,
    ('green', 'blue', 'red'): 4,
    ('blue', 'red', 'green'): 5,
    ('blue', 'green', 'red'): 6,
}

CUMT_QR_RE = re.compile(r'^([123]{3})\+([123]{3})\+([123]{3})\+([123]{3})$')
XAUT_QR_RE = re.compile(r'^([123]{3})\+([123]{3})$')


def _is_perm3(group_str):
    return len(group_str) == 3 and set(group_str) == {'1', '2', '3'}


def parse_cumt_qr(text):
    """Validate and return 12 ints for CUMT 'XXX+XXX+XXX+XXX', or None."""
    if not text:
        return None
    cleaned = text.strip().replace(' ', '')
    m = CUMT_QR_RE.match(cleaned)
    if not m:
        return None
    groups = m.groups()
    if not all(_is_perm3(g) for g in groups):
        return None
    digits = [int(ch) for g in groups for ch in g]
    return digits, cleaned


def parse_legacy_qr(text):
    """Fallback for 6-digit 'XXX+XXX' test QR codes."""
    if not text:
        return None
    cleaned = text.strip().replace(' ', '')
    m = XAUT_QR_RE.match(cleaned)
    if not m:
        return None
    groups = m.groups()
    if not all(_is_perm3(g) for g in groups):
        return None
    digits = [int(ch) for g in groups for ch in g]
    return digits, cleaned


def encode_turntable(x, y):
    x = max(0, min(65535, int(x)))
    y = max(0, min(65535, int(y)))
    return struct.pack('>BBHHB', 0x66, 0x01, x, y, 0x77)


def encode_material(color_name, x, y, wire_cumt_ids=False):
    table = CUMT_COLOR_IDS if wire_cumt_ids else XAUT_COLOR_IDS
    if color_name not in table:
        raise ValueError('Unknown color: %r' % (color_name,))
    x = max(0, min(65535, int(x)))
    y = max(0, min(65535, int(y)))
    return struct.pack('>BBBHHB', 0x66, 0x02, table[color_name], x, y, 0x77)


def encode_rings(circles_6):
    """circles_6 = [x1, y1, x2, y2, x3, y3] sorted left-to-right."""
    if not circles_6 or len(circles_6) != 6:
        raise ValueError('Expected 6 ints for 3 rings')
    x1, y1, x2, y2, x3, y3 = [int(v) for v in circles_6]
    dy = max(-32768, min(32767, y1 - y3))
    return struct.pack('>BBHHhB', 0x66, 0x03, x2, y2, dy, 0x77)


def encode_stack_materials(colors_dict):
    """Requires all 3 colors ('red','green','blue') detected; sorts left-to-right."""
    pts = []
    for name in ('red', 'green', 'blue'):
        c = colors_dict.get(name)
        if c is None or len(c) != 2:
            return None, None
        pts.append((int(c[0]), int(c[1]), name))
    pts.sort(key=lambda item: item[0])
    left_pt, mid_pt, right_pt = pts[0], pts[1], pts[2]
    dy = max(-32768, min(32767, left_pt[1] - right_pt[1]))
    order_tuple = (left_pt[2], mid_pt[2], right_pt[2])
    ord_code = ORDER_CODES.get(order_tuple, 0)
    pkt = struct.pack('>BBHHhBB', 0x66, 0x08, mid_pt[0], mid_pt[1], dy, ord_code, 0x77)
    info = {
        'center': [mid_pt[0], mid_pt[1]],
        'tilt_dy': dy,
        'order_code': ord_code,
        'order_names': list(order_tuple),
    }
    return pkt, info


def encode_qr(text):
    parsed = parse_cumt_qr(text)
    if parsed is not None:
        digits, canonical = parsed
        return bytes([0x66, 0x09] + digits + [0x77]), canonical
    legacy = parse_legacy_qr(text)
    if legacy is not None:
        digits, canonical = legacy
        return bytes([0x66, 0x09] + digits + [0x77]), canonical
    return None, None


class Stm32UartLink(object):
    """Zero-dependency POSIX termios bidirectional UART link to STM32H7 (USART3)."""

    def __init__(self, device, baud=115200, wire_cumt_ids=False):
        if termios is None:
            raise RuntimeError('POSIX termios unavailable on this OS')
        self.device = device
        self.baud = int(baud)
        self.wire_cumt_ids = bool(wire_cumt_ids)
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._configure()
        self._rx_buf = bytearray()

    def _configure(self):
        baud_const = getattr(termios, 'B%d' % self.baud, None)
        if baud_const is None:
            raise ValueError('Unsupported baudrate: %d' % self.baud)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB))
        if hasattr(termios, 'CRTSCTS'):
            attrs[2] &= ~termios.CRTSCTS
        attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[3] = 0
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def send_packet(self, payload):
        if self.fd is None or not payload:
            return
        os.write(self.fd, payload)

    def poll_mode_command(self):
        """Read non-blocking STM32 -> Vision 4-byte command: [0x66, unit, cid, sum].
        Returns (unit, color_name_or_None) if a valid command arrived, else None.
        """
        if self.fd is None:
            return None
        try:
            chunk = os.read(self.fd, 64)
            if chunk:
                self._rx_buf.extend(chunk)
        except BlockingIOError:
            pass
        except OSError:
            return None

        latest = None
        while len(self._rx_buf) >= 4:
            if self._rx_buf[0] != 0x66:
                del self._rx_buf[0]
                continue
            unit = self._rx_buf[1]
            cid = self._rx_buf[2]
            chk = self._rx_buf[3]
            if ((unit + cid) & 0xFF) == chk or (unit in (0x00, 0x09) and chk == 0x00):
                table = CUMT_ID_TO_COLOR if self.wire_cumt_ids else XAUT_ID_TO_COLOR
                latest = (unit, table.get(cid))
                del self._rx_buf[:4]
            else:
                del self._rx_buf[0]
        return latest

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None
