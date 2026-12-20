"""XAUT unit-2 color-center wire format, shared without hardware dependencies.

Matches TransportCAR_OSS_1.0.py unit == 2 and visual_identity.c case 2.
No sequence number, checksum, no-target flag or MCU ACK exists in this format.
"""
COLOR_IDS = {'red': 1, 'green': 2, 'blue': 3}
PACKET_SIZE = 15


def encode_center(color, center):
    if color not in COLOR_IDS:
        raise ValueError('Unsupported color')
    if not isinstance(center, (list, tuple)) or len(center) != 2:
        raise ValueError('Expected [x, y]')
    x, y = center
    if any(type(value) is not int or not 0 <= value <= 65535 for value in (x, y)):
        raise ValueError('Coordinates must be unsigned 16-bit integers')
    return bytes([0x66, 2, COLOR_IDS[color], x >> 8, x & 255,
                  y >> 8, y & 255, 0x77] + [0] * 7)


def decode_center(packet):
    if len(packet) != PACKET_SIZE or packet[:2] != b'\x66\x02' or packet[7] != 0x77:
        raise ValueError('Invalid XAUT unit-2 packet')
    if packet[2] not in COLOR_IDS.values():
        raise ValueError('Invalid color id')
    return {'color_id': packet[2], 'x': (packet[3] << 8) | packet[4],
            'y': (packet[5] << 8) | packet[6]}
