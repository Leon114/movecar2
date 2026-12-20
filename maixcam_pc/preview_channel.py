"""One shared-memory RGB frame; a slow viewer never queues camera frames."""
from dataclasses import dataclass
from multiprocessing import shared_memory
import struct

MAX_WIDTH, MAX_HEIGHT = 640, 480
PIXELS_OFFSET = 128
CAPACITY = PIXELS_OFFSET + MAX_WIDTH * MAX_HEIGHT * 3
VERSION = struct.Struct('<Q')
METADATA = struct.Struct('<IIQiiQ')
TARGET_NAMES = ('red', 'green', 'blue', 'ring1', 'ring2', 'ring3')
TARGETS = struct.Struct('<12i')


def detection_targets(detections):
    """Coordinates for one result; ring numbers denote left-to-right order."""
    targets = []
    for name, center in detections.get('colors', {}).items():
        if name in TARGET_NAMES[:3] and center is not None:
            targets.append((name, int(center[0]), int(center[1])))
    circles = detections.get('circles')
    if circles is not None and len(circles) == 6:
        targets.extend(('ring%d' % (i + 1), int(circles[i*2]), int(circles[i*2+1]))
                       for i in range(3))
    return tuple(targets)


@dataclass(frozen=True)
class PreviewFrame:
    generation: int
    width: int
    height: int
    seq: int
    x: int
    y: int
    received_ns: int
    rgb: bytes
    targets: tuple = ()

    @property
    def center(self):
        return (self.x, self.y) if self.x >= 0 and self.y >= 0 else None


class PreviewChannel:
    def __init__(self, name=None, enabled=True):
        self.owner = name is None
        self.memory = shared_memory.SharedMemory(name=name, create=self.owner,
                                                 size=CAPACITY if self.owner else 0)
        if self.owner:
            self.memory.buf[:PIXELS_OFFSET] = bytes(PIXELS_OFFSET)
            self.enabled = enabled

    @property
    def name(self):
        return self.memory.name

    @property
    def enabled(self):
        return bool(self.memory.buf[0])

    @enabled.setter
    def enabled(self, value):
        self.memory.buf[0] = int(bool(value))

    def publish(self, rgb, width, height, seq, center, received_ns, targets=None):
        if not self.enabled:
            return False
        if not (0 < width <= MAX_WIDTH and 0 < height <= MAX_HEIGHT) or len(rgb) != width * height * 3:
            raise ValueError('Invalid preview dimensions or pixel size')
        x, y = center if center is not None else (-1, -1)
        if center is not None and not (0 <= x < width and 0 <= y < height):
            raise ValueError('Preview center outside image')
        points = dict((name, (tx, ty)) for name, tx, ty in targets) if targets is not None else {}
        if targets is None and center is not None:
            points['green'] = (x, y)
        coordinates = []
        for name in TARGET_NAMES:
            tx, ty = points.get(name, (-1, -1))
            if (tx, ty) != (-1, -1) and not (0 <= tx < width and 0 <= ty < height):
                raise ValueError('Preview target outside image')
            coordinates.extend((tx, ty))
        version = (seq + 1) * 2
        # Windows x64: aligned version word guards the metadata + pixel copy.
        VERSION.pack_into(self.memory.buf, 8, version - 1)
        METADATA.pack_into(self.memory.buf, 16, width, height, seq, x, y, received_ns)
        TARGETS.pack_into(self.memory.buf, 48, *coordinates)
        self.memory.buf[PIXELS_OFFSET:PIXELS_OFFSET + len(rgb)] = rgb
        VERSION.pack_into(self.memory.buf, 8, version)
        return True

    def read(self, after_generation=0):
        first = VERSION.unpack_from(self.memory.buf, 8)[0]
        if not first or first % 2 or first == after_generation:
            return None
        width, height, seq, x, y, received_ns = METADATA.unpack_from(self.memory.buf, 16)
        coordinates = TARGETS.unpack_from(self.memory.buf, 48)
        if not (0 < width <= MAX_WIDTH and 0 < height <= MAX_HEIGHT):
            return None
        rgb = bytes(self.memory.buf[PIXELS_OFFSET:PIXELS_OFFSET + width * height * 3])
        if VERSION.unpack_from(self.memory.buf, 8)[0] != first:
            return None
        targets = tuple((name, coordinates[i*2], coordinates[i*2+1])
                        for i, name in enumerate(TARGET_NAMES) if coordinates[i*2] >= 0)
        return PreviewFrame(first, width, height, seq, x, y, received_ns, rgb, targets)

    def close(self):
        if getattr(self, '_closed', False):
            return
        self._closed = True
        self.memory.close()
        if self.owner:
            try:
                self.memory.unlink()
            except FileNotFoundError:
                pass
