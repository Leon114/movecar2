"""One latest RGB frame in Linux tmpfs; flock makes ARM64 access coherent."""
from collections import namedtuple
from contextlib import contextmanager
import fcntl
import mmap
import os
from pathlib import Path
import stat
import struct
import tempfile

MAX_WIDTH, MAX_HEIGHT = 640, 480
PIXELS_OFFSET = 128
CAPACITY = PIXELS_OFFSET + MAX_WIDTH * MAX_HEIGHT * 3
VERSION = struct.Struct('<Q')
METADATA = struct.Struct('<IIQiiQ')
TARGET_NAMES = ('red', 'green', 'blue', 'ring1', 'ring2', 'ring3')
TARGETS = struct.Struct('<12i')


def detection_targets(detections):
    targets = []
    for name, center in detections.get('colors', {}).items():
        if name in TARGET_NAMES[:3] and center is not None:
            targets.append((name, int(center[0]), int(center[1])))
    circles = detections.get('circles')
    if circles is not None and len(circles) == 6:
        targets.extend(('ring%d' % (i + 1), int(circles[i*2]), int(circles[i*2+1]))
                       for i in range(3))
    return tuple(targets)


class PreviewFrame(namedtuple('PreviewFrameBase',
                             'generation width height seq x y received_ns rgb targets')):
    __slots__ = ()

    @property
    def center(self):
        return (self.x, self.y) if self.x >= 0 and self.y >= 0 else None


PreviewFrame.__new__.__defaults__ = ((),)


class PreviewChannel:
    def __init__(self, name=None, enabled=True):
        self.owner = name is None
        self._closed = False
        if self.owner:
            self.fd, self.name = tempfile.mkstemp(prefix='jetson-vision-', dir='/dev/shm')
            os.ftruncate(self.fd, CAPACITY)
        else:
            path = Path(name)
            if path.parent != Path('/dev/shm') or not path.name.startswith('jetson-vision-'):
                raise ValueError('Unexpected preview region path')
            self.name = str(path)
            self.fd = os.open(self.name, os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0))
        try:
            info = os.fstat(self.fd)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_size != CAPACITY:
                raise ValueError('Invalid preview region')
            self.buf = mmap.mmap(self.fd, CAPACITY)
            if self.owner:
                self.buf[:PIXELS_OFFSET] = bytes(PIXELS_OFFSET)
                self.enabled = enabled
        except BaseException:
            os.close(self.fd)
            if self.owner:
                os.unlink(self.name)
            raise

    @contextmanager
    def locked(self, exclusive=False):
        fcntl.flock(self.fd, fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH)
        try:
            yield
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    @property
    def enabled(self):
        with self.locked():
            return bool(self.buf[0])

    @enabled.setter
    def enabled(self, value):
        with self.locked(True):
            self.buf[0] = int(bool(value))

    def publish(self, rgb, width, height, seq, center, received_ns, targets=None):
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
        with self.locked(True):
            if not self.buf[0]:
                return False
            version = (seq + 1) * 2
            VERSION.pack_into(self.buf, 8, version - 1)
            METADATA.pack_into(self.buf, 16, width, height, seq, x, y, received_ns)
            TARGETS.pack_into(self.buf, 48, *coordinates)
            self.buf[PIXELS_OFFSET:PIXELS_OFFSET + len(rgb)] = rgb
            VERSION.pack_into(self.buf, 8, version)
        return True

    def read(self, after_generation=0):
        with self.locked():
            first = VERSION.unpack_from(self.buf, 8)[0]
            if not first or first % 2 or first == after_generation:
                return None
            width, height, seq, x, y, received_ns = METADATA.unpack_from(self.buf, 16)
            if not (0 < width <= MAX_WIDTH and 0 < height <= MAX_HEIGHT):
                return None
            coordinates = TARGETS.unpack_from(self.buf, 48)
            rgb = bytes(self.buf[PIXELS_OFFSET:PIXELS_OFFSET + width * height * 3])
            targets = tuple((name, coordinates[i*2], coordinates[i*2+1])
                            for i, name in enumerate(TARGET_NAMES) if coordinates[i*2] >= 0)
            return PreviewFrame(first, width, height, seq, x, y, received_ns, rgb, targets)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.buf.close()
        os.close(self.fd)
        if self.owner:
            try:
                os.unlink(self.name)
            except FileNotFoundError:
                pass
