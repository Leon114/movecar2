"""Opt-in Linux serial forwarding; hardware RX is not assumed from write success."""
import os
import select
import time
from uart_packet import encode_center


class SerialForwarder:
    def __init__(self, device, baud=115200, color='green', echo_test=False):
        import termios
        import tty
        self.termios = termios
        self.color = color
        self.echo_test = echo_test
        speed = getattr(termios, 'B%d' % baud, None)
        if speed is None:
            raise ValueError('Unsupported baud rate')
        # Avoid replacing the firmware's /dev/serial0 communication listener.
        if os.path.realpath(device) == '/dev/ttyS0':
            raise ValueError('ttyS0 is reserved by the Maix communication listener')
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB |
                          getattr(termios, 'CRTSCTS', 0))
            attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            attrs[4] = attrs[5] = speed
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except BaseException:
            os.close(self.fd)
            raise

    def close(self):
        os.close(self.fd)

    def forward(self, result, width, height):
        center = result.get('detections', {}).get('colors', {}).get(self.color)
        if center is None:
            # Never repeat coordinates from a prior frame when detection is lost.
            return {'status': 'no_target', 'sent': False, 'bytes': 0,
                    'test_echo_verified': False}
        packet = encode_center(self.color, center)
        if not 0 <= center[0] < width or not 0 <= center[1] < height:
            raise ValueError('Coordinates outside current image; UART not written')
        started = time.perf_counter()
        deadline = time.monotonic() + 1
        sent = 0
        while sent < len(packet):
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([], [self.fd], [], remaining)[1]:
                raise TimeoutError('UART write timeout')
            try:
                count = os.write(self.fd, packet[sent:])
            except BlockingIOError:
                continue
            if count <= 0:
                raise OSError('UART write did not progress')
            sent += count
        self.termios.tcdrain(self.fd)
        tx_done = time.perf_counter()
        if self.echo_test:
            # A test-only echo, NOT an ACK implemented by the original STM32 code.
            received = bytearray()
            while len(received) < len(packet):
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                    raise TimeoutError('Test receiver echo timeout')
                try:
                    data = os.read(self.fd, len(packet) - len(received))
                except BlockingIOError:
                    continue
                if not data:
                    raise EOFError('Test receiver disconnected')
                received.extend(data)
            if bytes(received) != packet:
                raise ValueError('Test receiver echo differs from transmitted packet')
        return {'status': 'sent', 'sent': True, 'bytes': sent,
                'color': self.color, 'center': list(center), 'packet_hex': packet.hex(),
                'write_drain_ms': (tx_done - started) * 1000,
                'test_echo_verified': self.echo_test,
                'forward_with_test_echo_ms': (time.perf_counter() - started) * 1000,
                '_tx_done': tx_done}
