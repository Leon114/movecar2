"""Interruptible stream I/O so the installed app's exit controls stay responsive."""
import socket
import time


class AppExit(Exception):
    pass


class PollingSocket:
    def __init__(self, sock, poll, timeout=5):
        self.sock, self.poll, self.timeout = sock, poll, timeout
        sock.settimeout(0.2)

    def check(self):
        if not self.poll():
            raise AppExit()

    def recv(self, size):
        deadline = time.monotonic() + self.timeout
        while True:
            self.check()
            try:
                return self.sock.recv(size)
            except socket.timeout:
                if time.monotonic() >= deadline:
                    raise TimeoutError('PC result timeout')

    def sendall(self, data):
        remaining = memoryview(data)
        deadline = time.monotonic() + self.timeout
        while remaining:
            self.check()
            try:
                sent = self.sock.send(remaining)
                if sent == 0:
                    raise EOFError('PC disconnected')
                remaining = remaining[sent:]
            except socket.timeout:
                if time.monotonic() >= deadline:
                    raise TimeoutError('PC upload timeout')

    def __getattr__(self, name):
        return getattr(self.sock, name)
