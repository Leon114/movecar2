"""Length-prefixed JSON/JPEG messages over a single TCP connection."""
import json
import struct

MAX_MESSAGE = 8 * 1024 * 1024

def read_exact(sock, size):
    chunks = bytearray()
    while len(chunks) < size:
        part = sock.recv(size - len(chunks))
        if not part:
            raise EOFError('Peer disconnected')
        chunks.extend(part)
    return bytes(chunks)

def send_bytes(sock, data):
    if not 0 < len(data) <= MAX_MESSAGE:
        raise ValueError('Invalid message size')
    sock.sendall(struct.pack('!I', len(data)) + data)

def receive_bytes(sock):
    size, = struct.unpack('!I', read_exact(sock, 4))
    if not 0 < size <= MAX_MESSAGE:
        raise ValueError('Invalid message size')
    return read_exact(sock, size)

def send_json(sock, value):
    send_bytes(sock, json.dumps(value, ensure_ascii=True).encode('utf-8'))


def send_json_and_bytes(sock, value, data):
    """Same two wire records, coalesced to avoid a separate tiny TCP write."""
    header = json.dumps(value, ensure_ascii=True).encode('utf-8')
    if not 0 < len(header) <= MAX_MESSAGE or not 0 < len(data) <= MAX_MESSAGE:
        raise ValueError('Invalid message size')
    sock.sendall(struct.pack('!I', len(header)) + header + struct.pack('!I', len(data)) + data)

def receive_json(sock):
    return json.loads(receive_bytes(sock))
