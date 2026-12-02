"""Pure-stdlib RFC 6455 WebSocket framing & drop-oldest broadcaster (text 0x81 + binary 0x82)."""
from __future__ import annotations

import base64
import hashlib
import socket
import struct
import threading
from typing import Callable

_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


def websocket_accept_key(sec_key: str) -> str:
    h = hashlib.sha1((sec_key.strip() + _GUID).encode('ascii')).digest()
    return base64.b64encode(h).decode('ascii')


def encode_frame(payload: bytes, opcode: int = 0x82) -> bytes:
    """Encode a single unmasked server->client RFC 6455 WebSocket frame (0x82=binary, 0x81=text, 0x8A=pong)."""
    n = len(payload)
    if n < 126:
        hdr = struct.pack('!BB', opcode, n)
    elif n < 65536:
        hdr = struct.pack('!BBH', opcode, 126, n)
    else:
        hdr = struct.pack('!BBQ', opcode, 127, n)
    return hdr + payload


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


MAX_INCOMING_FRAME = 64 * 1024     # browser -> server messages are small JSON commands


def read_frame(sock: socket.socket, max_len: int = MAX_INCOMING_FRAME) -> tuple[int, bytes] | None:
    """Read one masked/unmasked RFC 6455 frame from `sock`, returning (opcode, payload) or None on EOF / oversize."""
    hdr = _recv_exact(sock, 2)
    if hdr is None:
        return None
    b1, b2 = hdr[0], hdr[1]
    opcode = b1 & 0x0F
    masked = (b2 & 0x80) != 0
    length = b2 & 0x7F
    if length == 126:
        ext = _recv_exact(sock, 2)
        if ext is None:
            return None
        length = struct.unpack('!H', ext)[0]
    elif length == 127:
        ext = _recv_exact(sock, 8)
        if ext is None:
            return None
        length = struct.unpack('!Q', ext)[0]
    if length > max_len:
        return None                       # refuse oversize frames instead of allocating what the peer claims
    mask_key = _recv_exact(sock, 4) if masked else b''
    if masked and mask_key is None:
        return None
    data = _recv_exact(sock, length) if length > 0 else b''
    if data is None:
        return None
    if masked and length > 0:
        arr = bytearray(data)
        for i in range(length):
            arr[i] ^= mask_key[i & 3]
        data = bytes(arr)
    return opcode, data


class WSClient:
    """Single WebSocket client connection with bounded 1-slot drop-oldest send queue."""

    def __init__(self, sock: socket.socket, is_binary: bool = True) -> None:
        self.sock = sock
        self.is_binary = is_binary
        self._lock = threading.Lock()
        self._ev = threading.Event()
        self._latest: bytes | None = None
        self._text_q: list[bytes] = []
        self._closed = False
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()

    def send_latest_binary(self, data: bytes) -> None:
        if self._closed:
            return
        with self._lock:
            self._latest = data
        self._ev.set()

    def send_text(self, text: str) -> None:
        if self._closed:
            return
        with self._lock:
            if len(self._text_q) > 64:
                self._text_q.pop(0)
            self._text_q.append(text.encode('utf-8'))
        self._ev.set()

    def _write_loop(self) -> None:
        while not self._closed:
            self._ev.wait(timeout=1.0)
            self._ev.clear()
            while not self._closed:
                pkt = None
                op = 0x82
                with self._lock:
                    if self._text_q:
                        pkt = self._text_q.pop(0)
                        op = 0x81
                    elif self._latest is not None:
                        pkt = self._latest
                        self._latest = None
                        op = 0x82
                if pkt is None:
                    break
                try:
                    self.sock.sendall(encode_frame(pkt, opcode=op))
                except OSError:
                    self.close()
                    return

    def close(self) -> None:
        self._closed = True
        self._ev.set()
        try:
            self.sock.close()
        except OSError:
            pass


class WSClientHub:
    """Thread-safe set of WebSocket clients for point-cloud binary or JSON ROS streams (bounded client count)."""

    def __init__(self, max_clients: int = 8) -> None:
        self._lock = threading.Lock()
        self._clients: set[WSClient] = set()
        self.max_clients = max_clients
        self.dropped_binary = 0

    def add(self, client: WSClient) -> bool:
        with self._lock:
            if len(self._clients) >= self.max_clients:
                return False
            self._clients.add(client)
            return True

    def remove(self, client: WSClient) -> None:
        with self._lock:
            self._clients.discard(client)
        client.close()

    def count(self) -> int:
        with self._lock:
            return len(self._clients)

    def broadcast_binary(self, payload: bytes) -> None:
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            if c._closed:
                self.remove(c)
            else:
                c.send_latest_binary(payload)

    def broadcast_text(self, text: str) -> None:
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            if c._closed:
                self.remove(c)
            else:
                c.send_text(text)

    def serve_client_loop(self, sock: socket.socket, on_text: Callable[[WSClient, str], None] | None = None,
                          greeting=()) -> None:
        client = WSClient(sock)
        if not self.add(client):
            client.close()
            return
        for text in greeting:            # latched state (e.g. calibration epoch) for late joiners
            client.send_text(text)
        try:
            while not client._closed:
                res = read_frame(sock)
                if res is None:
                    break
                op, data = res
                if op == 0x8:  # close
                    break
                if op == 0x9:  # ping
                    try:
                        sock.sendall(encode_frame(data, opcode=0x8A))
                    except OSError:
                        break
                elif op == 0x1 and on_text is not None:
                    on_text(client, data.decode('utf-8', errors='replace'))
        except OSError:
            pass
        finally:
            self.remove(client)
