"""Minimal pure-stdlib RFC 6455 WebSocket framing & handshake helpers.

Used strictly for local USB `adb reverse` phone transport and local viewer live streaming.
Supports binary/text frames, masking/unmasking, ping/pong, and clean close.
"""

from __future__ import annotations

import base64
import hashlib
import os
import socket
import struct
from typing import Optional, Tuple

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

OPCODE_CONT = 0x0
OPCODE_TEXT = 0x1
OPCODE_BINARY = 0x2
OPCODE_CLOSE = 0x8
OPCODE_PING = 0x9
OPCODE_PONG = 0xA


def compute_accept_key(sec_websocket_key: str) -> str:
    digest = hashlib.sha1((sec_websocket_key.strip() + _WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Socket closed while reading WebSocket frame")
        buf.extend(chunk)
    return bytes(buf)


def server_handshake(conn: socket.socket, max_header_bytes: int = 8192) -> str:
    """Perform an RFC 6455 HTTP Upgrade handshake on an accepted TCP socket. Returns request path."""
    raw = bytearray()
    while b"\r\n\r\n" not in raw:
        chunk = conn.recv(1024)
        if not chunk:
            raise ConnectionError("Client disconnected during WebSocket handshake")
        raw.extend(chunk)
        if len(raw) > max_header_bytes:
            raise ValueError("WebSocket handshake header too large")
    head = bytes(raw).split(b"\r\n\r\n", 1)[0].decode("iso-8859-1")
    lines = head.split("\r\n")
    if not lines:
        raise ValueError("Empty HTTP handshake")
    parts = lines[0].split(" ")
    req_path = parts[1] if len(parts) >= 2 else "/"
    headers = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    key = headers.get("sec-websocket-key")
    if not key:
        raise ValueError("Missing Sec-WebSocket-Key header")
    accept = compute_accept_key(key)
    resp = (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept}\r\n"
        "\r\n"
    ).encode("ascii")
    conn.sendall(resp)
    return req_path


def client_handshake(conn: socket.socket, host: str, port: int, path: str = "/phone") -> None:
    """Perform an RFC 6455 client HTTP Upgrade handshake over an already-connected TCP socket."""
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    expected_accept = compute_accept_key(key)
    req = (
        f"GET {path} HTTP/1.1\r\n"
        f"Host: {host}:{port}\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n"
        "\r\n"
    ).encode("ascii")
    conn.sendall(req)
    raw = bytearray()
    while b"\r\n\r\n" not in raw:
        chunk = conn.recv(1024)
        if not chunk:
            raise ConnectionError("Server closed connection during WebSocket handshake")
        raw.extend(chunk)
        if len(raw) > 8192:
            raise ValueError("Server handshake response too large")
    head = bytes(raw).split(b"\r\n\r\n", 1)[0].decode("iso-8859-1")
    lines = head.split("\r\n")
    if not lines or "101" not in lines[0]:
        raise ConnectionError(f"WebSocket upgrade rejected: {lines[0] if lines else 'empty'}")
    headers = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    if headers.get("sec-websocket-accept") != expected_accept:
        raise ConnectionError("Invalid Sec-WebSocket-Accept from server")


def encode_ws_frame(payload: bytes, opcode: int = OPCODE_BINARY, mask: bool = False) -> bytes:
    """Encode a single FIN=1 RFC 6455 WebSocket frame."""
    b0 = 0x80 | (opcode & 0x0F)
    length = len(payload)
    mask_bit = 0x80 if mask else 0x00
    if length < 126:
        header = bytes([b0, mask_bit | length])
    elif length < 65536:
        header = struct.pack("!BBH", b0, mask_bit | 126, length)
    else:
        header = struct.pack("!BBQ", b0, mask_bit | 127, length)
    if not mask:
        return header + payload
    mask_key = os.urandom(4)
    masked = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
    return header + mask_key + masked


def read_ws_frame(conn: socket.socket, max_payload: int = 65536) -> Tuple[int, bytes]:
    """Read one RFC 6455 frame; returns (opcode, payload_bytes)."""
    b0, b1 = _recv_exact(conn, 2)
    opcode = b0 & 0x0F
    masked = bool(b1 & 0x80)
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack("!H", _recv_exact(conn, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", _recv_exact(conn, 8))[0]
    if length > max_payload:
        raise ValueError(f"WebSocket payload exceeds limit ({length} > {max_payload})")
    mask_key: Optional[bytes] = _recv_exact(conn, 4) if masked else None
    payload = _recv_exact(conn, length) if length > 0 else b""
    if mask_key is not None:
        payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
    return opcode, payload
