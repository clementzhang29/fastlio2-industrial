"""Minimal Modbus TCP client for the OTIS docking cabinet protocol.

Implements only the function codes required by JBG-MODBUS-V2.0:
- 0x03 Read Holding Registers
- 0x06 Write Single Holding Register

No third-party Modbus dependency is required.
"""
from __future__ import annotations

import socket
import struct
import threading
from dataclasses import dataclass
from typing import List, Optional


class ModbusError(RuntimeError):
    pass


class ModbusConnectionError(ModbusError):
    pass


class ModbusProtocolError(ModbusError):
    pass


class ModbusExceptionResponse(ModbusError):
    def __init__(self, function_code: int, exception_code: int):
        self.function_code = function_code
        self.exception_code = exception_code
        super().__init__(
            f"Modbus exception: function=0x{function_code:02X}, code=0x{exception_code:02X}"
        )


@dataclass(frozen=True)
class ModbusConfig:
    host: str
    port: int = 502
    unit_id: int = 1
    timeout_s: float = 2.0


class ModbusTcpClient:
    """Small persistent Modbus TCP client.

    Thread-safe for one request at a time. The ROS node polls frequently enough
    to keep the cabinet's TCP session active.
    """

    def __init__(self, config: ModbusConfig):
        self.config = config
        self._sock: Optional[socket.socket] = None
        self._tid = 0
        self._lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        self.close()
        try:
            sock = socket.create_connection(
                (self.config.host, self.config.port), timeout=self.config.timeout_s
            )
            sock.settimeout(self.config.timeout_s)
            self._sock = sock
        except OSError as exc:
            self._sock = None
            raise ModbusConnectionError(str(exc)) from exc

    def close(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def _next_tid(self) -> int:
        self._tid = (self._tid + 1) & 0xFFFF
        if self._tid == 0:
            self._tid = 1
        return self._tid

    def _recv_exact(self, n: int) -> bytes:
        if self._sock is None:
            raise ModbusConnectionError("not connected")
        data = bytearray()
        while len(data) < n:
            try:
                chunk = self._sock.recv(n - len(data))
            except OSError as exc:
                self.close()
                raise ModbusConnectionError(str(exc)) from exc
            if not chunk:
                self.close()
                raise ModbusConnectionError("peer closed connection")
            data.extend(chunk)
        return bytes(data)

    def _request(self, function_code: int, pdu_data: bytes) -> bytes:
        with self._lock:
            if self._sock is None:
                self.connect()
            assert self._sock is not None
            tid = self._next_tid()
            pdu = bytes([function_code]) + pdu_data
            # MBAP length = Unit ID (1 byte) + PDU length
            mbap = struct.pack(
                ">HHHB", tid, 0x0000, 1 + len(pdu), self.config.unit_id
            )
            try:
                self._sock.sendall(mbap + pdu)
                header = self._recv_exact(7)
                r_tid, pid, length, unit_id = struct.unpack(">HHHB", header)
                if pid != 0:
                    raise ModbusProtocolError(f"invalid protocol id: {pid}")
                if r_tid != tid:
                    raise ModbusProtocolError(
                        f"transaction id mismatch: sent={tid}, recv={r_tid}"
                    )
                if unit_id != self.config.unit_id:
                    raise ModbusProtocolError(
                        f"unit id mismatch: expected={self.config.unit_id}, recv={unit_id}"
                    )
                if length < 2:
                    raise ModbusProtocolError(f"invalid MBAP length: {length}")
                body = self._recv_exact(length - 1)  # Unit ID already in MBAP header
                r_fc = body[0]
                if r_fc & 0x80:
                    if len(body) < 2:
                        raise ModbusProtocolError("short exception response")
                    raise ModbusExceptionResponse(function_code, body[1])
                if r_fc != function_code:
                    raise ModbusProtocolError(
                        f"function mismatch: sent=0x{function_code:02X}, recv=0x{r_fc:02X}"
                    )
                return body[1:]
            except (OSError, socket.timeout) as exc:
                self.close()
                raise ModbusConnectionError(str(exc)) from exc
            except ModbusError:
                raise
            except Exception:
                self.close()
                raise

    def read_holding_registers(self, start_offset: int, count: int) -> List[int]:
        if not (0 <= start_offset <= 0xFFFF):
            raise ValueError("start_offset out of range")
        if not (1 <= count <= 125):
            raise ValueError("count out of range")
        data = self._request(0x03, struct.pack(">HH", start_offset, count))
        if not data:
            raise ModbusProtocolError("empty FC03 response")
        byte_count = data[0]
        payload = data[1:]
        if byte_count != count * 2 or len(payload) != byte_count:
            raise ModbusProtocolError(
                f"FC03 length mismatch: byte_count={byte_count}, payload={len(payload)}"
            )
        return list(struct.unpack(">" + "H" * count, payload))

    def write_single_register(self, offset: int, value: int) -> None:
        if not (0 <= offset <= 0xFFFF):
            raise ValueError("offset out of range")
        if not (0 <= value <= 0xFFFF):
            raise ValueError("value out of range")
        req = struct.pack(">HH", offset, value)
        resp = self._request(0x06, req)
        if resp != req:
            raise ModbusProtocolError(
                f"FC06 echo mismatch: sent={req.hex()}, recv={resp.hex()}"
            )
