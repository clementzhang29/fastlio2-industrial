"""Thread-safe OTIS cabinet state and a small Modbus TCP test server.

The module intentionally uses only the Python standard library.  It models the
40001..40014 holding-register range and implements the two function codes used
by the cabinet protocol: FC03 and FC06.
"""
from __future__ import annotations

import math
import socket
import socketserver
import struct
import threading
import time
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

from .registers import BY_ADDRESS, REGISTERS


ILLEGAL_FUNCTION = 0x01
ILLEGAL_DATA_ADDRESS = 0x02
ILLEGAL_DATA_VALUE = 0x03
SERVER_DEVICE_FAILURE = 0x04
GATEWAY_TARGET_FAILED = 0x0B


class ModbusRequestError(ValueError):
    """State-layer validation error carrying a Modbus exception code."""

    def __init__(self, exception_code: int, message: str):
        self.exception_code = exception_code
        super().__init__(message)


class CabinetState:
    """Thread-safe in-memory state for the OTIS cabinet register map."""

    def __init__(
        self,
        landing_ready_delay_s: float = 0.8,
        elevator_request_delay_s: float = 0.5,
        max_events: int = 100,
    ) -> None:
        self.landing_ready_delay_s = self._validate_delay(
            "landing_ready_delay_s", landing_ready_delay_s
        )
        self.elevator_request_delay_s = self._validate_delay(
            "elevator_request_delay_s", elevator_request_delay_s
        )
        if not isinstance(max_events, int) or isinstance(max_events, bool):
            raise ValueError("max_events must be an integer")
        if max_events < 1:
            raise ValueError("max_events must be at least 1")

        self._lock = threading.RLock()
        self._registers = [0] * len(REGISTERS)
        self._events: Deque[Dict[str, object]] = deque(maxlen=max_events)
        self._next_sequence = 1
        self._timers: set[threading.Timer] = set()
        self._trigger_timers: Dict[int, threading.Timer] = {}
        self._trigger_versions = {0: 0, 1: 0}
        self._closed = False

    @staticmethod
    def _validate_delay(name: str, value: float) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        result = float(value)
        if result < 0 or not math.isfinite(result):
            raise ValueError(f"{name} must be finite and non-negative")
        return result

    @staticmethod
    def _validate_uint16(value: int) -> int:
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError("register value must be an integer")
        if not 0 <= value <= 0xFFFF:
            raise ValueError("register value must be between 0 and 65535")
        return value

    @staticmethod
    def _validate_offset(offset: int) -> int:
        if not isinstance(offset, int) or isinstance(offset, bool):
            raise ValueError("register offset must be an integer")
        if not 0 <= offset < len(REGISTERS):
            raise ValueError("register offset is outside 0..13")
        return offset

    def _ensure_open_locked(self) -> None:
        if self._closed:
            raise RuntimeError("cabinet state is closed")

    def _record_locked(
        self,
        source: str,
        message: str,
        address: Optional[int] = None,
        old_value: Optional[int] = None,
        new_value: Optional[int] = None,
    ) -> None:
        event: Dict[str, object] = {
            "sequence": self._next_sequence,
            "timestamp": time.time(),
            "ts": time.strftime("%H:%M:%S"),
            "source": source,
            "message": message,
            "msg": message,
        }
        self._next_sequence += 1
        if address is not None:
            event.update(
                {
                    "address": address,
                    "old_value": old_value,
                    "new_value": new_value,
                }
            )
        self._events.append(event)

    def record_event(self, source: str, message: str) -> None:
        """Append a non-register event, for example a client connection."""
        if not isinstance(source, str) or not source:
            raise ValueError("event source must be a non-empty string")
        if not isinstance(message, str) or not message:
            raise ValueError("event message must be a non-empty string")
        with self._lock:
            if self._closed:
                return
            self._record_locked(source, message)

    def _set_offset_locked(self, offset: int, value: int, source: str) -> int:
        old_value = self._registers[offset]
        self._registers[offset] = value
        register = REGISTERS[offset]
        message = (
            f"{register.address} {register.name}: {old_value} -> {value}"
        )
        self._record_locked(
            source,
            message,
            address=register.address,
            old_value=old_value,
            new_value=value,
        )
        return old_value

    def read_registers(self, start_offset: int, count: int) -> List[int]:
        if not isinstance(start_offset, int) or isinstance(start_offset, bool):
            raise ValueError("start_offset must be an integer")
        if not isinstance(count, int) or isinstance(count, bool):
            raise ValueError("count must be an integer")
        if count < 1:
            raise ValueError("count must be at least 1")
        if start_offset < 0 or start_offset + count > len(REGISTERS):
            raise ValueError("requested register range is outside 0..13")
        with self._lock:
            return list(self._registers[start_offset : start_offset + count])

    def inject_register(self, address: int, value: int) -> None:
        """Set any simulated register by 4xxxx address.

        This is the simulator-management path, so it deliberately does not use
        the UAV-side FC06 permission or binary-value restrictions.
        """
        if not isinstance(address, int) or isinstance(address, bool):
            raise ValueError("register address must be an integer")
        register = BY_ADDRESS.get(address)
        if register is None:
            raise ValueError("register address is outside 40001..40014")
        value = self._validate_uint16(value)
        with self._lock:
            self._ensure_open_locked()
            old_value = self._registers[register.offset]
            if register.offset in self._trigger_versions and old_value != value:
                self._trigger_versions[register.offset] += 1
                self._cancel_response_locked(register.offset)
            self._set_offset_locked(register.offset, value, "simulator")

    def write_from_modbus(self, offset: int, value: int) -> None:
        """Apply one UAV-side FC06 write after enforcing protocol policy."""
        try:
            offset = self._validate_offset(offset)
        except ValueError as exc:
            raise ModbusRequestError(ILLEGAL_DATA_ADDRESS, str(exc)) from exc
        register = REGISTERS[offset]
        if not register.writable_by_uav:
            raise ModbusRequestError(
                ILLEGAL_FUNCTION,
                f"register {register.address} is read-only for the UAV",
            )
        if (
            not isinstance(value, int)
            or isinstance(value, bool)
            or value not in (0, 1)
        ):
            raise ModbusRequestError(
                ILLEGAL_DATA_VALUE,
                f"register {register.address} accepts only 0 or 1",
            )

        with self._lock:
            self._ensure_open_locked()
            old_value = self._registers[offset]
            if old_value != value:
                self._trigger_versions[offset] += 1
                self._cancel_response_locked(offset)
            version = self._trigger_versions[offset]
            self._set_offset_locked(offset, value, "modbus")
            if old_value == 0 and value == 1:
                if offset == 0:
                    self._schedule_response_locked(
                        trigger_offset=0,
                        trigger_version=version,
                        response_offset=2,
                        delay_s=self.landing_ready_delay_s,
                    )
                elif offset == 1:
                    self._schedule_response_locked(
                        trigger_offset=1,
                        trigger_version=version,
                        response_offset=3,
                        delay_s=self.elevator_request_delay_s,
                    )
            elif offset == 0 and value == 0 and self._registers[2] != 0:
                self._set_offset_locked(2, 0, "auto")

    def _cancel_response_locked(self, trigger_offset: int) -> None:
        timer = self._trigger_timers.pop(trigger_offset, None)
        if timer is not None:
            self._timers.discard(timer)
            timer.cancel()

    def _schedule_response_locked(
        self,
        trigger_offset: int,
        trigger_version: int,
        response_offset: int,
        delay_s: float,
    ) -> None:
        timer: Optional[threading.Timer] = None

        def apply_response() -> None:
            try:
                with self._lock:
                    if self._closed:
                        return
                    if self._trigger_versions[trigger_offset] != trigger_version:
                        return
                    if self._registers[trigger_offset] != 1:
                        return
                    self._set_offset_locked(response_offset, 1, "auto")
            finally:
                with self._lock:
                    if timer is not None:
                        self._timers.discard(timer)
                        if self._trigger_timers.get(trigger_offset) is timer:
                            self._trigger_timers.pop(trigger_offset, None)

        timer = threading.Timer(delay_s, apply_response)
        timer.name = (
            f"otis-register-{id(self)}-{REGISTERS[response_offset].address}"
        )
        timer.daemon = True
        self._timers.add(timer)
        self._trigger_timers[trigger_offset] = timer
        timer.start()

    def reset(self) -> None:
        """Cancel pending responses and atomically clear all registers."""
        with self._lock:
            self._ensure_open_locked()
            for trigger_offset in self._trigger_versions:
                self._trigger_versions[trigger_offset] += 1
            timers = list(self._timers)
            self._timers.clear()
            self._trigger_timers.clear()
            self._registers = [0] * len(REGISTERS)
            self._record_locked("reset", "all registers reset to 0")
        for timer in timers:
            timer.cancel()

    def snapshot(self) -> Dict[str, object]:
        with self._lock:
            return {
                "registers": {
                    str(register.address): self._registers[register.offset]
                    for register in REGISTERS
                },
                "events": [dict(event) for event in self._events],
            }

    def close(self) -> None:
        """Cancel delayed work. Calling close repeatedly is safe."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            for trigger_offset in self._trigger_versions:
                self._trigger_versions[trigger_offset] += 1
            timers = list(self._timers)
            self._timers.clear()
            self._trigger_timers.clear()
        for timer in timers:
            timer.cancel()


class _ThreadingModbusTcpServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: Tuple[str, int],
        state: CabinetState,
        unit_id: int,
        request_timeout_s: float,
    ) -> None:
        self.state = state
        self.unit_id = unit_id
        self.request_timeout_s = request_timeout_s
        self._clients_lock = threading.Lock()
        self._active_clients: set[socket.socket] = set()
        self._closing = False
        super().__init__(server_address, _ModbusRequestHandler)

    def register_client(self, client: socket.socket) -> bool:
        with self._clients_lock:
            if self._closing:
                return False
            self._active_clients.add(client)
            return True

    def unregister_client(self, client: socket.socket) -> None:
        with self._clients_lock:
            self._active_clients.discard(client)

    def close_active_clients(self) -> None:
        with self._clients_lock:
            self._closing = True
            clients = list(self._active_clients)
            self._active_clients.clear()
        for client in clients:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                client.close()
            except OSError:
                pass


class _ModbusRequestHandler(socketserver.BaseRequestHandler):
    server: _ThreadingModbusTcpServer

    def setup(self) -> None:
        super().setup()
        self._registered = self.server.register_client(self.request)

    def finish(self) -> None:
        if self._registered:
            self.server.unregister_client(self.request)
        super().finish()

    def _recv_exact(self, size: int) -> Optional[bytes]:
        data = bytearray()
        while len(data) < size:
            try:
                chunk = self.request.recv(size - len(data))
            except (OSError, socket.timeout):
                return None
            if not chunk:
                return None
            data.extend(chunk)
        return bytes(data)

    def _send_pdu(self, transaction_id: int, unit_id: int, pdu: bytes) -> None:
        header = struct.pack(">HHHB", transaction_id, 0, len(pdu) + 1, unit_id)
        self.request.sendall(header + pdu)

    def _send_exception(
        self, transaction_id: int, unit_id: int, function_code: int, code: int
    ) -> None:
        self._send_pdu(
            transaction_id, unit_id, bytes([function_code | 0x80, code])
        )

    def handle(self) -> None:
        if not self._registered:
            return
        self.request.settimeout(self.server.request_timeout_s)
        peer = f"{self.client_address[0]}:{self.client_address[1]}"
        self.server.state.record_event("server", f"client connected: {peer}")
        try:
            while True:
                header = self._recv_exact(7)
                if header is None:
                    return
                transaction_id, protocol_id, length, unit_id = struct.unpack(
                    ">HHHB", header
                )
                if protocol_id != 0 or not 2 <= length <= 254:
                    self.server.state.record_event(
                        "server", "invalid MBAP header; connection closed"
                    )
                    return
                pdu = self._recv_exact(length - 1)
                if pdu is None:
                    return
                function_code = pdu[0]
                if unit_id != self.server.unit_id:
                    self._send_exception(
                        transaction_id,
                        unit_id,
                        function_code,
                        GATEWAY_TARGET_FAILED,
                    )
                    continue
                self._dispatch(transaction_id, unit_id, pdu)
        except (ConnectionError, OSError, socket.timeout):
            return
        finally:
            self.server.state.record_event("server", f"client disconnected: {peer}")

    def _dispatch(self, transaction_id: int, unit_id: int, pdu: bytes) -> None:
        function_code = pdu[0]
        try:
            if function_code == 0x03:
                self._handle_fc03(transaction_id, unit_id, pdu)
            elif function_code == 0x06:
                self._handle_fc06(transaction_id, unit_id, pdu)
            else:
                self._send_exception(
                    transaction_id, unit_id, function_code, ILLEGAL_FUNCTION
                )
        except (ConnectionError, OSError, socket.timeout):
            raise
        except Exception as exc:
            self.server.state.record_event(
                "server", f"request handler failure: {type(exc).__name__}: {exc}"
            )
            self._send_exception(
                transaction_id, unit_id, function_code, SERVER_DEVICE_FAILURE
            )

    def _handle_fc03(self, transaction_id: int, unit_id: int, pdu: bytes) -> None:
        if len(pdu) != 5:
            self._send_exception(
                transaction_id, unit_id, 0x03, ILLEGAL_DATA_VALUE
            )
            return
        start_offset, count = struct.unpack(">HH", pdu[1:])
        if not 1 <= count <= 125:
            self._send_exception(
                transaction_id, unit_id, 0x03, ILLEGAL_DATA_VALUE
            )
            return
        if start_offset >= len(REGISTERS) or start_offset + count > len(REGISTERS):
            self._send_exception(
                transaction_id, unit_id, 0x03, ILLEGAL_DATA_ADDRESS
            )
            return
        values = self.server.state.read_registers(start_offset, count)
        payload = bytes([count * 2]) + struct.pack(">" + "H" * count, *values)
        self._send_pdu(transaction_id, unit_id, bytes([0x03]) + payload)

    def _handle_fc06(self, transaction_id: int, unit_id: int, pdu: bytes) -> None:
        if len(pdu) != 5:
            self._send_exception(
                transaction_id, unit_id, 0x06, ILLEGAL_DATA_VALUE
            )
            return
        offset, value = struct.unpack(">HH", pdu[1:])
        try:
            self.server.state.write_from_modbus(offset, value)
        except ModbusRequestError as exc:
            self._send_exception(
                transaction_id, unit_id, 0x06, exc.exception_code
            )
            return
        self._send_pdu(transaction_id, unit_id, pdu)


class MockModbusServer:
    """Lifecycle wrapper around the threaded Modbus TCP server."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 1502,
        unit_id: int = 1,
        state: Optional[CabinetState] = None,
        request_timeout_s: float = 5.0,
    ) -> None:
        if not isinstance(host, str) or not host:
            raise ValueError("host must be a non-empty string")
        if not isinstance(port, int) or isinstance(port, bool) or not 0 <= port <= 65535:
            raise ValueError("port must be between 0 and 65535")
        if (
            not isinstance(unit_id, int)
            or isinstance(unit_id, bool)
            or not 0 <= unit_id <= 255
        ):
            raise ValueError("unit_id must be between 0 and 255")
        if (
            isinstance(request_timeout_s, bool)
            or not isinstance(request_timeout_s, (int, float))
            or not math.isfinite(float(request_timeout_s))
            or request_timeout_s <= 0
        ):
            raise ValueError("request_timeout_s must be finite and positive")

        self.host = host
        self.requested_port = port
        self.unit_id = unit_id
        self.state = state if state is not None else CabinetState()
        self.request_timeout_s = float(request_timeout_s)
        self._lock = threading.RLock()
        self._server: Optional[_ThreadingModbusTcpServer] = None
        self._thread: Optional[threading.Thread] = None
        self._last_address: Tuple[str, int] = (host, port)

    @property
    def running(self) -> bool:
        with self._lock:
            return self._server is not None and self._thread is not None

    @property
    def address(self) -> Tuple[str, int]:
        with self._lock:
            if self._server is not None:
                host, port = self._server.server_address[:2]
                return str(host), int(port)
            return self._last_address

    def start(self) -> "MockModbusServer":
        with self._lock:
            if self._server is not None:
                return self
            server = _ThreadingModbusTcpServer(
                (self.host, self.requested_port),
                state=self.state,
                unit_id=self.unit_id,
                request_timeout_s=self.request_timeout_s,
            )
            host, port = server.server_address[:2]
            self._last_address = str(host), int(port)
            thread = threading.Thread(
                target=server.serve_forever,
                kwargs={"poll_interval": 0.02},
                name=f"otis-modbus-{self._last_address[1]}",
                daemon=True,
            )
            self._server = server
            self._thread = thread
            thread.start()
        return self

    def stop(self) -> None:
        with self._lock:
            server = self._server
            thread = self._thread
            if server is None:
                return
            try:
                server.close_active_clients()
                server.shutdown()
            finally:
                server.server_close()
                if thread is not None and thread is not threading.current_thread():
                    thread.join(timeout=2.0)
                self._server = None
                self._thread = None

    def __enter__(self) -> "MockModbusServer":
        return self.start()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        del exc_type, exc_value, traceback
        self.stop()
