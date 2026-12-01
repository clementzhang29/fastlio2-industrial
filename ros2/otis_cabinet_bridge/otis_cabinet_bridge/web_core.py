"""ROS-independent state cache and HTTP API for the OTIS dashboard.

The ROS 2 adapter owns subscriptions and service clients.  It updates
``DashboardState`` and registers callbacks with ``CommandDispatcher``; this
module only deals with plain Python values and HTTP.
"""
from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable, Mapping, Sequence
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlsplit

from .registers import REGISTERS


DEFAULT_MAX_BODY_BYTES = 16 * 1024
VALID_MODES = frozenset({"mock", "real"})

REGISTER_LABELS = {
    40001: "无人机降落准备请求",
    40002: "无人机卸货完成通知",
    40003: "接驳柜降落就绪",
    40004: "接驳柜电梯备货请求",
    40005: "电梯允许放货",
    40006: "接驳柜放货完成",
    40007: "电梯运输完成全局复位",
    40008: "接驳柜全局复位完成",
    40009: "接驳柜安全待机",
    40010: "接驳柜故障码",
    40011: "任务号",
    40012: "电梯故障",
    40013: "接驳柜接受电梯故障 ACK",
    40014: "接驳柜接受指令状态",
}

STATIC_ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/styles.css": ("styles.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/favicon.svg": ("favicon.svg", "image/svg+xml; charset=utf-8"),
}

GET_API_ROUTES = frozenset({"/api/health", "/api/status"})
COMMAND_ROUTES = {
    "/api/commands/prepare-landing": "prepare_landing",
    "/api/commands/unload-complete": "unload_complete",
    "/api/commands/clear-controls": "clear_controls",
    "/api/commands/reconnect": "reconnect",
}
SIMULATOR_ROUTES = {
    "/api/simulator/register": "simulator_register",
    "/api/simulator/reset": "simulator_reset",
}
POST_ROUTES = frozenset((*COMMAND_ROUTES, *SIMULATOR_ROUTES))


def _utc_now() -> str:
    return (
        datetime.now(timezone.utc)
        .isoformat(timespec="milliseconds")
        .replace("+00:00", "Z")
    )


def _register_metadata(register_defs: Sequence[Any]) -> list[dict[str, Any]]:
    metadata = []
    for register in register_defs:
        address = int(register.address)
        writable = bool(register.writable_by_uav)
        chinese_name = str(
            getattr(register, "chinese_name", "")
            or REGISTER_LABELS.get(address, register.name)
        )
        metadata.append(
            {
                "address": address,
                "offset": int(register.offset),
                "name": str(register.name),
                "chinese_name": chinese_name,
                "label": chinese_name,
                "writable_by_uav": writable,
                "direction": str(
                    getattr(
                        register,
                        "direction",
                        "uav_to_cabinet" if writable else "cabinet_to_uav",
                    )
                ),
                "access": "write" if writable else "read",
                "semantics": str(getattr(register, "semantics", "")),
            }
        )
    return metadata


class DashboardState:
    """Thread-safe cache for state received by a future ROS 2 web node."""

    def __init__(
        self,
        mode: str,
        *,
        stale_after_s: float = 3.0,
        target: str = "",
        register_defs: Sequence[Any] = REGISTERS,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if mode not in VALID_MODES:
            raise ValueError("mode must be 'mock' or 'real'")
        if stale_after_s <= 0:
            raise ValueError("stale_after_s must be positive")
        if not callable(clock):
            raise TypeError("clock must be callable")

        metadata = _register_metadata(register_defs)
        addresses = [item["address"] for item in metadata]
        if len(addresses) != len(set(addresses)):
            raise ValueError("register addresses must be unique")

        self._mode = mode
        self._stale_after_s = float(stale_after_s)
        self._target = str(target)
        self._unit_id: int | None = None
        self._clock = clock
        self._metadata = metadata
        self._known_addresses = frozenset(addresses)
        self._values: dict[int, int | None] = {address: None for address in addresses}
        self._connected = False
        self._last_update_at: str | None = None
        self._last_update_clock: float | None = None
        self._lock = threading.RLock()

    @property
    def mode(self) -> str:
        return self._mode

    def set_connected(self, connected: bool) -> None:
        if type(connected) is not bool:
            raise TypeError("connected must be a bool")
        with self._lock:
            self._connected = connected

    def update_status(self, status: Mapping[str, Any]) -> None:
        """Merge one ROS status payload into the cache.

        Register data may use the bridge's nested ``{"40001": {"value": 1}}``
        shape or a flat ``{"40001": 1}`` shape.
        """

        if not isinstance(status, Mapping):
            raise TypeError("status must be a mapping")

        updates = self._normalize_registers(status.get("registers", {}))

        connected = status.get("connected")
        if connected is not None and type(connected) is not bool:
            raise TypeError("connected must be a bool")

        target = status.get("target")
        if target is not None and not isinstance(target, str):
            raise TypeError("target must be a string")
        if target is None and "cabinet_ip" in status:
            cabinet_ip = status["cabinet_ip"]
            cabinet_port = status.get("cabinet_port")
            if not isinstance(cabinet_ip, str):
                raise TypeError("cabinet_ip must be a string")
            if type(cabinet_port) is not int or not (1 <= cabinet_port <= 65535):
                raise ValueError("cabinet_port must be an integer from 1 to 65535")
            target = f"{cabinet_ip}:{cabinet_port}"

        unit_id = status.get("unit_id")
        if unit_id is not None and (
            type(unit_id) is not int or not (0 <= unit_id <= 255)
        ):
            raise ValueError("unit_id must be an integer from 0 to 255")

        now_clock = self._clock()
        now_utc = _utc_now()
        with self._lock:
            self._values.update(updates)
            if connected is not None:
                self._connected = connected
            if target is not None:
                self._target = target
            if unit_id is not None:
                self._unit_id = unit_id
            self._last_update_clock = now_clock
            self._last_update_at = now_utc

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            last_update_clock = self._last_update_clock
            if last_update_clock is None:
                data_age_s = None
                stale = True
            else:
                data_age_s = round(max(0.0, self._clock() - last_update_clock), 3)
                stale = data_age_s > self._stale_after_s

            if last_update_clock is None:
                status = "waiting"
            elif not self._connected:
                status = "disconnected"
            elif stale:
                status = "stale"
            else:
                status = "connected"

            registers = [
                {**item, "value": self._values[item["address"]]}
                for item in self._metadata
            ]
            register_metadata = [dict(item) for item in self._metadata]
            register_values = {
                str(item["address"]): self._values[item["address"]]
                for item in self._metadata
            }
            return {
                "mode": self._mode,
                "status": status,
                "connected": self._connected,
                "stale": stale,
                "data_age_s": data_age_s,
                "updated_at": self._last_update_at,
                "target": self._target,
                "unit_id": self._unit_id,
                "registers": registers,
                "register_metadata": register_metadata,
                "register_values": register_values,
            }

    def _normalize_registers(self, raw: Any) -> dict[int, int | None]:
        if raw is None:
            return {}
        if not isinstance(raw, Mapping):
            raise TypeError("registers must be a mapping")

        updates: dict[int, int | None] = {}
        for raw_address, raw_value in raw.items():
            try:
                address = int(raw_address)
            except (TypeError, ValueError) as exc:
                raise ValueError("register address must be an integer") from exc
            if address not in self._known_addresses:
                raise ValueError(f"unknown register address: {address}")

            value = raw_value.get("value") if isinstance(raw_value, Mapping) else raw_value
            if value is None:
                updates[address] = None
                continue
            if type(value) is not int:
                raise TypeError(f"register {address} value must be an integer")
            if not (0 <= value <= 0xFFFF):
                raise ValueError(f"register {address} value must be from 0 to 65535")
            updates[address] = value
        return updates


class UnknownCommandError(LookupError):
    """Raised when no callback is registered for a command name."""


class CommandDispatcher:
    """Thread-safe registry that decouples HTTP routes from ROS callbacks."""

    def __init__(
        self, handlers: Mapping[str, Callable[[dict[str, Any]], Any]] | None = None
    ) -> None:
        self._handlers: dict[str, Callable[[dict[str, Any]], Any]] = {}
        self._lock = threading.RLock()
        for name, handler in (handlers or {}).items():
            self.register(name, handler)

    def register(
        self,
        name: str,
        handler: Callable[[dict[str, Any]], Any],
        *,
        replace: bool = False,
    ) -> None:
        if not isinstance(name, str) or not name.strip():
            raise ValueError("command name must be a non-empty string")
        if not callable(handler):
            raise TypeError("command handler must be callable")
        with self._lock:
            if name in self._handlers and not replace:
                raise ValueError(f"command already registered: {name}")
            self._handlers[name] = handler

    def unregister(self, name: str) -> bool:
        with self._lock:
            return self._handlers.pop(name, None) is not None

    def dispatch(
        self, name: str, payload: Mapping[str, Any] | None = None
    ) -> dict[str, Any]:
        with self._lock:
            handler = self._handlers.get(name)
        if handler is None:
            raise UnknownCommandError(name)

        normalized_payload = dict(payload or {})
        result = handler(normalized_payload)
        return self._normalize_result(result)

    @staticmethod
    def _normalize_result(result: Any) -> dict[str, Any]:
        if result is None:
            return {"ok": True}
        if type(result) is bool:
            return {"ok": result}
        if isinstance(result, tuple) and len(result) == 2:
            success, message = result
            if type(success) is not bool or not isinstance(message, str):
                raise TypeError("command tuple result must be (bool, str)")
            return {"ok": success, "message": message}
        if isinstance(result, Mapping):
            normalized = dict(result)
            if "ok" in normalized and type(normalized["ok"]) is not bool:
                raise TypeError("command result 'ok' must be a bool")
            normalized.setdefault("ok", True)
            return normalized
        if hasattr(result, "success") and hasattr(result, "message"):
            return {
                "ok": bool(result.success),
                "message": str(result.message),
            }
        raise TypeError("unsupported command result")


class DashboardHttpServer(ThreadingHTTPServer):
    """Small same-origin dashboard server with an explicit route whitelist."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        server_address: tuple[str, int],
        *,
        state: DashboardState,
        dispatcher: CommandDispatcher,
        web_root: str | Path | None = None,
        max_body_bytes: int = DEFAULT_MAX_BODY_BYTES,
    ) -> None:
        if type(max_body_bytes) is not int or max_body_bytes <= 0:
            raise ValueError("max_body_bytes must be a positive integer")
        self.dashboard_state = state
        self.command_dispatcher = dispatcher
        self.web_root = Path(web_root or Path(__file__).resolve().parents[1] / "web")
        self.max_body_bytes = max_body_bytes
        super().__init__(server_address, DashboardRequestHandler)


class _InvalidJson(ValueError):
    pass


def _reject_json_constant(value: str) -> None:
    raise _InvalidJson(f"invalid JSON constant: {value}")


def _reject_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise _InvalidJson(f"duplicate JSON key: {key}")
        result[key] = value
    return result


class DashboardRequestHandler(BaseHTTPRequestHandler):
    """Request handler used by :class:`DashboardHttpServer`."""

    protocol_version = "HTTP/1.1"
    server_version = "OTISCabinetWeb/1.0"
    sys_version = ""

    @property
    def dashboard_server(self) -> DashboardHttpServer:
        return self.server  # type: ignore[return-value]

    def log_message(self, format: str, *args: Any) -> None:
        del format, args

    def do_GET(self) -> None:  # noqa: N802 - stdlib handler API
        path = self._safe_path()
        if path is None:
            self._send_error_json(404, "未找到请求的资源。")
            return

        if path in STATIC_ASSETS:
            self._serve_static(path)
            return
        if path == "/api/health":
            self._send_json(
                200,
                {
                    "ok": True,
                    "service": "otis-cabinet-web",
                    "mode": self.dashboard_server.dashboard_state.mode,
                },
            )
            return
        if path == "/api/status":
            self._send_json(200, self.dashboard_server.dashboard_state.snapshot())
            return
        if path in POST_ROUTES:
            self._send_error_json(405, "该接口仅支持 POST。", allow="POST")
            return
        self._send_error_json(404, "未找到请求的资源。")

    def do_POST(self) -> None:  # noqa: N802 - stdlib handler API
        path = self._safe_path()
        if path is None:
            self._send_error_json(404, "未找到请求的资源。")
            return
        if path in STATIC_ASSETS or path in GET_API_ROUTES:
            self._send_error_json(405, "该资源仅支持 GET。", allow="GET")
            return
        if path not in POST_ROUTES:
            self._send_error_json(404, "未找到请求的资源。")
            return

        if (
            path in SIMULATOR_ROUTES
            and self.dashboard_server.dashboard_state.mode != "mock"
        ):
            self._send_error_json(403, "真实柜模式禁止使用模拟寄存器接口。")
            return

        try:
            payload = self._read_json_object()
            command_name, payload = self._validate_post(path, payload)
            result = self.dashboard_server.command_dispatcher.dispatch(
                command_name, payload
            )
            json.dumps(result, ensure_ascii=False, allow_nan=False)
        except _PayloadTooLarge:
            self.close_connection = True
            self._send_error_json(413, "请求正文超过大小限制。")
            return
        except _UnsupportedMediaType as exc:
            self._send_error_json(415, str(exc))
            return
        except (_InvalidJson, UnicodeDecodeError, json.JSONDecodeError) as exc:
            self._send_error_json(400, f"JSON 请求无效：{exc}")
            return
        except _RequestValidationError as exc:
            self._send_error_json(400, str(exc))
            return
        except UnknownCommandError:
            self._send_error_json(503, "命令处理器尚未就绪。")
            return
        except Exception:
            self._send_error_json(500, "命令执行失败。")
            return

        self._send_json(200, result)

    def do_HEAD(self) -> None:  # noqa: N802 - stdlib handler API
        self._reject_other_method()

    def do_PUT(self) -> None:  # noqa: N802 - stdlib handler API
        self._reject_other_method()

    def do_PATCH(self) -> None:  # noqa: N802 - stdlib handler API
        self._reject_other_method()

    def do_DELETE(self) -> None:  # noqa: N802 - stdlib handler API
        self._reject_other_method()

    def do_OPTIONS(self) -> None:  # noqa: N802 - stdlib handler API
        self._reject_other_method()

    def _reject_other_method(self) -> None:
        path = self._safe_path()
        if path in STATIC_ASSETS or path in GET_API_ROUTES:
            self._send_error_json(405, "该资源仅支持 GET。", allow="GET")
        elif path in POST_ROUTES:
            self._send_error_json(405, "该接口仅支持 POST。", allow="POST")
        else:
            self._send_error_json(404, "未找到请求的资源。")

    def _safe_path(self) -> str | None:
        try:
            path = unquote(urlsplit(self.path).path, encoding="utf-8", errors="strict")
        except (UnicodeDecodeError, ValueError):
            return None
        if "\x00" in path or "\\" in path:
            return None
        if any(segment in {".", ".."} for segment in path.split("/")):
            return None
        return path

    def _serve_static(self, route: str) -> None:
        filename, content_type = STATIC_ASSETS[route]
        try:
            data = (self.dashboard_server.web_root / filename).read_bytes()
        except (FileNotFoundError, IsADirectoryError, OSError):
            self._send_error_json(404, "未找到请求的资源。")
            return
        self._send_bytes(200, data, content_type, cache_control="no-cache")

    def _read_json_object(self) -> dict[str, Any]:
        if self.headers.get("Transfer-Encoding"):
            raise _InvalidJson("不支持 Transfer-Encoding")

        lengths = self.headers.get_all("Content-Length", failobj=[])
        if len(lengths) > 1:
            raise _InvalidJson("Content-Length 重复")
        try:
            length = int(lengths[0]) if lengths else 0
        except ValueError as exc:
            raise _InvalidJson("Content-Length 无效") from exc
        if length < 0:
            raise _InvalidJson("Content-Length 无效")
        if length > self.dashboard_server.max_body_bytes:
            raise _PayloadTooLarge

        content_type = self.headers.get("Content-Type", "")
        media_type = content_type.partition(";")[0].strip().lower()
        if media_type != "application/json":
            raise _UnsupportedMediaType("请求正文必须使用 application/json。")
        if length == 0:
            return {}

        raw = self.rfile.read(length)
        if len(raw) != length:
            raise _InvalidJson("请求正文不完整")
        parsed = json.loads(
            raw.decode("utf-8"),
            object_pairs_hook=_reject_duplicate_keys,
            parse_constant=_reject_json_constant,
        )
        if not isinstance(parsed, dict):
            raise _InvalidJson("JSON 顶层必须是对象")
        return parsed

    def _validate_post(
        self, path: str, payload: dict[str, Any]
    ) -> tuple[str, dict[str, Any]]:
        if path in COMMAND_ROUTES:
            if payload:
                raise _RequestValidationError("业务命令不接受额外字段。")
            return COMMAND_ROUTES[path], {}
        if path == "/api/simulator/reset":
            if payload:
                raise _RequestValidationError("复位命令不接受额外字段。")
            return SIMULATOR_ROUTES[path], {}

        if set(payload) != {"address", "value"}:
            raise _RequestValidationError("寄存器请求必须且只能包含 address 和 value。")
        address = payload["address"]
        value = payload["value"]
        if type(address) is not int or not (40001 <= address <= 40014):
            raise _RequestValidationError("address 必须是 40001 到 40014 的整数。")
        if type(value) is not int or not (0 <= value <= 0xFFFF):
            raise _RequestValidationError("value 必须是 0 到 65535 的整数。")
        return SIMULATOR_ROUTES[path], {"address": address, "value": value}

    def _send_json(
        self,
        status: int,
        payload: Mapping[str, Any],
        *,
        allow: str | None = None,
    ) -> None:
        data = json.dumps(
            payload,
            ensure_ascii=False,
            allow_nan=False,
            separators=(",", ":"),
        ).encode("utf-8")
        self._send_bytes(
            status,
            data,
            "application/json; charset=utf-8",
            cache_control="no-store",
            allow=allow,
        )

    def _send_error_json(self, status: int, message: str, *, allow: str | None = None) -> None:
        self._send_json(
            status,
            {"ok": False, "error": message, "status": status},
            allow=allow,
        )

    def _send_bytes(
        self,
        status: int,
        data: bytes,
        content_type: str,
        *,
        cache_control: str,
        allow: str | None = None,
    ) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", cache_control)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; connect-src 'self'; img-src 'self'; "
            "style-src 'self'; script-src 'self'; object-src 'none'; "
            "base-uri 'none'; frame-ancestors 'none'",
        )
        if allow is not None:
            self.send_header("Allow", allow)
        self.end_headers()
        self.wfile.write(data)


class _PayloadTooLarge(Exception):
    pass


class _UnsupportedMediaType(Exception):
    pass


class _RequestValidationError(ValueError):
    pass


__all__ = [
    "CommandDispatcher",
    "DashboardHttpServer",
    "DashboardState",
    "UnknownCommandError",
]
