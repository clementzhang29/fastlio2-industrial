from __future__ import annotations

import json
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt16
from std_srvs.srv import Trigger

from .modbus_tcp import (
    ModbusConfig,
    ModbusConnectionError,
    ModbusError,
    ModbusProtocolError,
    ModbusTcpClient,
)
from .registers import REGISTERS


class CabinetBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("otis_cabinet_bridge")

        self.declare_parameter("cabinet_ip", "127.0.0.1")
        self.declare_parameter("cabinet_port", 1502)
        self.declare_parameter("unit_id", 1)
        self.declare_parameter("request_timeout_s", 2.0)
        self.declare_parameter("poll_hz", 5.0)
        self.declare_parameter("publish_unchanged", True)

        host = self.get_parameter("cabinet_ip").value
        port = int(self.get_parameter("cabinet_port").value)
        unit_id = int(self.get_parameter("unit_id").value)
        timeout = float(self.get_parameter("request_timeout_s").value)
        self.poll_hz = max(0.5, float(self.get_parameter("poll_hz").value))
        self.publish_unchanged = bool(self.get_parameter("publish_unchanged").value)

        self.host = str(host)
        self.port = port
        self.unit_id = unit_id
        self.client = ModbusTcpClient(
            ModbusConfig(host=host, port=port, unit_id=unit_id, timeout_s=timeout)
        )
        self._last_values: List[int] | None = None
        self._connected: Optional[bool] = None
        self._last_log_ts = 0.0

        self.status_pub = self.create_publisher(String, "/otis/cabinet/status_json", 10)
        self.connected_pub = self.create_publisher(Bool, "/otis/cabinet/connected", 10)
        self.landing_ready_pub = self.create_publisher(
            Bool, "/otis/cabinet/landing_ready", 10
        )
        self.elevator_request_pub = self.create_publisher(
            Bool, "/otis/cabinet/elevator_request", 10
        )
        self.fault_code_pub = self.create_publisher(
            UInt16, "/otis/cabinet/fault_code", 10
        )
        self.ack_pub = self.create_publisher(UInt16, "/otis/cabinet/last_command_ack", 10)

        self.create_service(
            Trigger, "/otis/cabinet/prepare_landing", self._srv_prepare_landing
        )
        self.create_service(
            Trigger,
            "/otis/cabinet/notify_unload_complete",
            self._srv_unload_complete,
        )
        self.create_service(
            Trigger, "/otis/cabinet/clear_uav_controls", self._srv_clear_uav
        )
        self.create_service(Trigger, "/otis/cabinet/reconnect", self._srv_reconnect)

        self.timer = self.create_timer(1.0 / self.poll_hz, self._poll)
        self.get_logger().info(
            f"OTIS cabinet bridge -> {host}:{port}, UnitID={unit_id}, poll={self.poll_hz:.1f}Hz"
        )

    def destroy_node(self):
        self.client.close()
        return super().destroy_node()

    def _set_connected(self, value: bool) -> None:
        if value != self._connected:
            self._connected = value
            msg = Bool()
            msg.data = value
            self.connected_pub.publish(msg)

    def _poll(self) -> None:
        try:
            # Read 40001..40014 as one contiguous block. The source document's
            # detailed map defines all 14 addresses; see INTERFACE.md for one
            # textual inconsistency in its generic read-permission paragraph.
            values = self.client.read_holding_registers(0x0000, 14)
            self._set_connected(True)
            changed = values != self._last_values
            self._last_values = values
            if changed or self.publish_unchanged:
                self._publish_status(values)
        except ModbusError as exc:
            self._set_connected(False)
            self._publish_disconnected_status(str(exc))
            now = time.monotonic()
            if now - self._last_log_ts > 2.0:
                self.get_logger().warning(f"Modbus poll failed: {exc}")
                self._last_log_ts = now
            self.client.close()

    def _status_payload(
        self,
        connected: bool,
        values: Optional[List[int]],
        error: Optional[str] = None,
    ) -> Dict[str, object]:
        data: Dict[str, object] = {
            "connected": connected,
            "cabinet_ip": self.host,
            "cabinet_port": self.port,
            "unit_id": self.unit_id,
            "updated_at_unix_s": time.time(),
            "registers": {},
        }
        if error:
            data["error"] = error
        current_values = values or []
        for index, reg in enumerate(REGISTERS):
            value = current_values[index] if index < len(current_values) else None
            data["registers"][str(reg.address)] = {
                "name": reg.name,
                "value": int(value) if value is not None else None,
            }
        return data

    def _publish_json(self, data: Dict[str, object]) -> None:
        text = String()
        text.data = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
        self.status_pub.publish(text)

    def _publish_disconnected_status(self, error: str) -> None:
        self._publish_json(
            self._status_payload(False, self._last_values, error=error)
        )

    def _publish_status(self, values: List[int]) -> None:
        self._publish_json(self._status_payload(True, values))

        ready = Bool()
        ready.data = values[2] == 1
        self.landing_ready_pub.publish(ready)
        elevator_req = Bool()
        elevator_req.data = values[3] == 1
        self.elevator_request_pub.publish(elevator_req)
        fault = UInt16()
        fault.data = values[9]
        self.fault_code_pub.publish(fault)
        ack = UInt16()
        ack.data = values[13]
        self.ack_pub.publish(ack)

    def _write_uav_reg(self, offset: int, value: int, label: str):
        try:
            self.client.write_single_register(offset, value)
            readback = self.client.read_holding_registers(offset, 1)[0]
            if readback != value:
                raise ModbusProtocolError(
                    f"{label} readback mismatch: expected={value}, got={readback}"
                )
            self._set_connected(True)
            return True, f"{label}: wrote and verified offset=0x{offset:04X}, value={value}"
        except ModbusError as exc:
            self._set_connected(False)
            self.client.close()
            return False, f"{label} failed: {exc}"

    def _srv_prepare_landing(self, request, response):
        del request
        response.success, response.message = self._write_uav_reg(
            0x0000, 1, "prepare_landing / 40001"
        )
        return response

    def _srv_unload_complete(self, request, response):
        del request
        response.success, response.message = self._write_uav_reg(
            0x0001, 1, "notify_unload_complete / 40002"
        )
        return response

    def _srv_clear_uav(self, request, response):
        del request
        ok1, m1 = self._write_uav_reg(0x0000, 0, "clear 40001")
        ok2, m2 = self._write_uav_reg(0x0001, 0, "clear 40002")
        response.success = ok1 and ok2
        response.message = f"{m1}; {m2}"
        return response

    def _srv_reconnect(self, request, response):
        del request
        try:
            self.client.connect()
            self._set_connected(True)
            response.success = True
            response.message = "TCP reconnected"
        except ModbusConnectionError as exc:
            self._set_connected(False)
            response.success = False
            response.message = str(exc)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CabinetBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
