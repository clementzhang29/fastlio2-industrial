from __future__ import annotations

import json
from typing import Any, Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .mock_server import CabinetState, MockModbusServer


class MockCabinetNode(Node):
    def __init__(self) -> None:
        super().__init__("otis_mock_cabinet")

        self.declare_parameter("bind_address", "127.0.0.1")
        self.declare_parameter("modbus_port", 1502)
        self.declare_parameter("unit_id", 1)
        self.declare_parameter("auto_ready_delay_s", 0.8)
        self.declare_parameter("auto_elevator_request_delay_s", 0.5)
        self.declare_parameter("request_timeout_s", 5.0)

        host = str(self.get_parameter("bind_address").value)
        port = int(self.get_parameter("modbus_port").value)
        unit_id = int(self.get_parameter("unit_id").value)
        ready_delay = float(self.get_parameter("auto_ready_delay_s").value)
        elevator_delay = float(
            self.get_parameter("auto_elevator_request_delay_s").value
        )
        request_timeout = float(self.get_parameter("request_timeout_s").value)

        self.state = CabinetState(
            landing_ready_delay_s=ready_delay,
            elevator_request_delay_s=elevator_delay,
        )
        self.server = MockModbusServer(
            host=host,
            port=port,
            unit_id=unit_id,
            state=self.state,
            request_timeout_s=request_timeout,
        )
        self.server.start()

        self.events_pub = self.create_publisher(
            String, "/otis/simulator/events_json", 10
        )
        self.create_subscription(
            String,
            "/otis/simulator/set_register_json",
            self._on_set_register,
            10,
        )
        self.create_service(
            Trigger, "/otis/simulator/reset", self._on_reset
        )
        self.create_timer(0.5, self._publish_events)

        actual_host, actual_port = self.server.address
        self.get_logger().info(
            f"模拟接驳柜已启动：{actual_host}:{actual_port}，Unit ID={unit_id}"
        )

    def _on_set_register(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
            address, value = self._validate_injection(payload)
            self.state.inject_register(address, value)
            self.get_logger().info(f"模拟寄存器写入：{address}={value}")
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"拒绝模拟寄存器写入：{exc}")

    @staticmethod
    def _validate_injection(payload: Any) -> tuple[int, int]:
        if not isinstance(payload, dict) or set(payload) != {"address", "value"}:
            raise ValueError("消息必须且只能包含 address 和 value")
        address = payload["address"]
        value = payload["value"]
        if type(address) is not int or not 40001 <= address <= 40014:
            raise ValueError("address 必须是 40001..40014 的整数")
        if type(value) is not int or not 0 <= value <= 0xFFFF:
            raise ValueError("value 必须是 0..65535 的整数")
        return address, value

    def _on_reset(self, request, response):
        del request
        try:
            self.state.reset()
            response.success = True
            response.message = "模拟接驳柜已复位"
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _publish_events(self) -> None:
        snapshot: Dict[str, object] = self.state.snapshot()
        message = String()
        message.data = json.dumps(
            snapshot.get("events", []),
            ensure_ascii=False,
            separators=(",", ":"),
        )
        self.events_pub.publish(message)

    def destroy_node(self):
        self.server.stop()
        self.state.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockCabinetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
