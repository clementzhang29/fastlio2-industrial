from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Dict

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .web_core import CommandDispatcher, DashboardHttpServer, DashboardState


SERVICE_NAMES = {
    "prepare_landing": "/otis/cabinet/prepare_landing",
    "unload_complete": "/otis/cabinet/notify_unload_complete",
    "clear_controls": "/otis/cabinet/clear_uav_controls",
    "reconnect": "/otis/cabinet/reconnect",
    "simulator_reset": "/otis/simulator/reset",
}


class CabinetWebNode(Node):
    def __init__(self) -> None:
        super().__init__("otis_cabinet_web")

        self.declare_parameter("bind_address", "127.0.0.1")
        self.declare_parameter("web_port", 8080)
        self.declare_parameter("simulation_mode", True)
        self.declare_parameter("status_stale_after_s", 2.0)
        self.declare_parameter("command_timeout_s", 4.0)

        bind_address = str(self.get_parameter("bind_address").value)
        web_port = int(self.get_parameter("web_port").value)
        self.simulation_mode = bool(
            self.get_parameter("simulation_mode").value
        )
        stale_after = float(
            self.get_parameter("status_stale_after_s").value
        )
        self.command_timeout_s = float(
            self.get_parameter("command_timeout_s").value
        )
        mode = "mock" if self.simulation_mode else "real"

        self.dashboard_state = DashboardState(
            mode=mode,
            stale_after_s=stale_after,
        )
        self.dispatcher = CommandDispatcher()
        self._command_lock = threading.Lock()
        self._clients: Dict[str, object] = {
            key: self.create_client(Trigger, service_name)
            for key, service_name in SERVICE_NAMES.items()
        }
        self._simulator_pub = self.create_publisher(
            String, "/otis/simulator/set_register_json", 10
        )

        self.create_subscription(
            String,
            "/otis/cabinet/status_json",
            self._on_status,
            10,
        )
        self.create_subscription(
            Bool,
            "/otis/cabinet/connected",
            self._on_connected,
            10,
        )

        for command in (
            "prepare_landing",
            "unload_complete",
            "clear_controls",
            "reconnect",
        ):
            self.dispatcher.register(
                command,
                lambda payload, command=command: self._run_serialized(
                    self._call_trigger, command, payload
                ),
            )
        self.dispatcher.register(
            "simulator_register",
            lambda payload: self._run_serialized(
                self._inject_simulator_register, payload
            ),
        )
        self.dispatcher.register(
            "simulator_reset",
            lambda payload: self._run_serialized(
                self._call_trigger, "simulator_reset", payload
            ),
        )

        share = Path(get_package_share_directory("otis_cabinet_bridge"))
        self.http_server = DashboardHttpServer(
            (bind_address, web_port),
            state=self.dashboard_state,
            dispatcher=self.dispatcher,
            web_root=share / "web",
        )
        self._http_thread = threading.Thread(
            target=self.http_server.serve_forever,
            kwargs={"poll_interval": 0.2},
            name="otis-web-http",
            daemon=True,
        )
        self._http_thread.start()
        actual_host, actual_port = self.http_server.server_address[:2]
        self.get_logger().info(
            f"OTIS WebUI 已启动：http://{actual_host}:{actual_port}，模式={mode}"
        )

    def _on_status(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
            self.dashboard_state.update_status(payload)
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"忽略无效 status_json：{exc}")

    def _on_connected(self, message: Bool) -> None:
        self.dashboard_state.set_connected(bool(message.data))

    def _run_serialized(self, handler, *args):
        if not self._command_lock.acquire(blocking=False):
            return False, "已有一条操作指令正在执行，请稍后重试"
        try:
            return handler(*args)
        finally:
            self._command_lock.release()

    def _call_trigger(self, command: str, payload: dict):
        if payload:
            return False, "该命令不接受参数"
        if command == "simulator_reset" and not self.simulation_mode:
            return False, "真实柜模式禁止模拟复位"

        client = self._clients[command]
        service_name = SERVICE_NAMES[command]
        if not client.wait_for_service(timeout_sec=0.5):
            return False, f"ROS 2 服务不可用：{service_name}"

        completed = threading.Event()
        try:
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            self.get_logger().error(f"服务请求发送失败 {service_name}：{exc}")
            return False, f"ROS 2 服务请求发送失败：{service_name}"
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(self.command_timeout_s):
            return False, f"ROS 2 服务调用超时：{service_name}"

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"服务调用失败 {service_name}：{exc}")
            return False, f"ROS 2 服务调用失败：{service_name}"
        if response is None:
            return False, f"ROS 2 服务没有返回结果：{service_name}"
        return bool(response.success), str(response.message)

    def _inject_simulator_register(self, payload: dict):
        if not self.simulation_mode:
            return False, "真实柜模式禁止模拟寄存器写入"
        if self._simulator_pub.get_subscription_count() < 1:
            return False, "模拟柜控制节点尚未连接，请稍后重试"
        message = String()
        message.data = json.dumps(
            {
                "address": payload["address"],
                "value": payload["value"],
            },
            separators=(",", ":"),
        )
        self._simulator_pub.publish(message)
        return True, "模拟寄存器指令已发送"

    def destroy_node(self):
        self.http_server.shutdown()
        self.http_server.server_close()
        if self._http_thread is not threading.current_thread():
            self._http_thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CabinetWebNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
