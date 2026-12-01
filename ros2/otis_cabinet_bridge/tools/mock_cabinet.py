#!/usr/bin/env python3
"""Run the OTIS Modbus TCP simulator without ROS 2.

The full dashboard is provided by the ROS 2 ``web_gateway`` executable. This
compatibility tool intentionally starts only the Modbus server, so it cannot
conflict with the dashboard's HTTP port.
"""
from __future__ import annotations

import argparse
import signal
import threading

from otis_cabinet_bridge.mock_server import CabinetState, MockModbusServer


def parse_args():
    parser = argparse.ArgumentParser(description="OTIS 接驳柜 Modbus TCP 模拟器")
    parser.add_argument("--bind", default="127.0.0.1", help="监听地址")
    parser.add_argument("--modbus-port", type=int, default=1502, help="监听端口")
    parser.add_argument("--unit-id", type=int, default=1, help="Modbus Unit ID")
    parser.add_argument(
        "--ready-delay",
        type=float,
        default=0.8,
        help="40001 上升沿到 40003=1 的延迟秒数",
    )
    parser.add_argument(
        "--elevator-delay",
        type=float,
        default=0.5,
        help="40002 上升沿到 40004=1 的延迟秒数",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    state = CabinetState(
        landing_ready_delay_s=args.ready_delay,
        elevator_request_delay_s=args.elevator_delay,
    )
    server = MockModbusServer(
        host=args.bind,
        port=args.modbus_port,
        unit_id=args.unit_id,
        state=state,
    )
    stopped = threading.Event()

    def request_stop(_signum, _frame):
        stopped.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        server.start()
        host, port = server.address
        print(f"模拟 Modbus TCP：{host}:{port}，Unit ID={args.unit_id}")
        print("按 Ctrl+C 停止。WebUI 请使用 ROS 2 mock 模式启动。")
        stopped.wait()
    finally:
        server.stop()
        state.close()


if __name__ == "__main__":
    main()

