#!/usr/bin/env python3
"""Run the archived OTIS WebUI against an in-process cabinet simulator."""

import argparse
import http.client
import json
import sys
import threading
import time
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1] / "ros2/otis_cabinet_bridge"
sys.path.insert(0, str(PACKAGE))
from otis_cabinet_bridge.mock_server import CabinetState
from otis_cabinet_bridge.web_core import CommandDispatcher, DashboardHttpServer, DashboardState


class SimDashboard(DashboardState):
    def __init__(self, cabinet):
        super().__init__("mock", target="In-process simulator")
        self.cabinet = cabinet

    def snapshot(self):
        self.update_status({"registers": self.cabinet.snapshot()["registers"], "connected": True, "unit_id": 1})
        return super().snapshot()


def make_server(cabinet, port):
    def write(offset):
        def handler(_data):
            cabinet.write_from_modbus(offset, 1)
            return True
        return handler

    def clear(_data):
        for offset in (1, 0):
            cabinet.write_from_modbus(offset, 0)
        return True

    def inject(data):
        cabinet.inject_register(data["address"], data["value"])
        return True

    def reset(_data):
        cabinet.reset()
        return True

    dispatcher = CommandDispatcher({
        "prepare_landing": write(0), "unload_complete": write(1), "clear_controls": clear,
        "reconnect": lambda _: True, "simulator_register": inject, "simulator_reset": reset,
    })
    return DashboardHttpServer(
        ("127.0.0.1", port), state=SimDashboard(cabinet), dispatcher=dispatcher, web_root=PACKAGE / "web",
    )


def smoke(server):
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    host, port = server.server_address
    conn = http.client.HTTPConnection(host, port, timeout=3)

    def request(method, path, body=None):
        headers = {} if body is None else {"Content-Type": "application/json"}
        conn.request(method, path, body, headers)
        response = conn.getresponse()
        data = response.read()
        if response.status != 200:
            raise ValueError(f"{path}: HTTP {response.status}: {data[:200]!r}")
        return data

    def values():
        state = json.loads(request("GET", "/api/status"))
        if state["mode"] != "mock":
            raise ValueError("Unexpected dashboard mode")
        return {int(item["address"]): item["value"] for item in state["registers"]}

    def wait_for(address, value):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if values()[address] == value:
                return
            time.sleep(0.025)
        raise ValueError(f"Register {address} did not reach {value}")

    try:
        request("GET", "/")
        request("GET", "/app.js")
        request("GET", "/styles.css")
        request("POST", "/api/commands/prepare-landing", "{}")
        wait_for(40001, 1)
        wait_for(40003, 1)
        request("POST", "/api/commands/unload-complete", "{}")
        wait_for(40002, 1)
        wait_for(40004, 1)
        wait_for(40001, 1)
        request("POST", "/api/simulator/reset", "{}")
        wait_for(40001, 0)
        wait_for(40002, 0)
        print("WebUI smoke passed (historical cabinet simulator)")
    finally:
        conn.close()
        server.shutdown()
        worker.join()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8096)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("port must be in 0..65535")
    cabinet = CabinetState()
    try:
        with make_server(cabinet, 0 if args.smoke else args.port) as server:
            if args.smoke:
                smoke(server)
            else:
                print(f"OTIS WebUI · simulation · http://127.0.0.1:{server.server_port}/", flush=True)
                server.serve_forever()
    except KeyboardInterrupt:
        return
    finally:
        cabinet.close()


if __name__ == "__main__":
    main()
