from __future__ import annotations

import http.client
import json
import sys
import threading
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from otis_cabinet_bridge.web_core import (  # noqa: E402
    CommandDispatcher,
    DashboardHttpServer,
    DashboardState,
    UnknownCommandError,
)


class FakeClock:
    def __init__(self, value: float = 100.0) -> None:
        self.value = value

    def __call__(self) -> float:
        return self.value


class DashboardStateTests(unittest.TestCase):
    def test_initial_snapshot_contains_complete_register_metadata(self) -> None:
        state = DashboardState(mode="mock", stale_after_s=2.0, clock=FakeClock())

        snapshot = state.snapshot()

        self.assertEqual(snapshot["mode"], "mock")
        self.assertEqual(snapshot["status"], "waiting")
        self.assertFalse(snapshot["connected"])
        self.assertTrue(snapshot["stale"])
        self.assertIsNone(snapshot["data_age_s"])
        self.assertIsNone(snapshot["updated_at"])
        self.assertEqual(len(snapshot["registers"]), 14)
        self.assertEqual(
            [item["address"] for item in snapshot["registers"]],
            list(range(40001, 40015)),
        )
        first = snapshot["registers"][0]
        self.assertEqual(first["offset"], 0)
        self.assertEqual(first["name"], "uav_landing_prepare_request")
        self.assertTrue(first["writable_by_uav"])
        self.assertEqual(first["value"], None)
        self.assertEqual(first["chinese_name"], "无人机降落准备请求")
        self.assertEqual(first["label"], first["chinese_name"])
        self.assertEqual(first["direction"], "uav_to_cabinet")
        self.assertTrue(first["semantics"])

    def test_update_normalizes_ros_status_and_calculates_staleness(self) -> None:
        clock = FakeClock()
        state = DashboardState(
            mode="mock",
            stale_after_s=2.0,
            clock=clock,
            target="127.0.0.1:1502",
        )

        state.update_status(
            {
                "connected": True,
                "cabinet_ip": "127.0.0.1",
                "cabinet_port": 1502,
                "unit_id": 1,
                "registers": {
                    "40001": {"name": "ignored", "value": 1},
                    "40003": {"value": 1},
                    "40010": 7,
                },
            }
        )

        fresh = state.snapshot()
        values = {item["address"]: item["value"] for item in fresh["registers"]}
        self.assertEqual(fresh["status"], "connected")
        self.assertFalse(fresh["stale"])
        self.assertEqual(fresh["data_age_s"], 0.0)
        self.assertEqual(fresh["target"], "127.0.0.1:1502")
        self.assertEqual(fresh["unit_id"], 1)
        self.assertEqual(values[40001], 1)
        self.assertEqual(values[40003], 1)
        self.assertEqual(values[40010], 7)

        clock.value += 2.25
        stale = state.snapshot()
        self.assertEqual(stale["status"], "stale")
        self.assertTrue(stale["stale"])
        self.assertEqual(stale["data_age_s"], 2.25)

        state.set_connected(False)
        self.assertEqual(state.snapshot()["status"], "disconnected")

    def test_accepts_disconnected_ros_snapshot_with_null_register_values(self) -> None:
        state = DashboardState(mode="real")

        state.update_status(
            {
                "connected": False,
                "cabinet_ip": "192.0.2.10",
                "cabinet_port": 502,
                "unit_id": 1,
                "registers": {
                    str(address): {"value": None}
                    for address in range(40001, 40015)
                },
            }
        )

        snapshot = state.snapshot()
        self.assertEqual(snapshot["status"], "disconnected")
        self.assertEqual(snapshot["target"], "192.0.2.10:502")
        self.assertTrue(all(item["value"] is None for item in snapshot["registers"]))

    def test_snapshots_are_isolated_and_updates_are_thread_safe(self) -> None:
        state = DashboardState(mode="real")
        state.update_status({"connected": True, "registers": {"40001": 1}})
        first = state.snapshot()
        first["registers"][0]["value"] = 999
        self.assertEqual(state.snapshot()["registers"][0]["value"], 1)

        errors = []

        def writer(value: int) -> None:
            try:
                for _ in range(100):
                    state.update_status(
                        {"connected": True, "registers": {"40011": value}}
                    )
            except Exception as exc:  # pragma: no cover - assertion aid
                errors.append(exc)

        threads = [threading.Thread(target=writer, args=(value,)) for value in range(8)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()

        self.assertEqual(errors, [])
        snapshot = state.snapshot()
        self.assertEqual(len(snapshot["registers"]), 14)
        task_id = next(item for item in snapshot["registers"] if item["address"] == 40011)
        self.assertIn(task_id["value"], range(8))

    def test_rejects_invalid_mode_and_non_integer_register_values(self) -> None:
        with self.assertRaises(ValueError):
            DashboardState(mode="production")

        state = DashboardState(mode="mock")
        for bad_value in (True, 1.5, "1", -1, 65536):
            with self.subTest(value=bad_value):
                with self.assertRaises((TypeError, ValueError)):
                    state.update_status(
                        {"connected": True, "registers": {"40001": bad_value}}
                    )


class CommandDispatcherTests(unittest.TestCase):
    def test_registers_and_dispatches_callbacks_with_payload(self) -> None:
        dispatcher = CommandDispatcher()
        dispatcher.register(
            "echo", lambda payload: {"ok": True, "message": payload["message"]}
        )

        result = dispatcher.dispatch("echo", {"message": "ready"})

        self.assertEqual(result, {"ok": True, "message": "ready"})
        with self.assertRaises(ValueError):
            dispatcher.register("echo", lambda payload: payload)
        with self.assertRaises(UnknownCommandError):
            dispatcher.dispatch("missing", {})

    def test_normalizes_common_callback_results(self) -> None:
        dispatcher = CommandDispatcher(
            {
                "none": lambda payload: None,
                "bool": lambda payload: False,
                "tuple": lambda payload: (True, "accepted"),
            }
        )

        self.assertEqual(dispatcher.dispatch("none"), {"ok": True})
        self.assertEqual(dispatcher.dispatch("bool"), {"ok": False})
        self.assertEqual(
            dispatcher.dispatch("tuple"), {"ok": True, "message": "accepted"}
        )


class DashboardHttpServerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.calls = []
        self.state = DashboardState(
            mode="mock", stale_after_s=5.0, target="127.0.0.1:1502"
        )
        self.state.update_status(
            {
                "connected": True,
                "registers": {str(address): 0 for address in range(40001, 40015)},
            }
        )
        self.dispatcher = CommandDispatcher()

        def record(name):
            def callback(payload):
                self.calls.append((name, payload))
                return {"ok": True, "message": name}

            return callback

        for name in (
            "prepare_landing",
            "unload_complete",
            "clear_controls",
            "reconnect",
            "simulator_register",
            "simulator_reset",
        ):
            self.dispatcher.register(name, record(name))

        self.server = DashboardHttpServer(
            ("127.0.0.1", 0),
            state=self.state,
            dispatcher=self.dispatcher,
            web_root=ROOT / "web",
            max_body_bytes=128,
        )
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.host, self.port = self.server.server_address

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.0)

    def request(self, method, path, payload=None, raw_body=None, headers=None):
        request_headers = dict(headers or {})
        body = raw_body
        if payload is not None:
            body = json.dumps(payload).encode("utf-8")
            request_headers.setdefault("Content-Type", "application/json")
        connection = http.client.HTTPConnection(self.host, self.port, timeout=2.0)
        connection.request(method, path, body=body, headers=request_headers)
        response = connection.getresponse()
        data = response.read()
        result = (response.status, dict(response.getheaders()), data)
        connection.close()
        return result

    def request_json(self, method, path, payload=None, raw_body=None, headers=None):
        status, response_headers, body = self.request(
            method, path, payload=payload, raw_body=raw_body, headers=headers
        )
        return status, response_headers, json.loads(body.decode("utf-8"))

    def test_serves_only_whitelisted_static_assets(self) -> None:
        expected_types = {
            "/": "text/html",
            "/index.html": "text/html",
            "/styles.css": "text/css",
            "/app.js": "text/javascript",
            "/favicon.svg": "image/svg+xml",
        }
        for path, content_type in expected_types.items():
            with self.subTest(path=path):
                status, headers, body = self.request("GET", path)
                self.assertEqual(status, 200)
                self.assertIn(content_type, headers["Content-Type"])
                self.assertTrue(body)
                self.assertEqual(headers["X-Content-Type-Options"], "nosniff")

        for path in ("/setup.py", "/../setup.py", "/%2e%2e/setup.py", "/web/app.js/extra"):
            with self.subTest(path=path):
                status, _, body = self.request_json("GET", path)
                self.assertEqual(status, 404)
                self.assertFalse(body["ok"])

    def test_health_and_status_endpoints(self) -> None:
        status, headers, health = self.request_json("GET", "/api/health")
        self.assertEqual(status, 200)
        self.assertTrue(health["ok"])
        self.assertEqual(health["mode"], "mock")
        self.assertEqual(headers["Cache-Control"], "no-store")

        status, _, snapshot = self.request_json("GET", "/api/status?cache=0")
        self.assertEqual(status, 200)
        self.assertEqual(snapshot["mode"], "mock")
        self.assertEqual(snapshot["status"], "connected")
        self.assertEqual(len(snapshot["registers"]), 14)

    def test_dispatches_all_business_command_routes(self) -> None:
        routes = {
            "/api/commands/prepare-landing": "prepare_landing",
            "/api/commands/unload-complete": "unload_complete",
            "/api/commands/clear-controls": "clear_controls",
            "/api/commands/reconnect": "reconnect",
        }
        for path, command in routes.items():
            with self.subTest(path=path):
                status, _, result = self.request_json("POST", path, payload={})
                self.assertEqual(status, 200)
                self.assertTrue(result["ok"])
                self.assertEqual(self.calls[-1], (command, {}))

    def test_simulator_routes_validate_and_dispatch(self) -> None:
        status, _, result = self.request_json(
            "POST",
            "/api/simulator/register",
            payload={"address": 40010, "value": 23},
        )
        self.assertEqual(status, 200)
        self.assertTrue(result["ok"])
        self.assertEqual(
            self.calls[-1],
            ("simulator_register", {"address": 40010, "value": 23}),
        )

        status, _, result = self.request_json(
            "POST", "/api/simulator/reset", payload={}
        )
        self.assertEqual(status, 200)
        self.assertTrue(result["ok"])
        self.assertEqual(self.calls[-1], ("simulator_reset", {}))

    def test_rejects_malformed_json_and_non_integer_register_fields(self) -> None:
        invalid_requests = [
            (b"{", "application/json"),
            (b"[]", "application/json"),
            (b'{"address":40010,"value":NaN}', "application/json"),
            (b'{"address":40010,"value":1}', "text/plain"),
        ]
        for raw_body, content_type in invalid_requests:
            with self.subTest(body=raw_body):
                status, _, result = self.request_json(
                    "POST",
                    "/api/simulator/register",
                    raw_body=raw_body,
                    headers={"Content-Type": content_type},
                )
                self.assertIn(status, (400, 415))
                self.assertFalse(result["ok"])

        invalid_payloads = [
            {"address": "40010", "value": 1},
            {"address": 40010, "value": "1"},
            {"address": 40010, "value": True},
            {"address": 40000, "value": 1},
            {"address": 40015, "value": 1},
            {"address": 40010, "value": -1},
            {"address": 40010, "value": 65536},
            {"address": 40010, "value": 1, "extra": 2},
        ]
        for payload in invalid_payloads:
            with self.subTest(payload=payload):
                status, _, result = self.request_json(
                    "POST", "/api/simulator/register", payload=payload
                )
                self.assertEqual(status, 400)
                self.assertFalse(result["ok"])

    def test_post_requires_json_content_type_even_with_an_empty_body(self) -> None:
        call_count = len(self.calls)

        status, _, result = self.request_json(
            "POST", "/api/commands/prepare-landing", raw_body=b""
        )

        self.assertEqual(status, 415)
        self.assertFalse(result["ok"])
        self.assertEqual(len(self.calls), call_count)

    def test_returns_404_405_413_and_unavailable_handler_statuses(self) -> None:
        status, _, _ = self.request_json("GET", "/api/not-found")
        self.assertEqual(status, 404)

        status, headers, _ = self.request_json("POST", "/api/status", payload={})
        self.assertEqual(status, 405)
        self.assertEqual(headers["Allow"], "GET")

        status, headers, _ = self.request_json(
            "GET", "/api/commands/prepare-landing"
        )
        self.assertEqual(status, 405)
        self.assertEqual(headers["Allow"], "POST")

        status, _, result = self.request_json(
            "POST",
            "/api/commands/reconnect",
            raw_body=b"x" * 129,
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(status, 413)
        self.assertFalse(result["ok"])

        self.dispatcher.unregister("reconnect")
        status, _, result = self.request_json(
            "POST", "/api/commands/reconnect", payload={}
        )
        self.assertEqual(status, 503)
        self.assertFalse(result["ok"])

    def test_real_mode_forbids_both_simulator_routes(self) -> None:
        real_state = DashboardState(mode="real")
        server = DashboardHttpServer(
            ("127.0.0.1", 0),
            state=real_state,
            dispatcher=self.dispatcher,
            web_root=ROOT / "web",
        )
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        host, port = server.server_address
        try:
            for path, payload in (
                ("/api/simulator/register", {"address": 40003, "value": 1}),
                ("/api/simulator/reset", {}),
            ):
                with self.subTest(path=path):
                    connection = http.client.HTTPConnection(host, port, timeout=2.0)
                    body = json.dumps(payload).encode("utf-8")
                    connection.request(
                        "POST",
                        path,
                        body=body,
                        headers={"Content-Type": "application/json"},
                    )
                    response = connection.getresponse()
                    data = json.loads(response.read().decode("utf-8"))
                    connection.close()
                    self.assertEqual(response.status, 403)
                    self.assertFalse(data["ok"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
