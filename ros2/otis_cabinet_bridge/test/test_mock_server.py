import importlib
import socket
import struct
import sys
import threading
import time
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from otis_cabinet_bridge.modbus_tcp import (  # noqa: E402
    ModbusConfig,
    ModbusConnectionError,
    ModbusExceptionResponse,
    ModbusTcpClient,
)
from otis_cabinet_bridge.registers import BY_ADDRESS, BY_NAME, REGISTERS  # noqa: E402


try:
    mock_server = importlib.import_module("otis_cabinet_bridge.mock_server")
    MOCK_SERVER_IMPORT_ERROR = None
except ModuleNotFoundError as exc:
    if exc.name != "otis_cabinet_bridge.mock_server":
        raise
    mock_server = None
    MOCK_SERVER_IMPORT_ERROR = exc


def recv_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise AssertionError("Modbus server closed the connection early")
        data.extend(chunk)
    return bytes(data)


def exchange(address, pdu, unit_id=1, transaction_id=7):
    request = struct.pack(
        ">HHHB", transaction_id, 0, len(pdu) + 1, unit_id
    ) + pdu
    with socket.create_connection(address, timeout=1.0) as sock:
        sock.settimeout(1.0)
        sock.sendall(request)
        header = recv_exact(sock, 7)
        response_tid, protocol_id, length, response_unit = struct.unpack(
            ">HHHB", header
        )
        body = recv_exact(sock, length - 1)
    return response_tid, protocol_id, response_unit, body


def wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


class RegisterMetadataTests(unittest.TestCase):
    def test_register_metadata_is_complete_and_keeps_existing_lookup_keys(self):
        self.assertEqual(14, len(REGISTERS))
        self.assertEqual(list(range(40001, 40015)), [item.address for item in REGISTERS])
        self.assertEqual(list(range(14)), [item.offset for item in REGISTERS])
        self.assertEqual(
            "uav_landing_prepare_request", BY_ADDRESS[40001].name
        )
        self.assertIs(
            BY_ADDRESS[40001], BY_NAME["uav_landing_prepare_request"]
        )
        self.assertTrue(all(item.chinese_name for item in REGISTERS))
        self.assertTrue(all(item.direction for item in REGISTERS))
        self.assertTrue(all(item.semantics for item in REGISTERS))
        self.assertEqual("uav_to_cabinet", BY_ADDRESS[40001].direction)
        self.assertEqual("cabinet_to_uav", BY_ADDRESS[40003].direction)
        self.assertEqual(
            [40001, 40002],
            [item.address for item in REGISTERS if item.writable_by_uav],
        )


class MockServerTestCase(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(
            MOCK_SERVER_IMPORT_ERROR,
            "otis_cabinet_bridge.mock_server 尚未实现",
        )


class CabinetStateTests(MockServerTestCase):
    def make_state(self, **overrides):
        options = {
            "landing_ready_delay_s": 0.02,
            "elevator_request_delay_s": 0.02,
        }
        options.update(overrides)
        state = mock_server.CabinetState(**options)
        self.addCleanup(state.close)
        return state

    def test_initial_snapshot_contains_all_zero_registers(self):
        state = self.make_state()

        snapshot = state.snapshot()

        self.assertEqual(
            {str(address): 0 for address in range(40001, 40015)},
            snapshot["registers"],
        )
        self.assertEqual([], snapshot["events"])
        self.assertEqual([0] * 14, state.read_registers(0, 14))

    def test_simulator_can_inject_any_uint16_value_and_validates_inputs(self):
        state = self.make_state()

        state.inject_register(40010, 65535)

        self.assertEqual([65535], state.read_registers(9, 1))
        event = state.snapshot()["events"][-1]
        self.assertEqual("simulator", event["source"])
        self.assertEqual(40010, event["address"])
        self.assertEqual(0, event["old_value"])
        self.assertEqual(65535, event["new_value"])
        for address, value in ((40000, 1), (40015, 1), (40010, -1), (40010, 65536)):
            with self.subTest(address=address, value=value):
                with self.assertRaises(ValueError):
                    state.inject_register(address, value)

    def test_modbus_writes_trigger_delayed_business_responses(self):
        state = self.make_state()

        state.write_from_modbus(0, 1)
        self.assertEqual([0], state.read_registers(2, 1))
        self.assertTrue(wait_until(lambda: state.read_registers(2, 1) == [1]))

        state.write_from_modbus(1, 1)
        self.assertEqual([0], state.read_registers(3, 1))
        self.assertTrue(wait_until(lambda: state.read_registers(3, 1) == [1]))

        events = state.snapshot()["events"]
        self.assertTrue(
            any(
                event["source"] == "auto" and event["address"] == 40003
                for event in events
            )
        )
        self.assertTrue(
            any(
                event["source"] == "auto" and event["address"] == 40004
                for event in events
            )
        )

    def test_automatic_response_requires_a_rising_edge(self):
        state = self.make_state(landing_ready_delay_s=0.04)
        state.inject_register(40001, 1)

        state.write_from_modbus(0, 1)
        time.sleep(0.08)

        self.assertEqual([0], state.read_registers(2, 1))

    def test_modbus_state_api_rejects_non_integer_binary_values(self):
        state = self.make_state()

        for value in (True, 1.0, "1", None):
            with self.subTest(value=value):
                with self.assertRaises(mock_server.ModbusRequestError) as context:
                    state.write_from_modbus(0, value)
                self.assertEqual(0x03, context.exception.exception_code)

    def test_repeated_trigger_pulses_cancel_obsolete_response_timers(self):
        state = self.make_state(landing_ready_delay_s=1.0)
        existing_timer_ids = {
            id(thread)
            for thread in threading.enumerate()
            if thread.name.startswith("otis-register-")
        }

        for _ in range(20):
            state.write_from_modbus(0, 1)
            state.write_from_modbus(0, 0)

        self.assertTrue(
            wait_until(
                lambda: not any(
                    thread.name.startswith("otis-register-")
                    and id(thread) not in existing_timer_ids
                    for thread in threading.enumerate()
                ),
                timeout=0.5,
            ),
            "已失效的自动响应定时线程没有及时释放",
        )

    def test_reset_clears_all_registers_and_cancels_pending_responses(self):
        state = self.make_state(
            landing_ready_delay_s=0.08,
            elevator_request_delay_s=0.08,
        )
        state.inject_register(40010, 321)
        state.write_from_modbus(0, 1)
        state.write_from_modbus(1, 1)

        state.reset()
        time.sleep(0.12)

        self.assertEqual([0] * 14, state.read_registers(0, 14))
        self.assertEqual("reset", state.snapshot()["events"][-1]["source"])

    def test_concurrent_injection_produces_consistent_event_sequence(self):
        state = self.make_state(max_events=1000)
        thread_count = 6
        writes_per_thread = 40
        barrier = threading.Barrier(thread_count)
        errors = []

        def worker(worker_id):
            try:
                barrier.wait()
                for value in range(writes_per_thread):
                    state.inject_register(40010 + worker_id % 5, value)
                    state.snapshot()
            except Exception as exc:  # pragma: no cover - asserted below
                errors.append(exc)

        threads = [
            threading.Thread(target=worker, args=(worker_id,))
            for worker_id in range(thread_count)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=2.0)

        self.assertFalse(any(thread.is_alive() for thread in threads))
        self.assertEqual([], errors)
        events = state.snapshot()["events"]
        self.assertEqual(thread_count * writes_per_thread, len(events))
        self.assertEqual(
            list(range(1, len(events) + 1)),
            [event["sequence"] for event in events],
        )


class MockModbusServerTests(MockServerTestCase):
    def setUp(self):
        super().setUp()
        self.state = mock_server.CabinetState(
            landing_ready_delay_s=0.02,
            elevator_request_delay_s=0.02,
        )
        self.server = mock_server.MockModbusServer(
            host="127.0.0.1", port=0, unit_id=1, state=self.state
        )
        self.server.start()
        self.addCleanup(self.server.stop)
        self.addCleanup(self.state.close)

    def assert_exception(self, pdu, expected_code, unit_id=1):
        _, protocol_id, response_unit, body = exchange(
            self.server.address, pdu, unit_id=unit_id
        )
        self.assertEqual(0, protocol_id)
        self.assertEqual(unit_id, response_unit)
        self.assertEqual(bytes([pdu[0] | 0x80, expected_code]), body)

    def test_start_stop_are_idempotent_and_server_can_restart(self):
        self.assertTrue(self.server.running)
        first_address = self.server.address
        self.assertIs(self.server, self.server.start())
        self.assertEqual(first_address, self.server.address)

        self.server.stop()
        self.server.stop()
        self.assertFalse(self.server.running)

        self.assertIs(self.server, self.server.start())
        self.assertTrue(self.server.running)
        _, _, _, body = exchange(
            self.server.address, struct.pack(">BHH", 0x03, 0, 1)
        )
        self.assertEqual(b"\x03\x02\x00\x00", body)

    def test_stop_closes_existing_persistent_client_connections(self):
        client = ModbusTcpClient(
            ModbusConfig(
                host=self.server.address[0],
                port=self.server.address[1],
                unit_id=1,
                timeout_s=0.2,
            )
        )
        self.addCleanup(client.close)
        self.assertEqual([0], client.read_holding_registers(0, 1))

        self.server.stop()

        with self.assertRaises(ModbusConnectionError):
            client.read_holding_registers(0, 1)

    def test_fc03_reads_all_registers_with_big_endian_encoding(self):
        self.state.inject_register(40010, 0xABCD)

        tid, protocol_id, unit_id, body = exchange(
            self.server.address,
            struct.pack(">BHH", 0x03, 0, 14),
            transaction_id=0x1234,
        )

        self.assertEqual(0x1234, tid)
        self.assertEqual(0, protocol_id)
        self.assertEqual(1, unit_id)
        self.assertEqual(0x03, body[0])
        self.assertEqual(28, body[1])
        values = struct.unpack(">14H", body[2:])
        self.assertEqual(0xABCD, values[9])

    def test_existing_client_can_read_and_write_both_uav_registers(self):
        client = ModbusTcpClient(
            ModbusConfig(
                host=self.server.address[0],
                port=self.server.address[1],
                unit_id=1,
                timeout_s=1.0,
            )
        )
        self.addCleanup(client.close)

        client.write_single_register(0, 1)
        client.write_single_register(1, 1)

        self.assertEqual([1, 1], client.read_holding_registers(0, 2))

    def test_fc06_rejects_read_only_registers_and_non_binary_values(self):
        self.assert_exception(struct.pack(">BHH", 0x06, 2, 1), 0x01)
        self.assert_exception(struct.pack(">BHH", 0x06, 0, 2), 0x03)

    def test_invalid_unit_id_returns_gateway_target_exception(self):
        self.assert_exception(
            struct.pack(">BHH", 0x03, 0, 1), 0x0B, unit_id=7
        )

    def test_invalid_addresses_counts_and_pdu_lengths_return_exceptions(self):
        cases = (
            (struct.pack(">BHH", 0x03, 13, 2), 0x02),
            (struct.pack(">BHH", 0x03, 0, 0), 0x03),
            (struct.pack(">BHH", 0x06, 14, 1), 0x02),
            (b"\x03\x00", 0x03),
            (b"\x06\x00", 0x03),
        )
        for pdu, code in cases:
            with self.subTest(pdu=pdu.hex()):
                self.assert_exception(pdu, code)

    def test_unsupported_function_returns_illegal_function(self):
        self.assert_exception(b"\x10\x00\x00", 0x01)

    def test_client_receives_modbus_exception_response(self):
        client = ModbusTcpClient(
            ModbusConfig(
                host=self.server.address[0],
                port=self.server.address[1],
                unit_id=1,
                timeout_s=1.0,
            )
        )
        self.addCleanup(client.close)

        with self.assertRaises(ModbusExceptionResponse) as context:
            client.write_single_register(2, 1)

        self.assertEqual(0x01, context.exception.exception_code)


if __name__ == "__main__":
    unittest.main()
