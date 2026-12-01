import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "otis_cabinet_bridge"


class RosSourceContractTests(unittest.TestCase):
    def _source(self, name: str) -> str:
        path = PACKAGE / name
        self.assertTrue(path.is_file(), f"缺少 ROS 2 节点文件：{name}")
        text = path.read_text(encoding="utf-8")
        ast.parse(text, filename=str(path))
        return text

    def test_mock_node_exposes_simulator_control_interfaces(self):
        source = self._source("mock_node.py")
        self.assertIn('"/otis/simulator/set_register_json"', source)
        self.assertIn('"/otis/simulator/reset"', source)
        self.assertIn('"/otis/simulator/events_json"', source)

    def test_web_node_uses_ros_topics_and_named_services(self):
        source = self._source("web_node.py")
        for interface in (
            '"/otis/cabinet/status_json"',
            '"/otis/cabinet/connected"',
            '"/otis/cabinet/prepare_landing"',
            '"/otis/cabinet/notify_unload_complete"',
            '"/otis/cabinet/clear_uav_controls"',
            '"/otis/cabinet/reconnect"',
            '"/otis/simulator/set_register_json"',
            '"/otis/simulator/reset"',
        ):
            with self.subTest(interface=interface):
                self.assertIn(interface, source)
        self.assertIn("_command_lock", source)
        self.assertIn("get_subscription_count", source)

    def test_bridge_does_not_offer_arbitrary_register_write_service(self):
        source = self._source("cabinet_node.py")
        self.assertNotIn("write_register", source)
        self.assertIn("_publish_disconnected_status", source)


if __name__ == "__main__":
    unittest.main()
