import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class MissionSourceContractTests(unittest.TestCase):
    def test_mission_node_declares_required_mavros_and_cabinet_interfaces(self):
        path = ROOT / "otis_cabinet_bridge" / "mission_node.py"
        source = path.read_text(encoding="utf-8")
        ast.parse(source, filename=str(path))
        for text in (
            '"/mavros/state"',
            '"/mavros/extended_state"',
            '"/mavros/set_mode"',
            '"/mavros/cmd/arming"',
            '"/mavros/cmd/takeoff"',
            '"/otis/cabinet/prepare_landing"',
            '"/otis/cabinet/notify_unload_complete"',
            '"AUTO.LAND"',
            '"AUTO.RTL"',
            '"/mavros/actuator_control"',
        ):
            with self.subTest(text=text):
                self.assertIn(text, source)


if __name__ == "__main__":
    unittest.main()
