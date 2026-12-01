import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class LatestIntegrationContractTests(unittest.TestCase):
    def test_vision_node_exposes_latest_topics_and_sign_parameters(self):
        path = ROOT / "otis_cabinet_bridge" / "vision_pub_node.py"
        source = path.read_text(encoding="utf-8")
        ast.parse(source, filename=str(path))
        for value in ("/fastlio2/lio_odom", "/mavros/vision_pose/pose", "x_sign", "y_sign", "yaw_sign"):
            self.assertIn(value, source)

    def test_package_and_launch_include_vision_node(self):
        setup = (ROOT / "setup.py").read_text(encoding="utf-8")
        package = (ROOT / "package.xml").read_text(encoding="utf-8")
        self.assertIn("vision_pub_node = otis_cabinet_bridge.vision_pub_node:main", setup)
        self.assertIn("<exec_depend>nav_msgs</exec_depend>", package)
        self.assertTrue((ROOT / "launch" / "vision_pub.launch.py").is_file())


if __name__ == "__main__":
    unittest.main()
