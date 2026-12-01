import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class PackageLayoutTests(unittest.TestCase):
    def test_required_runtime_files_are_present(self):
        required = [
            "launch/otis_cabinet_system.launch.py",
            "config/mock.yaml",
            "config/real.yaml",
            "scripts/install_humble_dependencies.sh",
            "scripts/build.sh",
            "scripts/start_mock.sh",
            "scripts/start_real.sh",
            "deploy/otis-cabinet.service",
            "docs/DEPLOY_UBUNTU_22_04.md",
        ]
        missing = [path for path in required if not (ROOT / path).is_file()]
        self.assertEqual([], missing)

    def test_python_sources_and_launch_files_parse(self):
        sources = list((ROOT / "otis_cabinet_bridge").glob("*.py"))
        sources.extend((ROOT / "launch").glob("*.py"))
        self.assertGreaterEqual(len(sources), 8)
        for source in sources:
            with self.subTest(source=source.name):
                ast.parse(source.read_text(encoding="utf-8"), filename=str(source))

    def test_setup_installs_web_launch_config_and_deploy_assets(self):
        setup_text = (ROOT / "setup.py").read_text(encoding="utf-8")
        for required_fragment in (
            '"web"',
            '"deploy"',
            '"scripts"',
            '"mock_cabinet =',
            '"web_gateway =',
        ):
            with self.subTest(fragment=required_fragment):
                self.assertIn(required_fragment, setup_text)

    def test_package_declares_humble_runtime_dependencies(self):
        package_text = (ROOT / "package.xml").read_text(encoding="utf-8")
        for dependency in ("rclpy", "std_msgs", "std_srvs", "ament_index_python"):
            with self.subTest(dependency=dependency):
                self.assertIn(f"<exec_depend>{dependency}</exec_depend>", package_text)

    def test_launch_exposes_real_and_mock_modes(self):
        launch_text = (
            ROOT / "launch" / "otis_cabinet_system.launch.py"
        ).read_text(encoding="utf-8")
        self.assertRegex(launch_text, r'DeclareLaunchArgument\(\s*"mode"')
        self.assertIn('default_value="mock"', launch_text)
        self.assertIn('"mock_cabinet"', launch_text)
        self.assertIn('"web_gateway"', launch_text)

    def test_real_config_uses_documented_cabinet_default(self):
        real_config = (ROOT / "config" / "real.yaml").read_text(encoding="utf-8")
        self.assertIn('cabinet_ip: "192.0.2.10"', real_config)
        self.assertIn("cabinet_port: 502", real_config)
        self.assertIn("simulation_mode: false", real_config)

    def test_legacy_mock_tool_reuses_the_single_mock_implementation(self):
        source = (ROOT / "tools" / "mock_cabinet.py").read_text(encoding="utf-8")
        self.assertIn("otis_cabinet_bridge.mock_server", source)
        self.assertIn("MockModbusServer", source)
        self.assertNotIn("ThreadingHTTPServer", source)
        self.assertNotIn("<html", source.lower())

    def test_installer_configures_the_ros2_signed_repository(self):
        source = (
            ROOT / "scripts" / "install_humble_dependencies.sh"
        ).read_text(encoding="utf-8")
        self.assertIn("packages.ros.org/ros2/ubuntu", source)
        self.assertIn("ros-archive-keyring.gpg", source)
        self.assertIn("signed-by=", source)
        self.assertIn("add-apt-repository universe", source)


if __name__ == "__main__":
    unittest.main()
