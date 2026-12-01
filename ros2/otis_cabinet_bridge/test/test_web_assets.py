from __future__ import annotations

import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
WEB_ROOT = ROOT / "web"


class WebAssetTests(unittest.TestCase):
    def test_required_assets_exist_and_are_non_empty(self) -> None:
        for name in ("index.html", "styles.css", "app.js", "favicon.svg"):
            with self.subTest(name=name):
                path = WEB_ROOT / name
                self.assertTrue(path.is_file(), f"缺少 Web 资源: {name}")
                self.assertGreater(path.stat().st_size, 40, f"Web 资源为空: {name}")

    def test_html_is_localized_accessible_and_uses_local_assets(self) -> None:
        html = (WEB_ROOT / "index.html").read_text(encoding="utf-8")

        self.assertIn('lang="zh-CN"', html)
        self.assertRegex(html, r'<meta\s+name="viewport"')
        self.assertIn('href="/styles.css"', html)
        self.assertIn('src="/app.js"', html)
        self.assertIn('href="/favicon.svg"', html)
        self.assertIn("40001", html)
        self.assertIn("40014", html)
        self.assertIn('aria-live="polite"', html)
        self.assertNotRegex(html, r"\sonclick\s*=")

        external_assets = re.findall(
            r'<(?:script|link)[^>]+(?:src|href)=["\'](https?:)?//', html, re.I
        )
        self.assertEqual(external_assets, [], "WebUI 不得使用外部 CDN")

    def test_javascript_covers_status_commands_and_mock_controls(self) -> None:
        script = (WEB_ROOT / "app.js").read_text(encoding="utf-8")

        for route in (
            "/api/status",
            "/api/commands/prepare-landing",
            "/api/commands/unload-complete",
            "/api/commands/clear-controls",
            "/api/commands/reconnect",
            "/api/simulator/register",
            "/api/simulator/reset",
        ):
            with self.subTest(route=route):
                self.assertIn(route, script)

        self.assertIn("setTimeout", script)
        self.assertIn("window.confirm", script)
        self.assertIn("textContent", script)
        self.assertNotIn("innerHTML", script)
        self.assertNotIn("eval(", script)

    def test_browser_timeout_exceeds_ros_service_timeout(self) -> None:
        script = (WEB_ROOT / "app.js").read_text(encoding="utf-8")
        match = re.search(r"REQUEST_TIMEOUT_MS\s*=\s*(\d+)", script)
        self.assertIsNotNone(match)
        self.assertGreaterEqual(int(match.group(1)), 6000)

    def test_css_prevents_page_overflow_and_has_mobile_focus_states(self) -> None:
        css = (WEB_ROOT / "styles.css").read_text(encoding="utf-8")

        self.assertRegex(css, r"@media\s*\([^)]*max-width")
        self.assertIn("overflow-x: hidden", css)
        self.assertIn("overflow-wrap", css)
        self.assertRegex(css, r":focus-visible")
        self.assertIn("prefers-reduced-motion", css)
        self.assertNotIn("@import", css)


if __name__ == "__main__":
    unittest.main()
