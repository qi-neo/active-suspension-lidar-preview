"""Privacy checks use fictitious values only, including in subprocess fixtures."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
from privacy_scan import scan_repository, structural_category


class PrivacyTests(unittest.TestCase):
    def test_labeled_values(self):
        for key, value, expected in (
            ("WIFI_SSID", "Fixture Network", "wifi-name"),
            ("MAIXCAM_AUTH_TOKEN", "synthetic-token", "credential"),
            ("WIFI_PASSWORD", "synthetic-password", "credential"),
            ("student_id", "TEST-ID-00001", "student-id"),
            ("个人邮箱", "student@example.test", "email"),
        ):
            line = f'{key} = "{value}"'
            with self.subTest(key=key):
                self.assertEqual(structural_category(line), expected)
        key = "WIFI_SSID"
        self.assertEqual(structural_category(f'#define {key} "Fixture Network"'), "wifi-name")
        self.assertEqual(structural_category('| 学号 | `TEST-ID-00001` | fixture |'), "student-id")

    def test_placeholders_and_prose(self):
        for key, value in (
            ("WIFI_SSID", "YOUR_WIFI_SSID"),
            ("WIFI_PASSWORD", "<YOUR_WIFI_PASSWORD>"),
            ("AUTH_TOKEN", ""),
            ("个人邮箱", "<YOUR_PERSONAL_EMAIL>"),
        ):
            self.assertIsNone(structural_category(f'{key} = "{value}"'))
        self.assertIsNone(structural_category('`AUTH_TOKEN` defaults to an empty string'))
        self.assertIsNone(structural_category('AUTH_TOKEN = os.environ.get("AUTH_TOKEN", "")'))

    def test_scan_filters_and_redacts(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "repo"
            root.mkdir()
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            (root / ".gitignore").write_text(".env\nsecrets.h\n", encoding="utf-8")
            token = "fixture-denylist-value"
            (root / ".env").write_text(token, encoding="utf-8")
            (root / "secrets.h").write_text(token, encoding="utf-8")
            (root / "artifact.bin").write_bytes(b"\0" + token.encode())
            (root / "examples").mkdir()
            (root / "examples" / "policy.md").write_text(f"fixture text {token}\n", encoding="utf-8")
            (root / f"{token}.md").write_text("fixture path", encoding="utf-8")
            (root / "checks").mkdir()
            # This file is intentionally called a checker: it is not exempt.
            (root / "checks" / "check_privacy.py").write_text(
                'WIFI_' + 'SSID = "Fixture Network"\n', encoding="utf-8"
            )
            path = Path(tmp) / "denylist.txt"
            path.write_text(token + "\n", encoding="utf-8")
            _, bare = scan_repository(root, [])
            self.assertEqual(bare, ["checks/check_privacy.py:1 [wifi-name]"])
            _, findings = scan_repository(root, ["--denylist", str(path)])
            joined = "\n".join(findings)
            self.assertIn("examples/policy.md:1 [local-denylist]", joined)
            self.assertIn("[redacted].md: [local-denylist] path", joined)
            self.assertNotIn(token, joined)
            self.assertNotIn("Fixture Network", joined)

            subprocess.run(["git", "-C", str(root), "add", "-f", "secrets.h"], check=True)
            _, findings = scan_repository(root, [])
            self.assertIn("secrets.h: [local-config] do not track this file", findings)
            _, errors = scan_repository(root, ["--denylist", str(root / ".env")])
            self.assertEqual(errors, ["denylist must be outside the repository"])


if __name__ == "__main__":
    unittest.main()
