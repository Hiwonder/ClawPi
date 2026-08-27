from pathlib import Path
import unittest


PACKAGE_DIR = Path(__file__).resolve().parents[1]


class VocalDetectUsbRecoveryTests(unittest.TestCase):
    def test_node_keeps_device_state_and_reconnects(self):
        source = (PACKAGE_DIR / "large_models" / "vocal_detect.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("self.kws_lock = threading.RLock()", source)
        self.assertIn("String, '~/device_status'", source)
        self.assertIn("DurabilityPolicy.TRANSIENT_LOCAL", source)
        self.assertIn("def connect_kws(self, force=False):", source)
        self.assertIn("except OSError as exc:", source)
        self.assertIn("serial_handle.in_waiting", source)
        self.assertIn("self.disconnect_kws('wakeup', exc)", source)

    def test_disabling_wakeup_does_not_require_usb_device(self):
        source = (PACKAGE_DIR / "large_models" / "vocal_detect.py").read_text(
            encoding="utf-8"
        )

        disabled_branch = source.index("if not request.data:")
        reconnect_call = source.index(
            "self.start_kws(force_connect=True)", disabled_branch
        )
        self.assertLess(disabled_branch, reconnect_call)
        self.assertIn("response.message = 'wakeup disabled'", source)

    def test_launch_has_delayed_respawn_fallback(self):
        launch_source = (PACKAGE_DIR / "launch" / "vocal_detect.launch.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("respawn=True", launch_source)
        self.assertIn("respawn_delay=2.0", launch_source)


if __name__ == "__main__":
    unittest.main()
