from pathlib import Path
import unittest


PACKAGE_DIR = Path(__file__).resolve().parents[1] / "large_models_examples"


class LargeModelLcdContractTests(unittest.TestCase):
    def source(self, relative_path):
        return (PACKAGE_DIR / relative_path).read_text(encoding="utf-8")

    def test_controller_owns_lcd_session_lifecycle(self):
        source = self.source(
            "large_model_app_control/large_model_app_control_node.py"
        )

        self.assertIn("return f'lm_app:{app or self.current_app}'", source)
        self.assertIn("self.activate_lcd(target)", source)
        self.assertIn("self.deactivate_lcd(active_app)", source)
        self.assertIn("'function_menu_event': 'gameplay_exit'", source)
        self.assertIn("String, 'vocal_detect/asr_result'", source)
        self.assertIn("String, 'tts_node/tts_text'", source)

    def test_voice_device_warning_respects_lcd_ownership(self):
        source = self.source(
            "large_model_app_control/large_model_app_control_node.py"
        )

        self.assertIn("VOICE_DEVICE_STATUS_TOPIC = 'vocal_detect/device_status'", source)
        self.assertIn("EMOTION_TEXT_TOPIC = '/lcd_display/emotion_text'", source)
        self.assertIn(
            "VOICE_DEVICE_WARNING = '语音设备检测到异常，可重新拔插设备再次尝试'",
            source,
        )
        self.assertIn("self.lcd_mode == 'emotion'", source)
        self.assertIn("'hold_until_clear': status != 'connected'", source)
        self.assertIn("self.clear_voice_device_text()", source)
        self.assertIn("not self.awake_client.service_is_ready()", source)
        self.assertIn("if self.voice_device_is_abnormal():", source)

    def test_visual_apps_switch_only_their_lm_app_image_topics(self):
        controller = self.source(
            "large_model_app_control/large_model_app_control_node.py"
        )
        patrol = self.source("llm_visual_patrol.py")
        tracking = self.source("vllm_color_track.py")

        self.assertIn("'/lm_app/line_following/image_result'", controller)
        self.assertIn("'/lm_app/object_tracking/image_result'", controller)
        self.assertIn("self.publish_lcd_mode('camera')", patrol)
        self.assertIn("Image, 'line_following/image_result'", patrol)
        self.assertIn("self.publish_lcd_mode('camera')", tracking)
        self.assertIn("Image, 'object_tracking/image_result'", tracking)

    def test_camera_understanding_waits_for_three_second_preview(self):
        controller = self.source(
            "large_model_app_control/large_model_app_control_node.py"
        )
        camera = self.source("vllm_with_camera.py")

        self.assertIn("CAPTURE_SECONDS = 3.0", controller)
        self.assertIn("'camera_countdown': countdown", controller)
        self.assertIn("self.capture_deadline = time.monotonic() + 3.0", camera)
        self.assertIn("self.wait_for_capture_preview()", camera)

    def test_key2_llm_emotion_has_a_distinct_owner(self):
        source = self.source("function_calling/llm_control.py")

        self.assertIn("EMOTION_OWNER = 'llm_control'", source)
        self.assertIn("'emotion_owner': EMOTION_OWNER", source)


if __name__ == "__main__":
    unittest.main()
