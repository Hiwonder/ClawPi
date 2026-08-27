#!/usr/bin/env python3
# encoding: utf-8
"""
Large Model App Controller — manage task_start exclusivity across all LLM apps.
Switch active app via ~/function (SetInt64). Only one app runs at a time.
On init, polls ~/init_finish of each app. Plays startup audio on switch.
"""
import base64
import importlib
import json
import math
import os
import re
import subprocess
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from openai import OpenAI
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from ros_robot_controller_msgs.msg import BuzzerState
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, Empty, SetBool
from large_models_msgs.srv import SetApiKey, SetModel
from interfaces.srv import SetInt64, SetString
from app.common import Heart
from large_models import config as cfg
from large_models.config import start_audio_path
from lcd_display_pkg.lcd_socket_common import DisplaySocketClient

APP_INDEX = {
    1: 'llm_chat', 2: 'llm_control_move', 3: 'llm_visual_patrol',
    4: 'vllm_track', 5: 'vllm_with_camera', 6: 'llm_weather',
}

APP_NODES = {
    'llm_chat':          {'node': 'llm_chat'},
    'llm_control_move':  {'node': 'llm_control_move'},
    'vllm_track':        {'node': 'vllm_track'},
    'llm_visual_patrol': {'node': 'llm_visual_patrol'},
    'vllm_with_camera':  {'node': 'vllm_with_camera'},
    'llm_weather':       {'node': 'llm_weather'},
}

LCD_EVENT_TOPIC = '/lm_app/lcd_event'
EMOTION_TOPIC = '/lcd_display/emotion'
EMOTION_TEXT_TOPIC = '/lcd_display/emotion_text'
VOICE_DEVICE_STATUS_TOPIC = 'vocal_detect/device_status'
EMOTION_HEARTBEAT_SERVICE = '/emotion_to_lcd/heartbeat'
IMAGE_HEARTBEAT_SERVICE = '/image_to_lcd/heartbeat'
IMAGE_TOPIC_SERVICE = '/image_to_lcd/set_image_topic'
IMAGE_RUNNING_SERVICE = '/image_to_lcd/set_running'
IMAGE_PAUSE_SERVICE = '/image_to_lcd/pause'
LM_APP_IMAGE_TOPICS = {
    'llm_visual_patrol': '/lm_app/line_following/image_result',
    'vllm_track': '/lm_app/object_tracking/image_result',
}
KEY2_GAMEPLAY_NODES = (
    '/face_track',
    '/arm_hand_control',
    '/body_control',
    '/llm_control',
)
EMOTION_IDLE = '空闲状态'
EMOTION_LISTENING = '聆听'
EMOTION_THINKING = '空闲状态'
EMOTION_TALKING = '说话'
EMOTION_LOOP_FOREVER = 0
EMOTION_SCALE = 0.85
CAPTURE_SECONDS = 3.0
CAPTURE_OWNER = 'lm_app:vllm_with_camera'
VOICE_DEVICE_WARNING = '语音设备检测到异常，可重新拔插设备再次尝试'
VOICE_DEVICE_MESSAGES = {
    'disconnected': VOICE_DEVICE_WARNING,
    'reconnecting': VOICE_DEVICE_WARNING,
    'connected': '语音设备已恢复',
}


class LargeModelAppController(Node):
    def __init__(self, name):
        super().__init__(name)
        self.log = self.get_logger()
        self.current_app = None
        self.app_init_status = {k: False for k in APP_NODES}
        self.network_cache = False
        self.config_cache = ''
        self.lcd_lock = threading.RLock()
        self.lcd_mode = 'inactive'
        self.lcd_emotion = EMOTION_IDLE
        self.voice_device_status = 'unknown'
        self.voice_overlay_active = False
        self.capture_deadline = 0.0
        self.capture_frame = None
        self.capture_interrupt_emotion = False
        self.cv_bridge = CvBridge()
        self.lcd_client = DisplaySocketClient('127.0.0.1', 8765, timeout=1.0)
        self.cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 5)
        self.emotion_pub = self.create_publisher(String, EMOTION_TOPIC, 10)
        self.emotion_text_pub = self.create_publisher(String, EMOTION_TEXT_TOPIC, 10)
        self.awake_client = self.create_client(SetBool, 'vocal_detect/enable_wakeup')
        self.agent_set_model = self.create_client(SetModel, 'agent_process/set_model')
        self.emotion_heartbeat_client = self.create_client(
            SetBool, EMOTION_HEARTBEAT_SERVICE)
        self.image_heartbeat_client = self.create_client(
            SetBool, IMAGE_HEARTBEAT_SERVICE)
        self.image_topic_client = self.create_client(
            SetString, IMAGE_TOPIC_SERVICE)
        self.image_running_client = self.create_client(
            SetBool, IMAGE_RUNNING_SERVICE)
        self.image_pause_client = self.create_client(
            Trigger, IMAGE_PAUSE_SERVICE)
        self.key2_exit_clients = [
            self.create_client(Trigger, f'{node}/exit')
            for node in KEY2_GAMEPLAY_NODES
        ]
        self.create_subscription(String, LCD_EVENT_TOPIC, self.on_lcd_event, 10)
        voice_status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            VOICE_DEVICE_STATUS_TOPIC,
            self.on_voice_device_status,
            voice_status_qos,
        )
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.on_wakeup, 10)
        self.create_subscription(String, 'vocal_detect/asr_result', self.on_asr_text, 10)
        self.create_subscription(String, 'tts_node/tts_text', self.on_assistant_text, 10)
        self.create_subscription(Bool, 'tts_node/play_finish', self.on_tts_finish, 10)
        self.create_subscription(Image, '/image_raw', self.on_camera_image, 1)
        # build per-app clients
        self.running = {}; self.init = {}; self.enter = {}; self.exit = {}
        for key, cfg_d in APP_NODES.items():
            node = cfg_d['node']
            self.running[key] = self.create_client(SetBool, f'/{node}/set_running')
            self.init[key] = self.create_client(Empty, f'/{node}/init_finish')
            self.enter[key] = self.create_client(Trigger, f'/{node}/enter')
            self.exit[key] = self.create_client(Trigger, f'/{node}/exit')

        cb = ReentrantCallbackGroup()
        self.create_service(SetInt64, '~/function', self.on_function, callback_group=cb)
        self.create_service(Trigger, '~/get_status', self.on_get_status, callback_group=cb)
        self.create_service(Trigger, '~/stop_large_model_apps', self.on_stop_all, callback_group=cb)

        self.all_ready = False
        self.ready_check_finished = False
        self.create_timer(1.0, self.wait_ready)
        self.create_timer(2.0, self.check_network_timer_cb)  # background network check every 2s
        self.create_timer(1.0, self.lcd_heartbeat_timer_cb)
        self.create_timer(0.1, self.capture_timer_cb)
        self.check_api_keys_on_startup()
        Heart(self, self.get_name() + '/heartbeat', 10, lambda _: self.stop_all())
        self.create_service(
            Trigger, '~/init_finish', self.get_node_state, callback_group=cb)

    # ── helpers ──────────────────────────────────────────────────
    def invoke(self, client, data=True):
        """Call Trigger, SetBool, or SetString without waiting."""
        if client.wait_for_service(timeout_sec=0.5):
            if client.srv_type == SetBool:
                req = SetBool.Request(); req.data = data
                client.call_async(req)
            elif client.srv_type == SetString:
                req = SetString.Request(); req.data = str(data)
                client.call_async(req)
            else:
                client.call_async(Trigger.Request())
        else:
            self.log.warn(f'[{client.srv_name}] unreachable', throttle_duration_sec=5.0)

    def invoke_sync(self, client, data=True, timeout_sec=1.0):
        """Call a service and wait briefly for completion."""
        if not client.wait_for_service(timeout_sec=0.5):
            self.log.warn(f'[{client.srv_name}] unreachable', throttle_duration_sec=5.0)
            return None
        if client.srv_type == SetBool:
            req = SetBool.Request(); req.data = data
        elif client.srv_type == SetString:
            req = SetString.Request(); req.data = str(data)
        else:
            req = Trigger.Request()
        future = client.call_async(req)
        end_time = self.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while rclpy.ok() and not future.done():
            if self.get_clock().now().nanoseconds >= end_time:
                self.log.warn(f'[{client.srv_name}] timeout', throttle_duration_sec=5.0)
                return None
            time.sleep(0.01)
        return future.result() if future.done() else None

    # -- LCD session ownership -------------------------------------
    def lcd_owner(self, app=None):
        return f'lm_app:{app or self.current_app}'

    def publish_emotion(self, emotion=None):
        with self.lcd_lock:
            app = self.current_app
            if not app:
                return
            if emotion is not None:
                self.lcd_emotion = emotion
            emotion = self.lcd_emotion
            mode = self.lcd_mode
        if mode != 'emotion':
            return
        payload = {
            'screen': 'emotion',
            'emotion': emotion,
            'loop_count': EMOTION_LOOP_FOREVER,
            'emotion_scale': EMOTION_SCALE,
            'emotion_owner': self.lcd_owner(app),
        }
        self.emotion_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def stop_emotion(self, app):
        payload = {
            'command': 'stop_emotion',
            'emotion_owner': self.lcd_owner(app),
        }
        self.emotion_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def publish_voice_device_text(self, status):
        text = VOICE_DEVICE_MESSAGES.get(status)
        if not text:
            return
        with self.lcd_lock:
            app = self.current_app
            show_now = app is not None and self.lcd_mode == 'emotion'
        if not show_now:
            return
        payload = {
            'text': text,
            'role': 'assistant',
            'streaming': False,
            'hold_until_clear': status != 'connected',
            'duration_seconds': 2.5 if status == 'connected' else 6.0,
            'emotion_owner': self.lcd_owner(app),
        }
        self.emotion_text_pub.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))
        with self.lcd_lock:
            self.voice_overlay_active = status != 'connected'

    def clear_voice_device_text(self):
        with self.lcd_lock:
            if not self.voice_overlay_active:
                return False
            self.voice_overlay_active = False
        payload = {
            'command': 'clear_emotion_text',
            'emotion_owner': self.lcd_owner(),
        }
        self.emotion_text_pub.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))
        return True

    def on_voice_device_status(self, message):
        status = message.data.strip().lower()
        if status not in VOICE_DEVICE_MESSAGES:
            return
        with self.lcd_lock:
            previous = self.voice_device_status
            self.voice_device_status = status
            show_now = self.current_app is not None and self.lcd_mode == 'emotion'

        if status == 'connected':
            had_warning = self.clear_voice_device_text()
            if show_now and (had_warning or previous in {'disconnected', 'reconnecting'}):
                self.publish_voice_device_text('connected')
        elif show_now:
            self.publish_voice_device_text(status)

    def voice_device_is_abnormal(self):
        with self.lcd_lock:
            status = self.voice_device_status
        return status != 'connected' or not self.awake_client.service_is_ready()

    def pause_image_display(self):
        if self.image_pause_client.wait_for_service(timeout_sec=0.2):
            self.invoke_sync(self.image_pause_client, timeout_sec=0.5)

    def show_function_menu(self):
        response = self.lcd_client.send({
            'screen': 'functions',
            'selected_index': -1,
            'function_menu_event': 'gameplay_exit',
            'interrupt_emotion': True,
        })
        if not response or not response.get('ok'):
            self.log.warn('Unable to restore the LCD function menu')

    def stop_key2_gameplays(self):
        """Release Key2 gameplay ownership before lm_app takes the LCD."""
        for client in self.key2_exit_clients:
            if not client.wait_for_service(timeout_sec=0.05):
                continue
            response = self.invoke_sync(client, timeout_sec=0.8)
            if response is not None and not response.success:
                self.log.warn(
                    f'[{client.srv_name}] refused lm_app takeover: {response.message}')

    def activate_lcd(self, app):
        self.pause_image_display()
        self.clear_voice_device_text()
        with self.lcd_lock:
            self.lcd_mode = 'emotion'
            self.lcd_emotion = EMOTION_IDLE
            self.capture_deadline = 0.0
            self.capture_frame = None
            self.capture_interrupt_emotion = False
            self.voice_overlay_active = False
        self.publish_emotion(EMOTION_IDLE)
        if self.voice_device_is_abnormal():
            self.publish_voice_device_text('disconnected')
        self.log.info(f'[lcd] owner={self.lcd_owner(app)}, mode=emotion')

    def deactivate_lcd(self, app, *, show_functions=True):
        self.pause_image_display()
        with self.lcd_lock:
            self.lcd_mode = 'inactive'
            self.capture_deadline = 0.0
            self.capture_frame = None
            self.capture_interrupt_emotion = False
            self.voice_overlay_active = False
        self.stop_emotion(app)
        if show_functions:
            self.show_function_menu()
        self.log.info(f'[lcd] released owner={self.lcd_owner(app)}')

    def set_image_mode(self, app):
        topic = LM_APP_IMAGE_TOPICS.get(app)
        if not topic:
            self.log.warn(f'[lcd] no image topic configured for {app}')
            return
        topic_response = self.invoke_sync(
            self.image_topic_client, topic, timeout_sec=1.0)
        if topic_response is None or not topic_response.success:
            self.log.warn(f'[lcd] unable to select {topic}')
            return
        running_response = self.invoke_sync(
            self.image_running_client, True, timeout_sec=1.0)
        if running_response is None or not running_response.success:
            self.log.warn(f'[lcd] unable to start image display for {topic}')
            return
        with self.lcd_lock:
            if self.current_app != app:
                return
            self.lcd_mode = 'camera'
        self.log.info(f'[lcd] owner={self.lcd_owner(app)}, topic={topic}')

    def restore_emotion_mode(self, app):
        if self.current_app != app:
            return
        self.pause_image_display()
        with self.lcd_lock:
            if self.current_app != app:
                return
            self.lcd_mode = 'emotion'
            self.capture_deadline = 0.0
            self.capture_frame = None
            emotion = self.lcd_emotion
        self.publish_emotion(emotion)
        if self.voice_device_is_abnormal():
            self.publish_voice_device_text('disconnected')
        self.log.info(f'[lcd] owner={self.lcd_owner(app)}, restored emotion')

    def on_lcd_event(self, message):
        try:
            event = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            self.log.warn(f'[lcd] ignored malformed event: {message.data!r}')
            return
        app = str(event.get('app', '')).strip()
        mode = str(event.get('mode', '')).strip().lower()
        if not app or app != self.current_app:
            return
        if mode == 'camera':
            self.set_image_mode(app)
        elif mode == 'emotion':
            self.restore_emotion_mode(app)

    def set_emotion_state(self, emotion):
        with self.lcd_lock:
            if not self.current_app:
                return
            self.lcd_emotion = emotion
            show_now = self.lcd_mode == 'emotion'
        if show_now:
            self.publish_emotion(emotion)

    def on_wakeup(self, message):
        if message.data:
            self.set_emotion_state(EMOTION_LISTENING)

    def on_asr_text(self, message):
        if not message.data.strip() or not self.current_app:
            return
        self.set_emotion_state(EMOTION_THINKING)
        if self.current_app == 'vllm_with_camera':
            self.start_capture_preview()

    def on_assistant_text(self, message):
        if message.data.strip():
            self.set_emotion_state(EMOTION_TALKING)

    def on_tts_finish(self, message):
        if message.data:
            self.set_emotion_state(EMOTION_IDLE)
            if self.voice_device_is_abnormal():
                self.publish_voice_device_text('disconnected')

    def on_camera_image(self, message):
        with self.lcd_lock:
            capture_active = (
                self.current_app == 'vllm_with_camera'
                and self.lcd_mode == 'capture'
            )
        if not capture_active:
            return
        try:
            frame = self.cv_bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except Exception as exc:
            self.log.warn(
                f'[lcd] camera frame conversion failed: {exc}',
                throttle_duration_sec=2.0)
            return
        with self.lcd_lock:
            if self.current_app == 'vllm_with_camera' and self.lcd_mode == 'capture':
                self.capture_frame = frame

    def start_capture_preview(self):
        self.pause_image_display()
        with self.lcd_lock:
            if self.current_app != 'vllm_with_camera':
                return
            self.lcd_mode = 'capture'
            self.capture_deadline = time.monotonic() + CAPTURE_SECONDS
            self.capture_frame = None
            self.capture_interrupt_emotion = True
        self.log.info('[lcd] camera understanding preview started for 3 seconds')

    def capture_timer_cb(self):
        with self.lcd_lock:
            if self.lcd_mode != 'capture' or self.current_app != 'vllm_with_camera':
                return
            now = time.monotonic()
            if now >= self.capture_deadline:
                self.lcd_mode = 'emotion'
                self.capture_deadline = 0.0
                self.capture_frame = None
                emotion = self.lcd_emotion
                restore = True
                frame = None
                interrupt_emotion = False
                countdown = None
            else:
                restore = False
                frame = self.capture_frame
                interrupt_emotion = self.capture_interrupt_emotion
                countdown = max(1, math.ceil(self.capture_deadline - now))
        if restore:
            self.publish_emotion(emotion)
            if self.voice_device_is_abnormal():
                self.publish_voice_device_text('disconnected')
            self.log.info('[lcd] camera understanding preview complete; restored emotion')
            return
        if frame is None:
            return
        ok, encoded = cv2.imencode(
            '.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return
        response = self.lcd_client.send({
            'screen': 'camera',
            'title': '',
            'image_base64': base64.b64encode(encoded.tobytes()).decode('ascii'),
            'fit_mode': 'cover',
            'camera_owner': CAPTURE_OWNER,
            'camera_countdown': countdown,
            'interrupt_emotion': interrupt_emotion,
            'save_preview': False,
        })
        if response and response.get('ok') and interrupt_emotion:
            with self.lcd_lock:
                self.capture_interrupt_emotion = False

    def lcd_heartbeat_timer_cb(self):
        with self.lcd_lock:
            active = self.current_app is not None and self.lcd_mode != 'inactive'
            image_active = active and self.lcd_mode == 'camera'
            emotion_active = active and self.lcd_mode == 'emotion'
            voice_status = self.voice_device_status
            voice_warning = self.voice_overlay_active
        if active and self.emotion_heartbeat_client.service_is_ready():
            self.invoke(self.emotion_heartbeat_client, True)
        if image_active and self.image_heartbeat_client.service_is_ready():
            self.invoke(self.image_heartbeat_client, True)
        if emotion_active and voice_status == 'connected':
            if self.awake_client.service_is_ready() and voice_warning:
                if self.clear_voice_device_text():
                    self.publish_voice_device_text('connected')
            elif not self.awake_client.service_is_ready() and not voice_warning:
                self.publish_voice_device_text('disconnected')

    def set_wakeup(self, enable):
        """Enable or disable vocal_detect wakeup  (启用/禁用语音唤醒)"""
        req = SetBool.Request(); req.data = enable
        self.awake_client.call_async(req)

    def play_start_audio(self):
        """Load the heavy speech extension only when audio is actually needed."""
        def play():
            try:
                from speech import speech
                speech.play_audio(start_audio_path)
            except Exception as e:
                self.log.error(f'[audio] failed to play startup audio: {e}')

        threading.Thread(target=play, daemon=True).start()

    def stop_all(self):
        """Stop robot and all apps  (停止机器人和所有 App)"""
        active_app = self.current_app
        threading.Thread(target=lambda: self.cmd_vel_pub.publish(Twist()), daemon=True).start()
        for k in APP_NODES:
            self.invoke(self.running[k], False)
            self.invoke_sync(self.exit[k])
        if active_app:
            self.deactivate_lcd(active_app)
        self.current_app = None
        self.set_wakeup(False)

    def key_patterns(self, lang):
        if lang == 'Chinese':
            return [('llm', cfg.aliyun_api_key), ('vllm', cfg.stepfun_api_key)]
        return [('llm', cfg.llm_api_key), ('vllm', cfg.vllm_api_key)]

    def read_config(self):
        return dict(self.key_patterns(os.environ.get('ASR_LANGUAGE', 'Chinese')))

    # ── readiness ────────────────────────────────────────────────
    def wait_ready(self):
        if self.all_ready:
            return
        self.all_ready = True
        for k in APP_NODES:
            if not self.running[k].wait_for_service(timeout_sec=0.0):
                self.all_ready = False
            if not self.app_init_status[k]:
                if self.init[k].wait_for_service(timeout_sec=0.0):
                    self.app_init_status[k] = True
                    self.log.info(f'[{k}] init_ok')
                else:
                    self.all_ready = False
        self.ready_check_finished = True
        if self.all_ready:
            self.log.info('[init] all_ready')
            self.stop_all()
            self.set_wakeup(False)  # no app active → disable wakeup

    # ── services ─────────────────────────────────────────────────
    def get_node_state(self, request, response):
        if not self.ready_check_finished:
            response.success = False
            response.message = 'checking'
            return response

        response.success = self.all_ready
        response.message = 'ready' if self.all_ready else 'some app services are not ready'
        return response

    def on_get_status(self, req, res):
        res.success = True
        res.message = f'current=[{self.current_app or "None"}]\n' + '\n'.join(
            f'  {k}: {"ACTIVE" if self.current_app == k else "idle"}({"ready" if v else "wait"})'
            for k, v in self.app_init_status.items())
        return res

    def on_stop_all(self, req, res):
        active_app = self.current_app
        if active_app:
            self.invoke(self.running[active_app], False)
            self.invoke_sync(self.exit[active_app])
            self.deactivate_lcd(active_app)
        self.current_app = None
        self.set_wakeup(False)
        res.success = True; res.message = f'[{self.current_app or "None"}] stopped'
        self.log.info('[stop] app stopped')
        return res

    def on_function(self, req, res):
        target = APP_INDEX.get(req.data)
        if target is None:
            res.success = False; res.message = f'[{req.data}] unknown, avail={APP_INDEX}'
            self.log.error(res.message); return res
        if not self.app_init_status.get(target):
            res.success = False; res.message = f'[{target}] not ready'
            self.log.warn(res.message); return res

        old = self.current_app
        if old:
            self.invoke(self.running[old], False)
            self.invoke_sync(self.exit[old])
        else:
            self.stop_key2_gameplays()
        self.current_app = target

        self.play_start_audio()
        enter_response = self.invoke_sync(self.enter[target])
        if enter_response is None or not enter_response.success:
            self.current_app = None
            self.set_wakeup(False)
            self.show_function_menu()
            res.success = False
            res.message = f'[{target}] enter failed'
            self.log.error(res.message)
            return res
        self.activate_lcd(target)
        self.invoke(self.running[target], True)
        self.set_wakeup(True)  # app active → enable wakeup

        res.success = True; res.message = f'[{old or "None"}] -> [{target}]'
        self.log.info(f'\033[1;32m{res.message}\033[0m')
        return res

    # ── network (background, cached) ─────────────────────────────
    def check_network(self):
        return self.network_cache  # cached value, updated by background timer

    def check_network_timer_cb(self):
        self.network_cache = self.do_check_network()

    def do_check_network(self):
        """Loop curl until 2 successes, then return True  (curl 累计成功 2 次返回 True)"""
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        url = 'www.baidu.com' if lang == 'Chinese' else 'www.google.com'
        success = 0
        for _ in range(5):  # max 5 attempts
            try:
                r = subprocess.run(
                    ['curl', '-s', '--connect-timeout', '2', '--max-time', '3', url],
                    capture_output=True, timeout=5)
                if r.returncode == 0:
                    success += 1
                    if success >= 2:
                        return True
            except Exception:
                pass
        return False

    # ── API key management ───────────────────────────────────────
    def check_api_keys_on_startup(self):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        content = self.read_config()
        if not content:
            self.log.warn('[api_key] cannot read config'); return
        vals = {k: value or 'None' for k, value in content.items()}
        net = self.check_network()
        self.log.info(f'[api_key] {{"network":{json.dumps(net)},"language":{json.dumps(lang)},"llm_key":{json.dumps(vals["llm"])},"vllm_key":{json.dumps(vals["vllm"])}}}')

    def on_check_api_key(self, req, res):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        content = self.read_config()
        if not content:
            res.success = False; res.language = lang; return res
        vals = {k: value or 'None' for k, value in content.items()}
        res.success = 'None' not in (vals['llm'], vals['vllm'])
        net = self.check_network()
        res.network = net
        res.language = lang; res.llm_key = vals['llm']; res.vllm_key = vals['vllm']

        # async buzzer: network OK=2 beeps, no network=1 beep
        def beep(repeat):
            msg = BuzzerState(); msg.freq = 2000
            msg.on_time = 0.1; msg.off_time = 0.1; msg.repeat = repeat
            self.buzzer_pub.publish(msg)
        threading.Thread(target=beep, args=(2 if net else 1,), daemon=True).start()
        return res

    @staticmethod
    def validate_key(api_key, base_url, model):
        """Test API key — returns (valid, network_ok)  (验证 Key，(是否有效, 网络是否通))"""
        try:
            client = OpenAI(api_key=api_key, base_url=base_url)
            client.chat.completions.create(
                model=model, messages=[{'role': 'user', 'content': 'hi'}], max_tokens=1, timeout=10
            )
            return True, True
        except Exception as e:
            err = str(e).lower()
            # auth error = network is fine, key is bad
            if any(kw in err for kw in ['401', '403', 'unauthorized', 'authentication', 'invalid api key', 'auth']):
                return False, True
            return False, False

    def on_set_api_key(self, req, res):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        all_keys = {
            'vllm': (req.vllm_key, cfg.stepfun_base_url if lang == 'Chinese' else cfg.vllm_base_url,
                     cfg.stepfun_vllm_model if lang == 'Chinese' else cfg.vllm_model),
            'llm': (req.llm_key, cfg.aliyun_base_url if lang == 'Chinese' else cfg.llm_base_url,
                    cfg.aliyun_llm_model if lang == 'Chinese' else cfg.llm_model),
        }
        is_cn = lang == 'Chinese'
        entries = [(kid, val, burl, mdl) for kid, (val, burl, mdl) in all_keys.items() if val.strip()]
        if not entries:
            res.success = False
            res.message = '未提供大模型 API Key' if is_cn else 'No API key provided'
            return res

        # validate all keys, collect failures
        failed = []
        for kid, val, burl, mdl in entries:
            valid, net_ok = self.validate_key(val, burl, mdl)
            res.network = net_ok
            if not valid:
                failed.append(kid)
        if failed:
            res.success = False
            if is_cn:
                res.message = '大模型Key验证失败，请检查并重新填写'
            else:
                names = {'llm': 'Language model key', 'vllm': 'Vision model key'}
                parts = [names.get(k, k) for k in failed]
                res.message = f'{", ".join(parts)} validation failed, please check and try again'
            return res

        try:
            key_names = {
                'vllm': 'STEPFUN_API_KEY' if is_cn else 'VLLM_API_KEY',
                'llm': 'ALIYUN_API_KEY' if is_cn else 'LLM_API_KEY',
            }
            cfg.save_api_keys({key_names[kid]: val for kid, val, *__ in entries})
            self.config_cache = ''
        except Exception as e:
            res.success = False
            res.message = f'写入失败: {e}' if is_cn else f'Write failed: {e}'
            self.log.error(res.message); return res

        importlib.reload(cfg)
        # force agent_process to recreate client with new API key (in its own process)
        m = SetModel.Request()
        m.model, m.model_type, m.api_key, m.base_url = cfg.llm_model, 'llm', cfg.api_key, cfg.base_url
        self.agent_set_model.call_async(m)
        if self.current_app:
            self.invoke(self.running[self.current_app], True)

        updated = [{'llm': 'llm_api_key', 'vllm': 'vllm_api_key'}.get(k, k) for k, (v, *__) in all_keys.items() if v.strip()]
        res.success = True; res.network = True
        res.message = f'已写入: {", ".join(updated)}' if is_cn else f'keys written: {", ".join(updated)}'
        self.log.info(res.message)
        return res

    def destroy_node(self):
        active_app = self.current_app
        if active_app:
            self.deactivate_lcd(active_app)
            self.current_app = None
        self.lcd_client.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = LargeModelAppController('lm_app')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
