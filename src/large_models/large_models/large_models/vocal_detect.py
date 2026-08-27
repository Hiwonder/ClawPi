#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2024/11/18
import os
import time
import rclpy
import threading
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32, String, Bool
from std_srvs.srv import SetBool, Trigger, Empty

from speech import awake
from speech import speech
from large_models.config import *
from large_models_msgs.srv import SetInt32

class VocalDetect(Node):
    """

    Voice detection node class, responsible for voice wake-up and speech recognition(语音检测节点类，负责语音唤醒和语音识别)
    """
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.running = True  # Running flag (运行标志)
        self.kws = None
        self.kws_lock = threading.RLock()
        self.device_status = 'unknown'
        self.next_reconnect_at = 0.0
        self.reconnect_interval = 1.0

        # Declare parameters(声明参数)
        self.declare_parameter('awake_method', 'wonderechopro')
        self.declare_parameter('mic_type', 'mic6_circle')
        self.declare_parameter('port', '/dev/ring_mic')
        self.declare_parameter('enable_wakeup', True)
        self.declare_parameter('enable_setting', False)
        self.declare_parameter('awake_word', 'hello hi wonder')
        self.declare_parameter('mode', 1)
        self.declare_parameter('offline', 'false')
        self.declare_parameter('punct_model', '')
        # Keep the two timing concepts separate.  The ASR SDK exposes only a
        # sentence-silence value, so the start timeout is implemented below by
        # retrying short recognition windows until speech arrives.
        self.declare_parameter('speech_start_timeout_ms', 6000)
        self.declare_parameter('max_sentence_silence_ms', 1500)

        self.awake_method = self.get_parameter('awake_method').value  # Wake-up method (唤醒方法)
        self.mic_type = self.get_parameter('mic_type').value  # Microphone type (麦克风类型)
        self.port = self.get_parameter('port').value  # Device port (设备端口)
        self.awake_word = self.get_parameter('awake_word').value  # Wake-up word (唤醒词)
        self.enable_setting = self.get_parameter('enable_setting').value  # Enable settings (启用设置)
        self.enable_wakeup = self.get_parameter('enable_wakeup').value  # Enable wake-up (启用唤醒)
        self.mode = int(self.get_parameter('mode').value)  # Working mode (工作模式)
        self.punct_model = self.get_parameter('punct_model').value
        self.speech_start_timeout_ms = max(
            1000,
            int(self.get_parameter('speech_start_timeout_ms').value),
        )
        self.max_sentence_silence_ms = max(
            500,
            int(self.get_parameter('max_sentence_silence_ms').value),
        )
        self.sherpa_onnx = None

        self.offline = False

        self.language = os.environ["ASR_LANGUAGE"]  # Get language environment (获取语言环境)
        # Initialize ASR based on language and wake-up method (根据语言和唤醒方法初始化ASR)
        if self.awake_method == 'xf':
            if self.offline:
                self.asr = speech.OfflineRealTimeASR(log=self.get_logger(), timeout=180)
            else:
                if self.language == 'Chinese':
                    self.asr = speech.RealTimeASR(log=self.get_logger())
                else:
                    self.asr = speech.RealTimeOpenAIASR(log=self.get_logger())
                    self.asr.update_session(model=asr_model, language='en')
        else:
            if self.offline:
                self.asr = speech.OfflineRealTimeASR(log=self.get_logger(), timeout=180)
            else:
                if self.language == 'Chinese':
                    self.asr = speech.RealTimeASR(log=self.get_logger())
                else:
                    self.asr = speech.RealTimeOpenAIASR(log=self.get_logger())
                    self.asr.update_session(model=asr_model, language='en')

        # Create publishers and services (创建发布者和服务)
        self.asr_pub = self.create_publisher(String, '~/asr_result', 1)  # ASR result publisher (语音识别结果发布者)
        self.wakeup_pub = self.create_publisher(Bool, '~/wakeup', 1)  # Wake-up status publisher (唤醒状态发布者)
        self.awake_angle_pub = self.create_publisher(Int32, '~/angle', 1)  # Wake-up angle publisher (唤醒角度发布者)
        device_status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.device_status_pub = self.create_publisher(
            String, '~/device_status', device_status_qos)
        self.create_service(SetInt32, '~/set_mode', self.set_mode_srv)  # Set mode service (设置模式服务)
        self.create_service(SetBool, '~/enable_wakeup', self.enable_wakeup_srv)  # Enable wake-up service (启用唤醒服务)

        # Start publisher callback thread (启动发布回调线程)
        threading.Thread(target=self.pub_callback, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)  # Initialization complete service (初始化完成服务)

        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def set_device_status(self, status, reason=''):
        """Publish device state only when it changes."""
        if status == self.device_status:
            return
        self.device_status = status
        self.device_status_pub.publish(String(data=status))
        if status == 'connected':
            self.get_logger().info(f'voice device connected: {self.port}')
        elif status == 'reconnecting':
            self.get_logger().warn(f'reconnecting voice device: {self.port}')
        else:
            detail = f': {reason}' if reason else ''
            self.get_logger().error(f'voice device disconnected{detail}')

    def close_kws_locked(self):
        kws = self.kws
        self.kws = None
        if kws is None:
            return
        try:
            kws.exit()
        except Exception:
            pass

    def connect_kws(self, force=False):
        """Open the wake-up serial device without terminating the ROS node."""
        with self.kws_lock:
            if self.kws is not None:
                return True

            now = time.monotonic()
            if not force and now < self.next_reconnect_at:
                return False
            self.next_reconnect_at = now + self.reconnect_interval

            if not os.path.exists(self.port):
                self.set_device_status('disconnected', f'{self.port} is missing')
                return False

            self.set_device_status('reconnecting')
            kws = None
            try:
                if self.awake_method == 'xf':
                    kws = awake.CircleMic(
                        self.port,
                        self.awake_word,
                        self.mic_type,
                        self.enable_setting,
                    )
                else:
                    kws = awake.WonderEchoPro(self.port)
                kws.start()
            except Exception as exc:
                if kws is not None:
                    try:
                        kws.exit()
                    except Exception:
                        pass
                self.get_logger().error(
                    f'voice device reconnect failed: {exc}',
                    throttle_duration_sec=5.0,
                )
                return False

            self.kws = kws
            self.next_reconnect_at = 0.0
            self.set_device_status('connected')
            return True

    def disconnect_kws(self, operation, exc):
        with self.kws_lock:
            self.close_kws_locked()
            self.next_reconnect_at = 0.0
            self.set_device_status('disconnected', f'{operation}: {exc}')

    def start_kws(self, force_connect=False):
        if not self.connect_kws(force=force_connect):
            return False
        try:
            with self.kws_lock:
                if self.kws is None:
                    return False
                self.kws.start()
            return True
        except OSError as exc:
            self.disconnect_kws('start', exc)
            return False

    def poll_wakeup(self):
        if not self.connect_kws():
            return None
        try:
            with self.kws_lock:
                if self.kws is None:
                    return None
                serial_handle = getattr(self.kws, 'serialHandle', None)
                if serial_handle is not None:
                    serial_handle.in_waiting
                return self.kws.wakeup()
        except OSError as exc:
            self.disconnect_kws('wakeup', exc)
            return None

    def record_safely(self, mode, angle=None, play_wakeup=False):
        """Keep the worker alive when the USB audio path disappears."""
        try:
            if play_wakeup:
                speech.play_audio(wakeup_audio_path)
            self.record(mode, angle)
            return True
        except OSError as exc:
            self.disconnect_kws('audio capture', exc)
        except Exception as exc:
            self.get_logger().error(
                f'speech recognition failed: {exc}',
                throttle_duration_sec=5.0,
            )
            if not os.path.exists(self.port):
                self.disconnect_kws('audio capture', exc)
        return False

    def get_node_state(self, request, response):
        """

        Node state service callback(获取节点状态服务回调)
        """
        return response

    def record(self, mode, angle=None):
        """

        Record and recognize speech(录音并识别语音)
        
        Args:
            mode (int):  Working mode(工作模式)
            angle (int, optional): Wake-up angle (唤醒角度)
        """
        self.get_logger().info('\033[1;32m%s\033[0m' % 'asr...')
        if self.offline:
            asr_result = self.asr.asr()
            # asr_result = self.asr.punctuation(asr_result, self.punct_model, self.sherpa_onnx)
            if self.language != 'Chinese':
                asr_result = asr_result.lower()
        else:
            if self.language == 'Chinese':
                # RealTimeASR has no separate "wait for speech" timeout.  A
                # single long silence value made both the initial wait and the
                # sentence ending feel slow.  Retry the original short
                # sentence window until the user has had six seconds to begin.
                deadline = time.monotonic() + self.speech_start_timeout_ms / 1000.0
                asr_result = ''
                while not asr_result:
                    asr_result = self.asr.asr(
                        model=asr_model,
                        max_sentence_silence=self.max_sentence_silence_ms,
                    )
                    if asr_result or time.monotonic() >= deadline:
                        break
                    time.sleep(0.02)
            else:
                asr_result = self.asr.asr()
        if asr_result: 
            speech.play_audio(dong_audio_path)  # Play prompt sound (播放提示音)
            if self.awake_method == 'xf' and self.mode == 1: 
                msg = Int32()
                msg.data = int(angle)
                self.awake_angle_pub.publish(msg)  # Publish wake-up angle (发布唤醒角度)
            asr_msg = String()
            asr_msg.data = asr_result
            self.asr_pub.publish(asr_msg)  # Publish ASR result (发布语音识别结果)
            self.enable_wakeup = False
            self.get_logger().info('\033[1;32m%s\033[0m' % 'publish asr result:' + asr_result)
        else:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'no voice detect')
            self.asr_pub.publish(String(data=''))
            speech.play_audio(dong_audio_path)
            if mode == 1:
                speech.play_audio(no_voice_audio_path)  # Play no voice prompt (播放无语音提示)

    def pub_callback(self):
        """

        Publisher callback thread function, handling wake-up and recording(发布回调线程函数，处理唤醒和录音)
        """
        while self.running:
            if not self.connect_kws():
                time.sleep(0.2)
                continue
            if self.enable_wakeup:
                if self.mode == 1:  # Wake-up mode (唤醒模式)
                    result = self.poll_wakeup()
                    if result:
                        self.wakeup_pub.publish(Bool(data=True))  # Publish wake-up status (发布唤醒状态)
                        self.record_safely(
                            self.mode,
                            result,
                            play_wakeup=True,
                        )
                    else:
                        time.sleep(0.02)
                elif self.mode == 2:  # Direct recording mode (直接录音模式)
                    self.record_safely(self.mode)
                    self.mode = 1
                elif self.mode == 3:  #  Another recording mode(另一种录音模式)
                    self.record_safely(self.mode)
                else:
                    time.sleep(0.02)
            else:
                time.sleep(0.02)

    def enable_wakeup_srv(self, request, response):
        """

        Enable wake-up service callback(启用唤醒服务回调)
        
        Args:
            request: Request object (请求对象)
            response: Response object (响应对象)
            
        Returns:
            response: Service response (服务响应)
        """
        self.get_logger().info('\033[1;32m%s\033[0m' % ('enable_wakeup'))
        self.enable_wakeup = request.data  # Set wake-up status (设置唤醒状态)
        if not request.data:
            response.success = True
            response.message = 'wakeup disabled'
            return response

        response.success = self.start_kws(force_connect=True)
        response.message = (
            'wakeup enabled'
            if response.success
            else 'voice device disconnected; automatic reconnect is active'
        )
        return response 

    def set_mode_srv(self, request, response):
        """

        Set mode service callback(设置模式服务回调)
        
        Args:
            request: Request object (请求对象)
            response:  Response object(响应对象)
            
        Returns:
            response: Service response(服务响应)
        """
        self.get_logger().info(f'\033[1;32mset mode: {request.data}\033[0m')
        self.mode = int(request.data)  # Set working mode (设置工作模式)
        if self.mode != 1:
            self.enable_wakeup = True  # Enable wake-up in non-wake-up mode (非唤醒模式下启用唤醒)
        response.success = self.start_kws(force_connect=True)
        response.message = (
            f'mode set to {self.mode}'
            if response.success
            else 'mode saved; voice device disconnected and reconnecting'
        )
        return response 

    def destroy_node(self):
        self.running = False
        with self.kws_lock:
            self.close_kws_locked()
        return super().destroy_node()

def main():
    """

    Main function(主函数)
    """
    node = VocalDetect('vocal_detect')  # Create voice detection node (创建语音检测节点)
    try:
        rclpy.spin(node)  # Run node (运行节点)
    except KeyboardInterrupt:
        print('shutdown')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()  # Shutdown ROS2 (关闭ROS2)

if __name__ == "__main__":
    main()
