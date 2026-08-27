#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2024/11/18

import os
import cv2
import json
import time
import math
import queue
import rclpy
import threading
import numpy as np
import sdk.fps as fps
import sdk.pid as pid
from sdk import common
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32, Bool
from std_srvs.srv import Trigger, SetBool, Empty
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

from speech import speech
from large_models.config import *
from large_models_msgs.srv import SetString, SetModel, SetInt32
from large_models_examples.track_anything import ObjectTracker

if os.environ["ASR_LANGUAGE"] == 'Chinese':
    PROMPT = '''
你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
## 1. 理解用户指令
我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
## 2. 理解图片
我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标, **不要输出没有提及到的物体**
【特别注意】： 要深刻理解物体的方位关系
## 输出格式（请仅输出以下内容，不要说任何多余的话)
{
    "object": name, 
    "xyxy": [xmin, ymin, xmax, ymax]
}
'''
else:
    PROMPT = '''
**Role
You are a smart car with advanced visual recognition capabilities. Your task is to analyze an image sent by the user, perform object detection, and follow the detected object. Finally, return the result strictly following the specified output format.

Step 1: Understand User Instructions
You will receive a sentence. From this sentence, extract the object name to be detected.
Note: Use English for the object value, do not include any objects not explicitly mentioned in the instruction.

Step 2: Understand the Image
You will also receive an image. Locate the target object in the image and return its coordinates as the top-left and bottom-right pixel positions in the form [xmin, ymin, xmax, ymax].
Note: If the object is not found, then "xyxy" should be an empty list: [], only detect and report objects mentioned in the user instruction.The coordinates (xmin, ymin, xmax, ymax) must be normalized to the range [0, 1]

**Important: Accurately understand the spatial position of the object. The "response" must reflect both the user's instruction and the detection result.

**Output Format (strictly follow this format, do not output anything else.The coordinates (xmin, ymin, xmax, ymax) must be normalized to the range [0, 1])
{
    "object": "name", 
    "xyxy": [xmin, ymin, xmax, ymax],
    "response": "reflect both the user's instruction and the detection result (5-30 characters)"
}

**Example
Input: track the person
Output:
{
    "object": "person",
    "xyxy": [0.1, 0.3, 0.4, 0.6],
    "response": "I have detected a person in a white T-shirt and will track him now."
}
    '''

class VLLMTrack(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)
        self.machine_type = os.environ['MACHINE_TYPE']
        self.fps = fps.FPS() # 帧率统计器(frame rate counter)
        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        # self.vllm_result = '''json{"object":"红色方块", "xyxy":[521, 508, 637, 683]}'''
        self.running = True
        self.data = []
        self.start_track = False

        # 声明 ROS2 参数: task_start（默认 True，通过 launch 文件传入）
        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value
        self.get_logger().info(f'Parameter task_start={self.task_start}')

        # start_app: True=由 Controller 统一调度，跳过启动音频和日志
        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value
        self.get_logger().info(f'Parameter start_app={self.start_app}')
        self.bridge = CvBridge()
        #cv2.namedWindow('image', 0)
        #cv2.moveWindow('image', 1920 - 640, 0)
        #cv2.waitKey(10)
        #os.system("wmctrl -r image -b add,above")
        self.camera_type = os.environ['DEPTH_CAMERA_TYPE']
        self.track = ObjectTracker(use_mouse=False, automatic=True, log=self.get_logger())
        timer_cb_group = ReentrantCallbackGroup()
        self.client = speech.OpenAIAPI(api_key, base_url)
        # PTZ servo control (云台舵机控制)
        self.pwm_pub = self.create_publisher(SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)
        self.pitch_pos, self.yaw_pos = 1500, 1500
        self.pid_pitch = pid.PID(0.02, 0.0002, 0.00001)  # servo1 pitch (vertical)
        self.pid_yaw   = pid.PID(0.02, 0.0002, 0.00000)  # servo2 yaw (horizontal)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=timer_cb_group)
        self.create_subscription(String, 'agent_process/result', self.vllm_result_callback, 1)
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1)
        
        self.awake_client = self.create_client(SetBool, 'vocal_detect/enable_wakeup')
        self.awake_client.wait_for_service()
        self.set_mode_client = self.create_client(SetInt32, 'vocal_detect/set_mode')
        self.set_mode_client.wait_for_service()
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_model_client.wait_for_service()
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.set_prompt_client.wait_for_service()

        # 任务启停服务 (Task start/stop services)
        self.create_service(Trigger, '~/task_start', self.task_start_callback)
        self.create_service(Trigger, '~/task_stop', self.task_stop_callback)
        self.create_service(Trigger, '~/enter', self.enter_callback)  # Controller-only: init servo pose

        self.create_subscription(Image, 'image_raw', self.image_callback, 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)

        # Define the PID parameter (定义 PID 参数)
        # 0.07, 0, 0.001
        self.pid_params = {
            'kp1': 0.01, 'ki1': 0.0, 'kd1': 0.00,
            'kp2': 0.002, 'ki2': 0.0, 'kd2': 0.0,
        }

        # Dynamically declare parameters (动态声明参数)
        for param_name, default_value in self.pid_params.items():
            self.declare_parameter(param_name, default_value)
            self.pid_params[param_name] = self.get_parameter(param_name).value

        self.track.update_pid([self.pid_params['kp1'], self.pid_params['ki1'], self.pid_params['kd1']],
                      [self.pid_params['kp2'], self.pid_params['ki2'], self.pid_params['kd2']])

        # Callback function for dynamic updates (动态更新时的回调函数)
        self.add_on_set_parameters_callback(self.on_parameter_update)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def set_servos(self, servo_data):
        """servo_data: list of [servo_id, position] (舵机控制)"""
        msg = SetPWMServoState(); msg.duration = 0.2
        msg.state = []
        for sid, pos in servo_data:
            s = PWMServoState()
            s.id = [int(sid)]; s.position = [int(pos)]; s.offset = [0]
            msg.state.append(s)
        self.pwm_pub.publish(msg)

    def on_parameter_update(self, params):
        """Parameter update callback  (参数更新回调)"""
        for param in params:
            if param.name in self.pid_params.keys():
                self.pid_params[param.name] = param.value
        # self.get_logger().info(f'PID parameters updated: {self.pid_params}')
        # Update PID parameter (更新 PID 参数)
        self.track.update_pid([self.pid_params['kp1'], self.pid_params['ki1'], self.pid_params['kd1']],
                      [self.pid_params['kp2'], self.pid_params['ki2'], self.pid_params['kd2']])

        return SetParametersResult(successful=True)

    def create_update_callback(self, param_name):
        """Generate dynamic update callback  (生成动态更新回调)"""
        def update_param(msg):
            new_value = msg.data
            self.pid_params[param_name] = new_value
            self.set_parameters([Parameter(param_name, Parameter.Type.DOUBLE, new_value)])
            self.get_logger().info(f'Updated {param_name}: {new_value}')
            # Update PID parameter (更新 PID 参数)

        return update_param

    def get_node_state(self, request, response):
        return response

    def task_start_callback(self, request, response):
        """Set task_start=True and reconfigure agent  (激活任务并初始化舵机)"""
        self.task_start = True
        self.configure_agent()
        self.pitch_pos, self.yaw_pos = 1500, 1500
        self.set_servos([[1, 1500], [2, 1500], [3, 1200], [4, 1500]])
        response.success = True; response.message = 'task_start set to True'
        self.get_logger().info('\033[1;32mTask started (task_start=True)\033[0m')
        return response

    def task_stop_callback(self, request, response):
        """Set task_start=False  (停止任务)"""
        self.task_start = False; self.start_track = False
        self.pitch_pos, self.yaw_pos = 1500, 1500
        response.success = True; response.message = 'task_start set to False'
        self.get_logger().info('\033[1;33mTask stopped (task_start=False)\033[0m')
        return response

    def enter_callback(self, req, res):
        """Controller-only: init servo to tracking pose  (仅 Controller 调用：舵机归位)"""
        if self.start_app:
            self.pitch_pos, self.yaw_pos = 1500, 1500
            self.set_servos([[1, 1500], [2, 1500], [3, 1200], [4, 1500]])
        res.success = True; res.message = 'enter'
        return res


    def configure_agent(self):
        """Send model + prompt to agent_process (async)  (异步下发模型和 prompt)"""
        req = SetModel.Request()
        req.model_type = 'vllm'
        if os.environ['ASR_LANGUAGE'] == 'Chinese':
            req.model, req.api_key, req.base_url = aliyun_vllm_model, aliyun_api_key, aliyun_base_url
        else:
            req.model, req.api_key, req.base_url = vllm_model, vllm_api_key, vllm_base_url
        self.set_model_client.call_async(req)

        req = SetString.Request()
        req.data = PROMPT
        self.set_prompt_client.call_async(req)

    def init_process(self):
        self.timer.cancel()
        if not self.start_app:
            self.configure_agent()
        if not self.start_app:
            speech.play_audio(start_audio_path)
        threading.Thread(target=self.process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        if not self.start_app:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def wakeup_callback(self, msg):
        if msg.data:
            self.start_track = False
            self.track.stop()

    def vllm_result_callback(self, msg):
        self.vllm_result = msg.data

    def play_audio_finish_callback(self, msg):
        if msg.data:
            msg = SetBool.Request()
            msg.data = True
            self.send_request(self.awake_client, msg)

    def process(self):
        box = ''

        while self.running:
            
            image, depth_image = self.image_queue.get(block=True)
            if depth_image is None:
                depth_image = np.zeros(image.shape[:2], dtype=np.uint16)  # USB cam dummy depth
           
            if self.vllm_result:
                try:
                    text = self.vllm_result.strip()
                    if text.startswith("```"):
                        text = "\n".join(text.splitlines()[1:-1]).strip()
                    result = json.loads(text)
                    box = result.get("xyxy", [])
                    if box:
                        w_, h_ = 640, 480
                        if os.environ["ASR_LANGUAGE"] == "Chinese":
                            box = self.client.data_process(box, w_, h_)
                        else:
                            box = [
                                int(box[0] * w_),
                                int(box[1] * h_),
                                int(box[2] * w_),
                                int(box[3] * h_)
                            ]
                        box = [
                            box[0],
                            box[1],
                            box[2] - box[0],
                            box[3] - box[1]
                        ]
                        self.track.set_track_target(box, image)
                        self.start_track = True
                        speech.play_audio(start_track_audio_path, block=False)

                except Exception as e:
                    self.start_track = False
                    self.get_logger().error(str(e))
                    self.get_logger().error(repr(self.vllm_result))

                    msg = String()
                    msg.data = self.vllm_result
                    self.tts_text_pub.publish(msg)

                    speech.play_audio(track_fail_audio_path, block=False)

                self.vllm_result = None

                msg = SetBool.Request()
                msg.data = True
                self.send_request(self.awake_client, msg)
            if self.start_track:
                self.data = self.track.track(image, depth_image)
                image = self.data[-1]
                # PID servo tracking (ref: color_track_node.py)
                self.pid_yaw.SetPoint = 0
                self.pid_yaw.update(self.data[1])
                self.yaw_pos -= int(self.pid_yaw.output * 200)
                self.yaw_pos = max(800, min(1900, self.yaw_pos))

                self.pid_pitch.SetPoint = 0
                self.pid_pitch.update(self.data[0])
                self.pitch_pos += int(self.pid_pitch.output * 100)
                self.pitch_pos = max(1300, min(2000, self.pitch_pos))

                self.set_servos([[1, self.pitch_pos], [2, self.yaw_pos]])
            if not self.start_app:
                cv2.imshow('image', image)
                cv2.waitKey(1)
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(image, "bgr8"))
        #cv2.destroyAllWindows()

    def image_callback(self, msg):
        """USB camera — no depth, pass None as depth_frame (USB摄像头，无深度)"""
        bgr_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.image_queue.full():
            self.image_queue.get()
        self.image_queue.put([bgr_image, None])


def main():
    node = VLLMTrack('vllm_track')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
