import time
import threading
from datetime import datetime, timezone, timedelta
import numpy as np
import cv2
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from interfaces.srv import SetString
from interfaces.msg import ObjectsInfo
import sdk.FourInfrared as infrared
from ros_robot_controller_msgs.msg import RGBStates, RGBState, BuzzerState


# 固定路线:
# 起点 -> 1号路口红绿灯 -> 2号路口直行 -> 3号路口交通标识
# -> 4号路口按红外模式转向 -> 5号路口夹取
# -> 6/7号路口根据识别数字进入 1 或 2 分支 -> 起点

# 导航状态
STATE_IDLE = 'IDLE'
STATE_TURNING_180 = 'TURNING_180'
STATE_LINE_FOLLOWING = 'LINE_FOLLOWING'
STATE_TURNING_AT_JUNCTION = 'TURNING_AT_JUNCTION'
STATE_FORWARD_AT_JUNCTION = 'FORWARD_AT_JUNCTION'
STATE_ARRIVED = 'ARRIVED'
STATE_WAITING_EXTERNAL_ACTION = 'WAITING_EXTERNAL_ACTION'

# 电池供电速度配置
BATTERY_SPEED_PROFILE = {
    'turn_duration_180': 2.0,    #180度转弯时间
    'turn_duration_left': 0.9,   #左转90度时间
    'turn_duration_right': 0.9,
    'turn_speed_180': 0.8,
    'turn_speed_left': 0.8,
    'turn_speed_right': -0.8,
    'junction_turn_speed_left': 0.5,   #路口传感器转弯角速度(左)
    'junction_turn_speed_right': -0.5,  #路口传感器转弯角速度(右)
    'junction_forward_time': 0.6,  #到达路口后前进补偿时间
    'start_ignore_duration': 0.3,  #在起点 起步后忽略路口检测的时间(秒)
    'junction_turn_ignore_duration': 0.6,  #路口转弯开始后忽略传感器的时间(秒)
    'forward_speed': 0.085,   #0.065
    'forward_slow_speed': 0.04,
    'turn_linear_speed': 0.05,   #转弯线速度
    'turn_angular_speed': 0.2,   #转弯的角速度
    'medium_linear_speed': 0.047,
    'medium_angular_speed': 0.5,
    'sharp_linear_speed': 0.05,
    'sharp_angular_speed': 0.8,
}

class LineFollowerNavigation(Node):
    def __init__(self):
        super().__init__('self_driving_line_follower')

        self.declare_parameter('target_number', '2')
        self.declare_parameter('pick_wait_time', 5.0)
        self.speed = BATTERY_SPEED_PROFILE
        self.default_target_number = self.get_parameter('target_number').get_parameter_value().string_value
        if self.default_target_number not in ('1', '2'):
            self.get_logger().warn(f"未知 target_number '{self.default_target_number}', 使用默认 '2'")
            self.default_target_number = '2'
        self.pick_wait_time = self.get_parameter('pick_wait_time').get_parameter_value().double_value
        self.get_logger().info("电源模式: battery")

        self.mecanum_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.rgb_pub = self.create_publisher(RGBStates, '/ros_robot_controller/set_rgb', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.object_sub = self.create_subscription(ObjectsInfo, '/yolo/object_detect', self.object_detect_callback, 1)
        self.pick_client = self.create_client(Trigger, '/self_driving_automatic_pick/pick')
        self.start_yolo_client = self.create_client(Trigger, '/yolo/start')
        self._start_yolo_detection()

        self.line = infrared.FourInfrared()

        # 导航状态
        self.state = STATE_IDLE
        self.current_position = 'START'
        self.target_position = None
        self.expected_junctions = []  # 预期要经过的路口列表
        self.current_junction_index = 0  # 当前到达第几个路口
        self.fixed_route = [
            ('J1_TRAFFIC_LIGHT', 'traffic_light'),
            ('J2_PASS', 'straight'),
            ('J3_TRAFFIC_SIGN', 'traffic_sign'),
            ('J4_DIRECTION', 'sensor_turn'),
            ('J5_PICK', 'pick'),
            ('J6_BRANCH_1', 'branch_1'),
            ('J7_BRANCH_2', 'branch_2'),
        ]

        # 转弯控制
        self.turn_start_time = 0.0
        self.turn_duration = 0.0
        self.turn_direction = None  # 'left', 'right', '180'
        self.post_turn_state = STATE_LINE_FOLLOWING

        # 路口传感器转弯控制
        self.junction_turn_tfft_count = 0  # 检测到TFFT的次数
        self.junction_turn_tfft_target = 1  # 需要检测到TFFT的次数才停止
        self.junction_turn_last_was_tfft = False  # 上一次是否为TFFT,用于去重

        # 路口检测: 连续计数确认
        self.junction_confirm_count = 0  # 连续检测到路口的次数
        self.junction_confirm_threshold = 2  # 1次即确认为路口
        self.junction_triggered = False  # 已触发路口动作,防止重复

        # 起步忽略检测: 进入巡线后一段时间内不检测路口
        self.start_ignore_duration = self.speed['start_ignore_duration']
        self.line_following_start_time = 0.0

        # 路口前进补偿
        self.forward_start_time = 0.0
        self.pending_junction_action = None  # 前进完成后要执行的动作
        self.pending_external_action = None
        self.external_action_start_time = 0.0

        self.has_arrived_before = False  # 是否已经到达过目的地(第一次出发不需要掉头)

        # 传感器状态记录
        self.last_logged_sensor = None
        self.last_action = None

        # 运动记录
        self.motion_log = []
        self.last_sensor_state = None
        self.last_motion_action = None
        self.last_junction_sensor = None

        # 视觉识别状态
        self.traffic_light_state = None  # red / green
        self.traffic_sign_state = None   # go / right
        self.detected_number = None      # 1 / 2

        # 服务: navigate_to - 启动固定路线
        self.nav_service = self.create_service(SetString, 'navigate_to', self.navigate_to_callback)
        # 服务: get_position - 查询当前位置
        self.pos_service = self.create_service(SetString, 'get_position', self.get_position_callback)

        # 主控制循环 100Hz
        self.timer = self.create_timer(0.01, self.control_loop)

        self.get_logger().info(f"导航节点启动, 当前位置: {self.current_position}")
        self.get_logger().info("服务: navigate_to (启动固定路线)")
        self.get_logger().info("服务: get_position (查询当前位置)")
        self.get_logger().info("固定路线: 1红绿灯 -> 2直行 -> 3路标 -> 4按FFFT/TFFF转向 -> 5夹取 -> 6/7按数字分支")

    def _is_junction(self, sensor_data):
        """判断是否到达路口
        传感器: False=检测到黑线, True=未检测到
        触发条件:
        - FFFF: 全部检测到线(十字路口)
        - FFFT: S3未检测到线
        - TFFF: S0未检测到线
        - FFTF: S2未检测到线
        """
        s0, s1, s2, s3 = sensor_data
        if not any(sensor_data):    #FFFF
            return True
        if not s0 and not s1 and not s2 and s3: #FFFT
            return True
        if s0 and not s1 and not s2 and not s3: #TFFF
            return True
        return False

    # ========== 传感器可视化 ==========

    def _start_yolo_detection(self):
        """启动 YOLO 识别。yolo_node 默认不推理, 需要调用 /yolo/start。"""
        if not self.start_yolo_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("/yolo/start 服务未就绪, 视觉识别不会启动")
            return

        future = self.start_yolo_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_start_yolo_response)

    def _on_start_yolo_response(self, future):
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().warn(f"启动 YOLO 识别失败: {e}")
            return

        if response and response.success:
            self.get_logger().info("YOLO 识别已启动")
        else:
            self.get_logger().warn("YOLO 识别启动服务返回失败")

    def show_sensor_display(self, sensor_data):
        """可视化传感器状态：True=绿色(亮), False=灰色(灭)"""
        h, w = 200, 600
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:] = (30, 30, 30)

        labels = ['S0', 'S1', 'S2', 'S3']
        cx_positions = [90, 230, 370, 510]
        cy = 80
        radius = 50

        for i, (label, cx, state) in enumerate(zip(labels, cx_positions, sensor_data)):
            color = (0, 255, 0) if state else (80, 80, 80)
            cv2.circle(img, (cx, cy), radius, color, -1)
            cv2.circle(img, (cx, cy), radius, (200, 200, 200), 2)
            cv2.putText(img, label, (cx - 15, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
            status = "ON" if state else "OFF"
            status_color = (0, 255, 0) if state else (150, 150, 150)
            cv2.putText(img, status, (cx - 20, cy + 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, status_color, 2)

        # 显示当前导航状态
        nav_text = f"Pos:{self.current_position} State:{self.state} Target:{self.target_position or '-'}"
        cv2.putText(img, nav_text, (10, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        cv2.imshow('Sensor Status', img)
        cv2.waitKey(1)

    # ========== 运动记录 ==========

    def record_motion(self, sensor_data, action):
        """记录传感器状态和动作的变化"""
        current_state = (tuple(sensor_data), action)
        if current_state != (self.last_sensor_state, self.last_motion_action):
            self.motion_log.append({
                'time': time.time(),
                'S0': sensor_data[0],
                'S1': sensor_data[1],
                'S2': sensor_data[2],
                'S3': sensor_data[3],
                'action': action
            })
            self.last_sensor_state = tuple(sensor_data)
            self.last_motion_action = action

    def print_motion_log(self):
        """打印运动记录并保存到文件"""
        if not self.motion_log:
            self.get_logger().info("无运动记录")
            return

        start_time = self.motion_log[0]['time']
        lines = []
        lines.append("=" * 70)
        lines.append("运动记录：")
        lines.append(f"{'序号':<5}{'时间':<12}{'S0':<6}{'S1':<6}{'S2':<6}{'S3':<6}{'动作'}")
        lines.append("-" * 70)
        for i, entry in enumerate(self.motion_log, 1):
            elapsed = entry['time'] - start_time
            s0 = "●" if entry['S0'] else "○"
            s1 = "●" if entry['S1'] else "○"
            s2 = "●" if entry['S2'] else "○"
            s3 = "●" if entry['S3'] else "○"
            lines.append(f"{i:<5}{elapsed:<12.2f}{s0:<6}{s1:<6}{s2:<6}{s3:<6}{entry['action']}")
        lines.append("=" * 70)
        total_time = self.motion_log[-1]['time'] - start_time
        lines.append(f"共记录 {len(self.motion_log)} 次状态变化，总时长 {total_time:.2f} 秒")

        for line in lines:
            self.get_logger().info(line)

        save_dir = '/home/ubuntu/share/tmp/recordings/txt'
        os.makedirs(save_dir, exist_ok=True)
        filename = os.path.join(save_dir, f'nav_log_{datetime.now(timezone(timedelta(hours=8))).strftime("%Y%m%d_%H%M%S")}.txt')
        with open(filename, 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + '\n')
        self.get_logger().info(f"运动记录已保存到: {filename}")

    # ========== 服务回调 ==========

    def navigate_to_callback(self, request, response):
        if self.state != STATE_IDLE:
            response.success = False
            response.message = f"机器人正在执行任务, 状态: {self.state}, 目标: {self.target_position}"
            return response

        self.target_position = 'ROUTE'
        self.plan_route()
        self.start_navigation()

        response.success = True
        response.message = "开始固定路线导航"
        self.get_logger().info(response.message)
        return response

    def get_position_callback(self, request, response):
        response.success = True
        response.message = f"位置:{self.current_position},状态:{self.state},目标:{self.target_position or '无'}"
        return response

    def object_detect_callback(self, msg):
        """记录视觉识别结果。看到即生效, 不判断框面积。"""
        for obj in msg.objects:
            class_name = obj.class_name.lower()
            if class_name in ('red', 'green'):
                if self.traffic_light_state != class_name:
                    self.get_logger().info(f"视觉识别红绿灯: {class_name}")
                self.traffic_light_state = class_name
            elif class_name in ('go', 'right'):
                if self.traffic_sign_state != class_name:
                    self.get_logger().info(f"视觉识别交通路标: {class_name}")
                self.traffic_sign_state = class_name
            elif class_name in ('1', 'one', 'num1', 'number1'):
                if self.detected_number != '1':
                    self.get_logger().info("视觉识别数字路标: 1")
                self.detected_number = '1'
            elif class_name in ('2', 'two', 'num2', 'number2'):
                if self.detected_number != '2':
                    self.get_logger().info("视觉识别数字路标: 2")
                self.detected_number = '2'

    # ========== 固定路线 ==========

    def plan_route(self):
        """载入固定路线。"""
        self.expected_junctions = self.fixed_route[:]
        self.current_junction_index = 0
        self.detected_number = None

        self.get_logger().info(f"固定路线规划: {self.expected_junctions}")

    # ========== 导航控制 ==========

    def start_navigation(self):
        """开始导航: 第一次出发直接巡线, 之后到达目的地再出发才需要180度掉头"""
        if not self.has_arrived_before:
            # 第一次出发, 起点在FFFF全黑区域, 先前进一段离开起点再巡线
            self.forward_start_time = time.time()
            self.pending_junction_action = None
            self.state = STATE_FORWARD_AT_JUNCTION
            self.move_forward()
            self.get_logger().info(f"首次出发, 前进离开起点区域 {self.speed['junction_forward_time']}s")
        else:
            # 已经到达过某个位置, 需要掉头再出发
            self.state = STATE_TURNING_180
            self.start_turn('180')
            self.get_logger().info(f"掉头出发, 从 {self.current_position} 出发")

    def start_turn(self, direction, post_state=STATE_LINE_FOLLOWING):
        """开始转弯"""
        self.turn_direction = direction
        self.turn_start_time = time.time()
        self.post_turn_state = post_state

        if direction == '180':
            self.turn_duration = self.speed['turn_duration_180']
        elif direction == 'left':
            self.turn_duration = self.speed['turn_duration_left']
            # 重置路口传感器转弯计数
            self.junction_turn_tfft_count = 0
            self.junction_turn_last_was_tfft = False
        elif direction == 'right':
            self.turn_duration = self.speed['turn_duration_right']
            # 重置路口传感器转弯计数
            self.junction_turn_tfft_count = 0
            self.junction_turn_last_was_tfft = False

        self.get_logger().info(f"开始转弯: {direction}, 持续 {self.turn_duration}s")

    def control_loop(self):
        """主控制循环"""
        raw_data = self.line.readData()
        sensor_data = [not s for s in raw_data]
        # self.show_sensor_display(sensor_data)

        if self.state == STATE_IDLE:
            self.stop_robot()
            return

        elif self.state == STATE_TURNING_180:
            self._handle_turning(sensor_data)

        elif self.state == STATE_TURNING_AT_JUNCTION:
            self._handle_turning(sensor_data)

        elif self.state == STATE_FORWARD_AT_JUNCTION:
            self._handle_forward_at_junction()

        elif self.state == STATE_WAITING_EXTERNAL_ACTION:
            self._handle_waiting_external_action()

        elif self.state == STATE_LINE_FOLLOWING:
            self._handle_line_following(sensor_data)

        elif self.state == STATE_ARRIVED:
            self.stop_robot()
            self._handle_arrived()

    def _handle_turning(self, sensor_data):
        """处理转弯状态"""
        elapsed = time.time() - self.turn_start_time

        # 180度转弯: 使用固定时间
        if self.state == STATE_TURNING_180:
            if elapsed >= self.turn_duration:
                self.stop_robot()
                self.state = self.post_turn_state
                if self.state == STATE_LINE_FOLLOWING:
                    self.line_following_start_time = time.time()
                self.get_logger().info(f"180度转弯完成, 切换到状态: {self.state}")
                return

            cmd = Twist()
            cmd.angular.z = self.speed['turn_speed_180']
            self.mecanum_pub.publish(cmd)
            return

        # 路口转弯: 使用传感器检测TFFT
        if self.state == STATE_TURNING_AT_JUNCTION:
            # 转弯开始后的忽略时间,避免刚开始转弯时误检测
            if elapsed < self.speed['junction_turn_ignore_duration']:
                cmd = Twist()
                if self.turn_direction == 'left':
                    cmd.angular.z = self.speed['junction_turn_speed_left']
                elif self.turn_direction == 'right':
                    cmd.angular.z = self.speed['junction_turn_speed_right']
                self.mecanum_pub.publish(cmd)
                return

            # 检测TFFT模式: S0=True, S1=False, S2=False, S3=True
            s0, s1, s2, s3 = sensor_data
            current_sensor = tuple(sensor_data)
            if current_sensor != self.last_logged_sensor:
                self.get_logger().info(
                    f"转弯中: {'●' if s0 else '○'} {'●' if s1 else '○'} {'●' if s2 else '○'} {'●' if s3 else '○'}")
                self.last_logged_sensor = current_sensor
            is_tfft = (s0 and not s1 and not s2 and s3)

            if is_tfft and not self.junction_turn_last_was_tfft:
                # 检测到新的TFFT
                self.junction_turn_tfft_count += 1
                self.junction_turn_last_was_tfft = True
                self.get_logger().info(
                    f"路口转弯检测到TFFT第{self.junction_turn_tfft_count}次 "
                    f"(目标{self.junction_turn_tfft_target}次)")

                if self.junction_turn_tfft_count >= self.junction_turn_tfft_target:
                    # 达到目标次数,停止转弯
                    self.stop_robot()
                    self.state = self.post_turn_state
                    if self.state == STATE_LINE_FOLLOWING:
                        self.line_following_start_time = time.time()
                    self.get_logger().info(f"路口转弯完成(传感器), 切换到状态: {self.state}")
                    return
            elif not is_tfft:
                # 离开TFFT状态,重置标志
                self.junction_turn_last_was_tfft = False

            # 继续转弯
            cmd = Twist()
            if self.turn_direction == 'left':
                cmd.angular.z = self.speed['junction_turn_speed_left']
            elif self.turn_direction == 'right':
                cmd.angular.z = self.speed['junction_turn_speed_right']
            self.mecanum_pub.publish(cmd)

    def _sensor_pattern(self, sensor_data):
        return ''.join('T' if s else 'F' for s in sensor_data)

    def _handle_line_following(self, sensor_data):
        """处理巡线状态"""
        s0, s1, s2, s3 = sensor_data

        current_sensor = tuple(sensor_data)
        if current_sensor != self.last_logged_sensor:
            self.get_logger().info(
                f"传感器: {'●' if s0 else '○'} {'●' if s1 else '○'} {'●' if s2 else '○'} {'●' if s3 else '○'}")
            self.last_logged_sensor = current_sensor

        # 起步忽略: 刚进入巡线状态的一段时间内只巡线不检测路口
        if time.time() - self.line_following_start_time < self.start_ignore_duration:
            self._do_line_following(s0, s1, s2, s3)
            return

        # 检测路口: FFFF / TFFF / FFFT
        if self._is_junction(sensor_data):
            self.junction_confirm_count += 1
            if not self.junction_triggered and self.junction_confirm_count >= self.junction_confirm_threshold:
                # 连续确认达到阈值,确认路口
                self.junction_triggered = True
                self.stop_robot()
                self._handle_junction_detected(sensor_data)
                return
            else:
                # 还在确认中或已触发,继续前进
                self.move_forward()
                return
        else:
            # 离开路口区域,重置计数和触发标志
            self.junction_confirm_count = 0
            self.junction_triggered = False

        # 正常巡线
        self._do_line_following(s0, s1, s2, s3)

    def _handle_junction_detected(self, sensor_data):
        """检测到路口(F F F F)时的处理"""
        if self.current_junction_index >= len(self.expected_junctions):
            # 已经过了所有路口, 这个F F F F是目的地
            self.state = STATE_ARRIVED
            self.get_logger().info(f"到达目的地: {self.target_position}")
            return

        junction_name, action = self.expected_junctions[self.current_junction_index]
        self.current_junction_index += 1
        self.last_junction_sensor = tuple(sensor_data)
        sensor_pattern = self._sensor_pattern(sensor_data)

        self.get_logger().info(
            f"\033[32m到达路口 {junction_name}, 模式: {sensor_pattern}, 动作: {action}, "
            f"进度: {self.current_junction_index}/{len(self.expected_junctions)}\033[0m")

        if action == 'straight':
            # 直走, 继续巡线
            self.move_forward()
            self.state = STATE_LINE_FOLLOWING
            self.line_following_start_time = time.time()
        elif action in ('left', 'right'):
            # 先前进补偿, 再转弯
            self.pending_junction_action = action
            self.forward_start_time = time.time()
            self.state = STATE_FORWARD_AT_JUNCTION
            self.move_forward()
            self.get_logger().info(f"路口前进补偿 {self.speed['junction_forward_time']}s 后执行 {action}")
        elif action == 'traffic_light':
            self._handle_traffic_light_junction()
        elif action == 'traffic_sign':
            self._handle_traffic_sign_junction()
        elif action == 'sensor_turn':
            turn_action = self._decide_sensor_turn(sensor_data)
            if turn_action is None:
                self.get_logger().warn(f"第4路口模式 {sensor_pattern} 不是 FFFT/TFFF, 默认直行")
                self._continue_line_following()
            else:
                self._start_junction_turn_after_forward(turn_action)
        elif action == 'pick':
            self._handle_pick_junction()
        elif action == 'branch_1':
            self._handle_branch_1_junction(sensor_data)
        elif action == 'branch_2':
            self._handle_branch_2_junction(sensor_data)
        elif action == 'stop':
            self.state = STATE_ARRIVED

    def _continue_line_following(self):
        self.move_forward()
        self.state = STATE_LINE_FOLLOWING
        self.line_following_start_time = time.time()

    def _start_junction_turn_after_forward(self, action):
        self.pending_junction_action = action
        self.forward_start_time = time.time()
        self.state = STATE_FORWARD_AT_JUNCTION
        self.move_forward()
        self.get_logger().info(f"路口前进补偿 {self.speed['junction_forward_time']}s 后执行 {action}")

    def _decide_sensor_turn(self, sensor_data):
        pattern = self._sensor_pattern(sensor_data)
        if pattern == 'FFFT':
            return 'left'
        if pattern == 'TFFF':
            return 'right'
        return None

    def _handle_traffic_light_junction(self):
        if self.traffic_light_state == 'red':
            self.pending_external_action = 'traffic_light'
            self.state = STATE_WAITING_EXTERNAL_ACTION
            self.set_rgb('red')
            self.get_logger().info("第1检测口识别到红灯, 等待绿灯")
            return
        if self.traffic_light_state == 'green':
            self.set_rgb('green')
            self.get_logger().info("第1检测口识别到绿灯, 继续巡线")
        else:
            self.get_logger().warn("第1检测口未识别到红绿灯, 默认继续巡线")
        self._continue_line_following()

    def _handle_traffic_sign_junction(self):
        if self.traffic_sign_state is None:
            self.get_logger().warn("第3检测点未识别到交通路标, 继续巡线")
        else:
            self.get_logger().info(f"第3检测点识别到交通路标: {self.traffic_sign_state}")
        self._continue_line_following()

    def _handle_pick_junction(self):
        number = self.detected_number or self.default_target_number
        self.detected_number = number
        self.get_logger().info(f"第5路口数字判断为 {number}, 开始夹取色块")
        if self.pick_client.service_is_ready():
            self.pick_client.call_async(Trigger.Request())
        else:
            self.get_logger().warn("/self_driving_automatic_pick/pick 服务未就绪, 跳过服务调用并按等待时间继续")
        self.pending_external_action = 'pick'
        self.external_action_start_time = time.time()
        self.state = STATE_WAITING_EXTERNAL_ACTION

    def _handle_branch_1_junction(self, sensor_data):
        number = self.detected_number or self.default_target_number
        if number == '1':
            if self._sensor_pattern(sensor_data) != 'TFFF':
                self.get_logger().warn(f"第6路口数字为1, 但传感器模式是 {self._sensor_pattern(sensor_data)}, 仍按左转处理")
            self.get_logger().info("第6路口: 数字为1, TFFF分支左转去1号位置")
            self.current_junction_index = len(self.expected_junctions)
            self._start_junction_turn_after_forward('left')
        else:
            self.get_logger().info("第6路口: 数字为2, 直接通过")
            self._continue_line_following()

    def _handle_branch_2_junction(self, sensor_data):
        number = self.detected_number or self.default_target_number
        if number == '2':
            if self._sensor_pattern(sensor_data) != 'TFFF':
                self.get_logger().warn(f"第7路口数字为2, 但传感器模式是 {self._sensor_pattern(sensor_data)}, 仍按右转处理")
            self.get_logger().info("第7路口: 数字为2, TFFF分支右转")
            self._start_junction_turn_after_forward('right')
        else:
            self.get_logger().info("第7路口: 数字为1, 已在1号分支处理, 结束路线")
            self.state = STATE_ARRIVED

    def _handle_waiting_external_action(self):
        if self.pending_external_action == 'traffic_light':
            if self.traffic_light_state == 'green':
                self.pending_external_action = None
                self.set_rgb('green')
                self.get_logger().info("红灯等待结束, 识别到绿灯, 继续巡线")
                self._continue_line_following()
            else:
                self.stop_robot()
            return

        if self.pending_external_action == 'pick':
            if time.time() - self.external_action_start_time >= self.pick_wait_time:
                self.pending_external_action = None
                self.get_logger().info("夹取等待完成, 继续巡线")
                self._continue_line_following()
            else:
                self.stop_robot()
            return

        self.pending_external_action = None
        self._continue_line_following()

    def _handle_forward_at_junction(self):
        """路口前进补偿: 前进一段距离后再转弯"""
        elapsed = time.time() - self.forward_start_time
        if elapsed >= self.speed['junction_forward_time']:
            self.stop_robot()
            action = self.pending_junction_action
            self.pending_junction_action = None
            if action is None:
                self.state = STATE_LINE_FOLLOWING
                self.line_following_start_time = time.time()
            else:
                self.state = STATE_TURNING_AT_JUNCTION
                self.start_turn(action, STATE_LINE_FOLLOWING)
        else:
            self.move_forward()

    def _handle_arrived(self):
        """到达目的地后的处理"""
        self.current_position = self.target_position
        self.target_position = None
        self.state = STATE_IDLE
        self.expected_junctions = []
        self.current_junction_index = 0
        self.has_arrived_before = True

        self.play_buzzer()
        self.set_rgb("green")
        self.get_logger().info(f"已到达位置: {self.current_position}, 状态: IDLE")

        # 1秒后关灯
        threading.Timer(1.0, lambda: self.set_rgb("None")).start()

    def _do_line_following(self, s0, s1, s2, s3):
        """基础巡线逻辑"""
        action = ""

        # if s0 and not s1 and not s2 and not s3:
        #     action = "右大转"
        #     self.sharp_right_turn()
        # elif not s0 and not s1 and not s2 and s3:
        #     action = "左大转"
        #     self.sharp_left_turn()
        if s0 and not s1 and s2 and s3:
            action = "左转"
            self.turn_left()
        elif s0 and s1 and not s2 and s3:
            action = "右转"
            self.turn_right()
        elif s0 and s1 and not s2 and not s3:
            action = "右中转"
            self.medium_right_turn()
        elif not s0 and not s1 and s2 and s3:
            action = "左中转"
            self.medium_left_turn()
        elif s0 and s1 and s2 and not s3:
            action = "右大转"
            self.sharp_right_turn()
        elif not s0 and s1 and s2 and s3:
            action = "左大转"
            self.sharp_left_turn()
        elif s0 and not s1 and not s2 and s3:
            action = "直走"
            self.move_forward()
        elif not s0 and not s1 and not s2 and not s3:
            # 全部没检测到线, 停车等待路口决策
            action = "搜索线-停车"
            self.stop_robot()
        else:
            action = "直走"
            self.move_forward()

        if action != self.last_action:
            self.get_logger().info(f"巡线: {action}")
            self.last_action = action

        # 记录运动
        self.record_motion([s0, s1, s2, s3], action)

    # ========== 运动控制 ==========

    def stop_robot(self):
        cmd = Twist()
        self.mecanum_pub.publish(cmd)

    def move_forward(self):
        cmd = Twist()
        cmd.linear.x = self.speed['forward_speed']
        self.mecanum_pub.publish(cmd)

    def move_forward_slow(self):
        cmd = Twist()
        cmd.linear.x = self.speed['forward_slow_speed']
        self.mecanum_pub.publish(cmd)

    def turn_left(self):
        cmd = Twist()
        cmd.linear.x = self.speed['turn_linear_speed']
        cmd.angular.z = self.speed['turn_angular_speed']
        self.mecanum_pub.publish(cmd)

    def turn_right(self):
        cmd = Twist()
        cmd.linear.x = self.speed['turn_linear_speed']
        cmd.angular.z = -self.speed['turn_angular_speed']
        self.mecanum_pub.publish(cmd)

    def sharp_left_turn(self):
        cmd = Twist()
        cmd.linear.x = self.speed['sharp_linear_speed']
        cmd.angular.z = self.speed['sharp_angular_speed']
        self.mecanum_pub.publish(cmd)

    def sharp_right_turn(self):
        cmd = Twist()
        cmd.linear.x = self.speed['sharp_linear_speed']
        cmd.angular.z = -self.speed['sharp_angular_speed']
        self.mecanum_pub.publish(cmd)

    def medium_left_turn(self):
        cmd = Twist()
        cmd.linear.x = self.speed['medium_linear_speed']
        cmd.angular.z = self.speed['medium_angular_speed']
        self.mecanum_pub.publish(cmd)

    def medium_right_turn(self):
        cmd = Twist()
        cmd.linear.x = self.speed['medium_linear_speed']
        cmd.angular.z = -self.speed['medium_angular_speed']
        self.mecanum_pub.publish(cmd)

    # ========== 外设控制 ==========

    def set_rgb(self, color):
        rgb_msg = RGBStates()
        rgb_state1 = RGBState()
        rgb_state1.index = 1
        rgb_state2 = RGBState()
        rgb_state2.index = 2

        colors = {
            "red": (255, 0, 0),
            "green": (0, 255, 0),
            "yellow": (255, 255, 0),
            "blue": (0, 0, 255),
        }
        r, g, b = colors.get(color, (0, 0, 0))
        rgb_state1.red, rgb_state1.green, rgb_state1.blue = r, g, b
        rgb_state2.red, rgb_state2.green, rgb_state2.blue = r, g, b

        rgb_msg.states = [rgb_state1, rgb_state2]
        self.rgb_pub.publish(rgb_msg)

    def play_buzzer(self):
        buzzer_msg = BuzzerState()
        buzzer_msg.freq = 1000
        buzzer_msg.on_time = 0.1
        buzzer_msg.off_time = 0.1
        buzzer_msg.repeat = 2
        self.buzzer_pub.publish(buzzer_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerNavigation()
    try:
        rclpy.spin(node)
    finally:
        # if node.motion_log:
        #     node.print_motion_log()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
