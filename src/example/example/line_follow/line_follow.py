#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString
from ros_robot_controller_msgs.msg import RGBStates, RGBState
import sdk.FourInfrared as infrared
from sdk.pid import PID

TURN_DURATION = 3.5                    # pivot turn duration s（原地转弯持续时间 秒）
TURN_SPEED = -1.45                     # turn angular speed rad/s（转弯角速度 弧度/秒）
COOLDOWN = 1.0                         # cooldown after turn / crossroad s（转弯/路口后冷却时间 秒）
CROSSROADS_CONFIRM = 5                 # consecutive frames to confirm crossroads（确认路口所需连续帧数）
CROSSROADS_STOP_DURATION = 0.5         # stop duration at crossroads s（路口停车持续时间 秒）
FORWARD_BEFORE_TURN_DURATION = 0.5     # forward nudge before pivot turn s（转弯前向前微调时间 秒）
FORWARD_BEFORE_TURN_SPEED = 0.17       # forward nudge speed m/s（转弯前向前微调速度 米/秒）
U_TURN_TIMEOUT = 5.0                   # U-turn fallback timeout s（U 型转弯超时时间 秒）
U_TURN_CHECK_DELAY = 1.0               # delay before checking middle sensors s（检测中间传感器前的延时 秒）
U_TURN_CONFIRM = 2                     # consecutive middle-line frames（中间黑线连续确认帧数）
ROUTE_ACTIONS = ('C', 'R', 'L', 'U', 'S')


class LineFollow(Node):
    def __init__(self):
        super().__init__('line_follow')
        self.cmd_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.all_black_pub = self.create_publisher(Bool, '~/all_black', 1)
        self.crossroads_stop_pub = self.create_publisher(Bool, '~/crossroads_stop', 1)
        self.rgb_pub = self.create_publisher(RGBStates, 'sonar_controller/set_rgb', 10)
        self.line = infrared.FourInfrared()

        # turn off all RGB LEDs on start (delayed for DDS discovery)
        self._rgb_off_timer = self.create_timer(1.5, self._delayed_rgb_off)

        self.running = False
        self.mode = 'default'          # 'default' | 'receive'
        self.receive_cmd = ''          # '' | 'stop_next_road'
        self.route = []                # crossroads action queue ['C', 'R', 'L', 'U', 'S']
        self._pending_turn = 0         # 0=straight, +1=right, -1=left

        # turn state
        self.turn_dir = 0              # 0=none, +1=right, -1=left
        self.turn_end_time = 0.0
        self.turn_start_time = 0.0
        self.cooldown_until = 0.0
        self.is_u_turn = False
        self.u_turn_start_time = 0.0
        self.u_turn_line_count = 0

        # crossroads state
        self.crossroads_phase = ''       # '' | 'stopping' | 'forward_before_turn'
        self.crossroads_phase_start = 0.0
        self.crossroads_confirm = 0
        self.crossroads_count = 0

        # PID for smooth line following
        self.pid = PID(P=0.8, I=0.0, D=0.02)
        self.pid.SetPoint = 0

        # services·
        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        self.create_service(SetString, '~/set_mode', self.set_mode_callback)
        self.create_service(SetString, '~/cmd', self.cmd_callback)
        self.create_service(Trigger, '~/get_crossroads_count', self.get_crossroads_count_callback)
        self.create_service(Trigger, '~/reset_crossroads_count', self.reset_crossroads_count_callback)
        self.create_service(SetString, '~/debug_turn', self.debug_turn_callback)
        self.create_service(Trigger, '~/u_turn', self.u_turn_callback)

        self.timer = self.create_timer(0.01, self.control_loop)
        self.cmd_pub.publish(Twist())
        self.get_logger().info('\033[1;32mLine follow ready\033[0m')

    # ── services ────────────────────────────
    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def set_running_callback(self, req, resp):
        self.running = req.data
        if req.data:
            self.pid.clear()
            self.pid.SetPoint = 0
        else:
            self.cmd_pub.publish(Twist())
            self.turn_dir = 0
            self.is_u_turn = False
            self.u_turn_line_count = 0
        resp.success = True
        resp.message = 'running' if req.data else 'stopped'
        self.get_logger().info(f'SetBool: {resp.message}')
        return resp

    def set_mode_callback(self, req, resp):
        m = req.data.strip().lower()
        if m in ('default', 'receive'):
            self.mode = m
            self.receive_cmd = ''
            self.route = []
            resp.success = True
            resp.message = f'mode={self.mode}'
            self.get_logger().info(f'\033[1;36mMode: {self.mode}\033[0m')
        else:
            resp.success = False
            resp.message = 'invalid mode (default|receive)'
        return resp

    def cmd_callback(self, req, resp):
        c = req.data.strip().upper()
        if c == 'STOP':
            self.running = False
            self.cmd_pub.publish(Twist())
            self.turn_dir = 0
            self.is_u_turn = False
            self.u_turn_line_count = 0
            resp.success = True
            resp.message = 'stopped'
        elif c == 'CONTINUE':
            self.running = True
            resp.success = True
            resp.message = 'continuing'
        elif c == 'STOP_NEXT_ROAD':
            self.receive_cmd = 'stop_next_road'
            self.mode = 'receive'
            resp.success = True
            resp.message = 'will stop at next crossroads'
        elif len(c) > 1:
            invalid = [ch for ch in c if ch not in ROUTE_ACTIONS]
            if not invalid:
                self.route = list(c)
                self.mode = 'receive'
                resp.success = True
                resp.message = f'route: {"".join(self.route)}'
            else:
                resp.success = False
                resp.message = 'invalid route chars (C R L U S)'
        else:
            if c in ROUTE_ACTIONS:
                self.route = [c]
                self.mode = 'receive'
                resp.success = True
                resp.message = f'route: {"".join(self.route)}'
            else:
                resp.success = False
                resp.message = 'invalid cmd (stop|continue|stop_next_road|R|L|C|U|S)'
        if resp.success:
            self.get_logger().info(f'\033[1;36mCmd: {resp.message}\033[0m')
        return resp

    def get_crossroads_count_callback(self, req, resp):
        resp.success = True
        resp.message = f'crossroads passed: {self.crossroads_count}'
        self.get_logger().info(f'\033[1;36m{resp.message}\033[0m')
        return resp

    def reset_crossroads_count_callback(self, req, resp):
        self.crossroads_count = 0
        resp.success = True
        resp.message = 'crossroads count reset'
        self.get_logger().info('\033[1;36mcount reset\033[0m')
        return resp

    def debug_turn_callback(self, req, resp):
        c = req.data.strip().upper()
        if c == 'R':
            self._start_turn(time.time(), 1)
            resp.message = 'debug right turn'
        elif c == 'L':
            self._start_turn(time.time(), -1)
            resp.message = 'debug left turn'
        elif c == 'C':
            self._start_turn(time.time(), 0)
            resp.message = 'debug straight'
        elif c == 'U':
            self._start_u_turn(time.time())
            resp.message = 'debug u-turn'
        else:
            resp.success = False
            resp.message = 'use R/L/C/U'
            return resp
        resp.success = True
        self.get_logger().info(f'\033[1;35mDebug turn: {resp.message}\033[0m')
        return resp

    def u_turn_callback(self, req, resp):
        self._start_u_turn(time.time())
        resp.success = True
        resp.message = 'u-turn'
        return resp

    # ── RGB ──────────────────────────────────
    def _delayed_rgb_off(self):
        self._rgb_off_timer.cancel()
        msg = RGBStates()
        for i in [0, 1]:
            s = RGBState()
            s.index = i
            s.red = 0
            s.green = 0
            s.blue = 0
            msg.states.append(s)
        self.rgb_pub.publish(msg)
        self.get_logger().info('\033[1;36mRGB off\033[0m')

    # ── turn helper ─────────────────────────
    def _start_turn(self, now, direction):
        """Begin forward-nudge → pivot-turn. direction: -1=L, 0=C, +1=R"""
        self.is_u_turn = False
        self.u_turn_line_count = 0
        self._pending_turn = direction
        self.crossroads_phase = 'forward_before_turn'
        self.crossroads_phase_start = now

    def _start_u_turn(self, now):
        self.turn_dir = 1
        self.turn_end_time = now + U_TURN_TIMEOUT
        self.turn_start_time = now
        self.is_u_turn = True
        self.u_turn_start_time = now
        self.u_turn_line_count = 0
        self.get_logger().info('\033[1;35mU-turn 180°\033[0m')

    # ── main loop ───────────────────────────
    def control_loop(self):
        now = time.time()

        # turning in progress (no running check — debug_turn needs this)
        if self.turn_dir != 0:
            if self.is_u_turn:
                if now - self.u_turn_start_time >= U_TURN_CHECK_DELAY:
                    s = [not v for v in self.line.readData()]
                    if s[1] and s[2]:
                        self.u_turn_line_count += 1
                    else:
                        self.u_turn_line_count = 0

                    if self.u_turn_line_count >= U_TURN_CONFIRM:
                        self.turn_dir = 0
                        self.is_u_turn = False
                        self.u_turn_line_count = 0
                        self.cooldown_until = now + COOLDOWN
                        self.pid.clear()
                        self.pid.SetPoint = 0
                        self.cmd_pub.publish(Twist())
                        self.get_logger().info('\033[1;35mU-turn done (line detected)\033[0m')
                        return

                if now >= self.turn_end_time:
                    self.turn_dir = 0
                    self.is_u_turn = False
                    self.u_turn_line_count = 0
                    self.cooldown_until = now + COOLDOWN
                    self.pid.clear()
                    self.pid.SetPoint = 0
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info('\033[1;31mU-turn timeout\033[0m')
                    return

                twist = Twist()
                twist.angular.z = self.turn_dir * TURN_SPEED
                self.cmd_pub.publish(twist)
                return

            if now >= self.turn_end_time:
                self.turn_dir = 0
                self.cooldown_until = now + COOLDOWN
                self.pid.clear()
                self.pid.SetPoint = 0
                self.cmd_pub.publish(Twist())
                self.get_logger().info('\033[1;33mTurn timeout\033[0m')
            else:
                # sensor-based early stop after 1s delay
                if now - self.turn_start_time >= 1.0:
                    s = [not v for v in self.line.readData()]
                    if s[1] and s[2]:
                        self.turn_dir = 0
                        self.cooldown_until = now + COOLDOWN
                        self.pid.clear()
                        self.pid.SetPoint = 0
                        self.cmd_pub.publish(Twist())
                        self.get_logger().info('\033[1;35mTurn done (line detected)\033[0m')
                        return
                twist = Twist()
                twist.angular.z = self.turn_dir * TURN_SPEED
                self.cmd_pub.publish(twist)
            return

        # crossroads stop phase — hold robot still for 2s
        if self.crossroads_phase == 'stopping':
            self.cmd_pub.publish(Twist())
            if now - self.crossroads_phase_start >= CROSSROADS_STOP_DURATION:
                if self.mode == 'default':
                    self._start_turn(now, 1)
                elif self.mode == 'receive':
                    if self.receive_cmd == 'stop_next_road':
                        self.running = False
                        self.crossroads_stop_pub.publish(Bool(data=True))
                        self.receive_cmd = ''
                        self.route = []
                        self.mode = 'default'
                        self.get_logger().info('\033[1;35mCrossroads stop — parked, mode=default\033[0m')
                        self.crossroads_phase = ''
                        self.cooldown_until = now + COOLDOWN
                    elif self.route:
                        action = self.route.pop(0)
                        if action == 'S':
                            self.running = False
                            self.crossroads_stop_pub.publish(Bool(data=True))
                            self.route = []
                            self.mode = 'default'
                            self.get_logger().info('\033[1;35mRoute S — parked, mode=default\033[0m')
                            self.crossroads_phase = ''
                            self.cooldown_until = now + COOLDOWN
                    else:
                        self.crossroads_phase = ''
                        self.cooldown_until = now + COOLDOWN
            return

        # forward nudge before pivot turn — align rotation axis over crossroads
        if self.crossroads_phase == 'forward_before_turn':
            if now - self.crossroads_phase_start >= FORWARD_BEFORE_TURN_DURATION:
                self.turn_dir = self._pending_turn
                if self._pending_turn != 0:
                    self.turn_end_time = now + TURN_DURATION
                    self.turn_start_time = now
                else:
                    self.pid.clear()
                    self.pid.SetPoint = 0
                self.crossroads_phase = ''
                self.cooldown_until = now + COOLDOWN
            else:
                twist = Twist()
                twist.linear.x = FORWARD_BEFORE_TURN_SPEED
                self.cmd_pub.publish(twist)
            return

        if not self.running:
            return

        # read sensors
        s = [not v for v in self.line.readData()]
        self.get_logger().info(
            f'S0={int(s[0])} S1={int(s[1])} S2={int(s[2])} S3={int(s[3])}')
        self.all_black_pub.publish(Bool(data=all(s)))

        # crossroads detection (both modes, outside cooldown)
        if now > self.cooldown_until:
            is_crossroads = (s == [False, False, False, True] or
                           s == [True, False, False, False] or
                           s == [False, False, False, False])
            if is_crossroads:
                self.crossroads_confirm += 1
                if self.crossroads_confirm >= CROSSROADS_CONFIRM:
                    self.crossroads_confirm = 0
                    self.crossroads_count += 1
                    self.get_logger().info(
                        f'\033[1;33mCrossroads #{self.crossroads_count}\033[0m')

                    if self.mode == 'receive':
                        if self.receive_cmd == 'stop_next_road':
                            self.crossroads_phase = 'stopping'
                            self.crossroads_phase_start = now
                        elif self.route:
                            action = self.route[0]  # peek
                            if action in ('C', 'R', 'L', 'U'):
                                self.route.pop(0)
                                if not self.route:
                                    self.receive_cmd = 'stop_next_road'
                                    self.get_logger().info('\033[1;36mRoute empty — next crossroads auto-S\033[0m')
                                if action == 'U':
                                    self._start_u_turn(now)
                                else:
                                    self._start_turn(now, {'C': 0, 'R': 1, 'L': -1}[action])
                            else:  # S
                                self.crossroads_phase = 'stopping'
                                self.crossroads_phase_start = now
                        else:
                            self.crossroads_phase = ''
                            self.cooldown_until = now + COOLDOWN
                    else:  # default
                        self.crossroads_phase = 'stopping'
                        self.crossroads_phase_start = now
                    return
            else:
                self.crossroads_confirm = max(0, self.crossroads_confirm - 1)

        # all-black → immediate stop, don't let PID drive through crossroads
        if not any(s):
            self.cmd_pub.publish(Twist())
            return

        # PID line following — weighted sensor position
        twist = Twist()
        active = [i for i, v in enumerate(s) if v]
        if active:
            positions = [-3, -1, 1, 3]
            feedback = sum(positions[i] for i in active) / len(active)
            self.pid.update(feedback)
            twist.angular.z = max(-1.38, min(1.38, -float(self.pid.output)))
            twist.linear.x = max(0.16, 0.18 - abs(feedback) * 0.01)
        else:
            twist.linear.x = 0.16

        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = LineFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
