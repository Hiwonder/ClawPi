#!/usr/bin/env python3
import math
import threading
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from servo_controller_msgs.msg import ServosPosition, ServoState, ServoStateList
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState
from servo_controller.joint_position_controller import JointPositionController
from servo_controller.joint_trajectory_action_controller import JointTrajectoryActionController



class PwmServoController(Node):
    def __init__(self):
        super().__init__('pwm_servo_controller',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        self.controllers = {}       # joint_name → JointPositionController
        self.positions = {}         # servo_id → current_pulse
        self.pwm_pub = self.create_publisher(SetPWMServoState, 'pwm_command', 10)

        self.load_joints()

        # subscribers
        self.create_subscription(
            ServosPosition, 'servo_controller', self.on_servo_command, 1)
        self.create_subscription(
            JointState, 'joint_controller', self.on_joint_command, 1)

        # publishers
        self.joint_states_pub = self.create_publisher(JointState, '~/joint_states', 1)
        self.servo_states_pub = self.create_publisher(ServoStateList, '~/servo_states', 1)

        # services
        self.create_service(Trigger, '~/init_finish', self.on_init_check)

        # background joint_states loop
        self.clock = self.get_clock()
        threading.Thread(target=self.publish_loop, daemon=True).start()

        self.get_logger().info('\033[1;32mPWM servo controller ready, %d joints\033[0m'
                               % len(self.controllers))

    # ── config ──────────────────────────

    def load_joints(self):
        """Load joint definitions from ROS2 parameters."""
        joints_param = self.get_parameters_by_prefix('joints')
        if not joints_param:
            self.get_logger().warn('No joint config found')
            return

        # joints_param is flattened: 'joint1.id', 'joint1.init', ...
        joint_data = {}
        for k, v in joints_param.items():
            parts = k.split('.')
            name = parts[0]
            attr = parts[1]
            if name not in joint_data:
                joint_data[name] = {}
            joint_data[name][attr] = v.value

        for name, cfg in joint_data.items():
            ctrl = JointPositionController(cfg, name)
            self.controllers[name] = ctrl
            self.positions[ctrl.servo_id] = ctrl.init_pulse

        # create trajectory action controllers
        for ns in ['arm_controller', 'gripper_controller']:
            try:
                param_name = ns + '.joints'
                group = self.get_parameter(param_name).value
                ctrls = [self.controllers[n] for n in group if n in self.controllers]
                if ctrls:
                    jtac = JointTrajectoryActionController(self, self.pwm_pub, ns, ctrls)
                    self.get_logger().info(
                        '\033[1;32mAction server ready: /%s/follow_joint_trajectory (%s)\033[0m'
                        % (ns, ', '.join(group)))
            except Exception as e:
                self.get_logger().error('Failed to create %s action: %s' % (ns, e))

    # ── services ─────────────────────────

    def on_init_check(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    # ── pwm command helper ───────────────

    def _publish_pwm(self, duration, positions):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for sid, pulse in positions:
            s = PWMServoState()
            s.id = [int(sid)]
            s.position = [int(pulse)]
            msg.state.append(s)
        self.pwm_pub.publish(msg)

    # ── topic: servo_controller ──────────

    def on_servo_command(self, msg):
        """ServosPosition message — supports pulse / rad / deg."""
        units = []
        positions = []
        for i in msg.position:
            sid = i.id
            val = float(i.position)

            # find controller by servo id
            ctrl = None
            for c in self.controllers.values():
                if c.servo_id == sid:
                    ctrl = c
                    break

            if ctrl is None:
                continue

            if msg.position_unit == 'rad':
                pulse = ctrl.rad_to_pulse(val)
            elif msg.position_unit == 'deg':
                pulse = ctrl.rad_to_pulse(math.radians(val))
            else:  # pulse
                pulse = int(val)
                pulse = max(ctrl.min_pulse, min(ctrl.max_pulse, pulse))

            self.positions[sid] = pulse
            positions.append([sid, pulse])

        if positions:
            self._publish_pwm(msg.duration, positions)
            self.publish_servo_states(positions)

    # ── topic: joint_controller ──────────

    def on_joint_command(self, msg):
        """JointState message — radians, direct per-joint control."""
        for name, rad in zip(msg.name, msg.position):
            if name in self.controllers:
                ctrl = self.controllers[name]
                pulse = ctrl.rad_to_pulse(rad)
                self.positions[ctrl.servo_id] = pulse
                self._publish_pwm(0.02, [[ctrl.servo_id, pulse]])
                time.sleep(0.005)

    # ── feedback ─────────────────────────

    def publish_servo_states(self, positions):
        sl = ServoStateList()
        sl.header.stamp = self.clock.now().to_msg()
        for sid, pos in positions:
            s = ServoState()
            s.id = sid
            s.goal = pos
            s.position = pos
            s.error = 0
            s.voltage = 0
            sl.servo_state.append(s)
        self.servo_states_pub.publish(sl)

    def publish_loop(self):
        """Continuously publish joint_states for MoveIt feedback."""
        while rclpy.ok():
            try:
                msg = JointState()
                msg.header.stamp = self.clock.now().to_msg()
                msg.header.frame_id = \
                    self.get_parameter('base_frame').value if self.has_parameter('base_frame') else ''

                for name, ctrl in self.controllers.items():
                    msg.name.append(name)
                    pulse = self.positions.get(ctrl.servo_id, ctrl.init_pulse)
                    msg.position.append(ctrl.pulse_to_rad(pulse))

                self.joint_states_pub.publish(msg)
            except Exception:
                pass
            time.sleep(0.02)


def main():
    rclpy.init()
    node = PwmServoController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
