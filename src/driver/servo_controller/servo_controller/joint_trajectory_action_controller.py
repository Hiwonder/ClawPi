import time
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState


class JointTrajectoryActionController:
    def __init__(self, node, pwm_pub, controller_namespace, controllers):
        self.node = node
        self.pwm_pub = pwm_pub
        self.joint_names = [c.joint_name for c in controllers]
        self.joint_to_controller = {c.joint_name: c for c in controllers}

        self.action_server = ActionServer(
            node, FollowJointTrajectory,
            controller_namespace + '/follow_joint_trajectory',
            self.on_trajectory)

    @staticmethod
    def _to_sec(t):
        return t.sec + t.nanosec * 1e-9

    def _publish_pwm(self, duration, positions):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for sid, pulse in positions:
            s = PWMServoState()
            s.id = [int(sid)]
            s.position = [int(pulse)]
            msg.state.append(s)
        self.pwm_pub.publish(msg)

    def on_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        num_points = len(traj.points)
        if num_points == 0:
            goal_handle.abort()
            return

        lookup = [traj.joint_names.index(n) for n in self.joint_names]

        times = [self._to_sec(p.time_from_start) for p in traj.points]
        durations = [0.0] * num_points
        durations[0] = times[0]
        for i in range(1, num_points):
            durations[i] = times[i] - times[i - 1]

        self.node.get_logger().info(
            '\033[1;32mTrajectory %d pts, dur=%.2fs\033[0m' %
            (num_points, times[-1]))

        for seg in range(num_points):
            if goal_handle.is_cancel_requested:
                goal_handle.abort()
                return
            if durations[seg] <= 0.0:
                continue

            positions = []
            for j, name in enumerate(self.joint_names):
                rad = traj.points[seg].positions[lookup[j]]
                ctrl = self.joint_to_controller[name]
                pulse = ctrl.rad_to_pulse(rad)
                positions.append([ctrl.servo_id, pulse])

            self.node.get_logger().info('seg %d dur=%.2fs %s' %
                                        (seg, durations[seg], str(positions)))
            self._publish_pwm(durations[seg], positions)
            time.sleep(durations[seg])

        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        goal_handle.succeed()
        return result
