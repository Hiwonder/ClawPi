#!/usr/bin/env python3
# encoding: utf-8
# @data:2022/11/18
# @author:aiden
# Voice control robotic arm(语音控制机械臂)
import os
import json
import time
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from xf_mic_asr_offline import voice_play
from ros_robot_controller_msgs.msg import BuzzerState, SetPWMServoState, PWMServoState

# servo config
SERVO_ARM = 3
SERVO_GRIPPER = 4
ARM_DOWN = 1200
ARM_UP = 1800
GRIP_CLOSE = 1700
GRIP_OPEN = 2200


class VoiceControlColorDetectNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)

        self.language = os.environ['ASR_LANGUAGE']
        self.busy = False
        self.create_subscription(String, '/asr_node/voice_words', self.words_callback, 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.pwm_pub = self.create_publisher(SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)

        self.create_client(Trigger, '/asr_node/init_finish').wait_for_service()
        self.create_client(Trigger, '/ros_robot_controller/init_finish').wait_for_service()

        self.play('running')

        self.get_logger().info('唤醒口令: 小幻小幻(Wake up word: hello hiwonder)')
        self.get_logger().info('唤醒后15秒内可以不用再唤醒(No need to wake up within 15 seconds after waking up)')
        self.get_logger().info('控制指令: 拔个萝卜 拿给我(Voice command: pick a carrot/pass me please)')
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def play(self, name):
        voice_play.play(name, language=self.language)

    def _set_servos(self, *servos, duration=0.05):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for s in servos:
            st = PWMServoState()
            st.id = [int(s[0])]
            st.position = [int(s[1])]
            msg.state.append(st)
        self.pwm_pub.publish(msg)

    def _pick(self):
        self.busy = True
        # grip close
        self._set_servos([SERVO_GRIPPER, GRIP_CLOSE], duration=0.5)
        time.sleep(0.6)
        # arm up
        self._set_servos([SERVO_ARM, ARM_UP], duration=0.7)
        time.sleep(1.5)
        self.busy = False

    def _give(self):
        self.busy = True
        # arm down
        self._set_servos([SERVO_ARM, ARM_DOWN], duration=0.6)
        time.sleep(0.7)
        # grip open
        self._set_servos([SERVO_GRIPPER, GRIP_OPEN], duration=0.6)
        time.sleep(0.8)
        self.busy = False

    def words_callback(self, msg):
        words = json.dumps(msg.data, ensure_ascii=False)[1:-1]
        if self.language == 'Chinese':
            words = words.replace(' ', '')
        self.get_logger().info('words: %s' % words)
        if words is not None and words not in ['唤醒成功(wake-up-success)', '休眠(Sleep)', '失败5次(Fail-5-times)', '失败10次(Fail-10-times']:
            if self.busy:
                return
            if words == '拔个萝卜' or words == 'pick a carrot':
                self.play('ok')
                threading.Thread(target=self._pick, daemon=True).start()
            elif words == '拿给我' or words == 'pass me please':
                self.play('come')
                threading.Thread(target=self._give, daemon=True).start()
        elif words == '唤醒成功(wake-up-success)':
            self.play('awake')
        elif words == '休眠(Sleep)':
            msg = BuzzerState()
            msg.freq = 1900
            msg.on_time = 0.05
            msg.off_time = 0.01
            msg.repeat = 1
            self.buzzer_pub.publish(msg)


def main():
    node = VoiceControlColorDetectNode('VoiceControMovelNode')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
