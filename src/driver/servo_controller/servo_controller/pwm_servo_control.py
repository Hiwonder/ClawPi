from servo_controller_msgs.msg import ServoPosition, ServosPosition


def set_servo_position(pub, duration, positions):
    """
    Send PWM servo positions via ROS2 topic.

    Args:
        pub:   ROS2 publisher for ServosPosition
        duration: movement time in seconds (float)
        positions: tuple of (id, position) pairs, e.g. ((1, 1500), (2, 1200))
    """
    msg = ServosPosition()
    msg.duration = float(duration)
    msg.position_unit = 'pulse'
    for i in positions:
        sp = ServoPosition()
        sp.id = i[0]
        sp.position = float(i[1])
        msg.position.append(sp)
    pub.publish(msg)


if __name__ == '__main__':
    import time
    import rclpy
    from rclpy.node import Node

    rclpy.init()
    node = Node('servo_control_demo')
    pub = node.create_publisher(ServosPosition, 'servo_controller', 1)

    while rclpy.ok():
        set_servo_position(pub, 1, ((1, 1500), (2, 1500), (5, 1500), (6, 1500)))
        time.sleep(1)
        set_servo_position(pub, 1, ((1, 1500), (2, 1500), (5, 1500), (6, 1800)))
        time.sleep(1)