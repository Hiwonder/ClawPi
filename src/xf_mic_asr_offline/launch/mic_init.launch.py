from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService

def generate_launch_description():
    wonder_echo_pro_node = Node(
        package="xf_mic_asr_offline",
        executable="wonder_echo_pro_node.py",
        output='screen',
        parameters=[{"port": "/dev/ring_mic"}],
    )
    return LaunchDescription([wonder_echo_pro_node])

if __name__ == '__main__':
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
