import os
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def launch_setup(context):
    # main controller (ros_robot_controller + servo_controller + mecanum)
    controller_pkg = get_package_share_directory('controller')
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_pkg, 'launch/controller.launch.py')),
    )

    # line follower (default off 鈥?start via /line_follower/set_running)
    line_follower_node = Node(
        package='example',
        executable='line_follow',
        output='screen',
    )

    return [
        controller_launch,
        line_follower_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
