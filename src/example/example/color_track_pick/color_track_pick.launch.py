import os
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_pkg = get_package_share_directory('peripherals')
        controller_pkg = get_package_share_directory('controller')
    else:
        peripherals_pkg = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_pkg = '/home/ubuntu/ros2_ws/src/driver/controller'

    debug = LaunchConfiguration('debug', default='true')
    enable_display = LaunchConfiguration('enable_display', default='true')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)
    enable_display_arg = DeclareLaunchArgument(
        'enable_display', default_value=enable_display)

    # USB camera
    usb_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_pkg, 'launch/usb_cam.launch.py')),
        condition=IfCondition(debug),
    )

    # main controller (ros_robot_controller + servo_controller + mecanum)
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_pkg, 'launch/controller.launch.py')),
        condition=IfCondition(debug),
    )

    # color track pick
    color_track_pick_node = Node(
        package='example',
        executable='color_track_pick',
        output='screen',
        parameters=[{'display': enable_display, 'debug': debug}],
    )

    return [
        debug_arg,
        enable_display_arg,
        usb_cam_launch,
        controller_launch,
        color_track_pick_node,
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
