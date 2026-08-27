import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    os.environ.setdefault('need_compile', 'False')
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    enable_display = LaunchConfiguration('enable_display', default='false')
    target_color = LaunchConfiguration('target_color', default='red')
    start_camera = LaunchConfiguration('start_camera', default='true')
    start_controller = LaunchConfiguration('start_controller', default='true')

    enable_display_arg = DeclareLaunchArgument('enable_display', default_value=enable_display)
    target_color_arg = DeclareLaunchArgument('target_color', default_value=target_color)
    start_camera_arg = DeclareLaunchArgument('start_camera', default_value=start_camera)
    start_controller_arg = DeclareLaunchArgument('start_controller', default_value=start_controller)

    usb_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(peripherals_package_path, 'launch/usb_cam.launch.py')),
        condition=IfCondition(start_camera),
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(start_controller),
    )

    automatic_pick_node = Node(
        package='example',
        executable='automatic_pick',
        output='screen',
        parameters=[{'display': enable_display}],
    )

    return [
        enable_display_arg,
        target_color_arg,
        start_camera_arg,
        start_controller_arg,
        usb_cam_launch,
        controller_launch,
        automatic_pick_node,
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
