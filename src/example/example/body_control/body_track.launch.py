import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def launch_setup():
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    camera_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        output='screen',
        name='usb_cam',
        respawn=True,
        parameters=[os.path.join(peripherals_package_path, 'config', 'usb_cam_param.yaml')],
    )
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
    )

    camera_topic = LaunchConfiguration('camera_topic')
    model_name = LaunchConfiguration('model_name')
    model_size = ParameterValue(LaunchConfiguration('model_size'), value_type=int)
    conf = ParameterValue(LaunchConfiguration('conf'), value_type=float)
    yolo_display = ParameterValue(LaunchConfiguration('yolo_display'), value_type=bool)

    camera_topic_arg = DeclareLaunchArgument('camera_topic', default_value='/image_raw')
    model_name_arg = DeclareLaunchArgument('model_name', default_value='yolo26n')
    model_size_arg = DeclareLaunchArgument('model_size', default_value='0')
    conf_arg = DeclareLaunchArgument('conf', default_value='0.5')
    yolo_display_arg = DeclareLaunchArgument('yolo_display', default_value='false')

    yolo_node = Node(
        package='example',
        executable='yolo_node',
        name='yolo',
        output='screen',
        parameters=[{
            'start': False,
            'image_topic': camera_topic,
            'model': model_name,
            'model_size': model_size,
            'conf': conf,
            'task': 'detect',
            'display': yolo_display,
        }]
    )

    display = ParameterValue(LaunchConfiguration('display'), value_type=bool)
    target_class = LaunchConfiguration('target_class')

    display_arg = DeclareLaunchArgument('display', default_value='true')
    target_class_arg = DeclareLaunchArgument('target_class', default_value='person')

    body_track_node = Node(
        package='example',
        executable='body_track',
        output='screen',
        parameters=[{
            'display': display,
            'image_topic': camera_topic,
            'target_class': target_class,
        }]
    )

    return [camera_topic_arg,
            model_name_arg,
            model_size_arg,
            conf_arg,
            yolo_display_arg,
            display_arg,
            target_class_arg,
            camera_node,
            controller_launch,
            yolo_node,
            body_track_node,
            ]

def generate_launch_description():
    return LaunchDescription(launch_setup())

if __name__ == '__main__':
    # 创建一个LaunchDescription对象(create a LaunchDescription object)
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
