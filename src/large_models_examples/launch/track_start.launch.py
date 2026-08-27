import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    # Launch the vocal_detect node(启动 vocal_detect 节点)
    vocal_detect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/vocal_detect.launch.py'))
    )

    # Launch the agent_process node(启动 agent_process 节点)
    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/agent_process.launch.py'))
    )

    # Enable the tts_node node(启动 tts_node 节点)
    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/tts_node.launch.py'))
    )

    # task_start 参数声明 (task_start parameter declaration)
    task_start_arg = DeclareLaunchArgument('task_start', default_value='true',
                                           description='Enable/disable task execution (true/false)')

    vllm_track_node = Node(
        package='large_models_examples',
        executable='vllm_track',
        name='vllm_track',
        output='screen',
        parameters=[{'task_start': LaunchConfiguration('task_start', default='true')}],
    )

    # Enable the USB camera node (启动 USB 摄像头节点)
    camera_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[os.path.join(peripherals_package_path, 'config', 'usb_cam_param.yaml')]
    )

    # Return all nodes and child launches(返回所有节点和子 Launch)
    return LaunchDescription([
        task_start_arg,
        vocal_detect_launch,
        agent_process_launch,
        tts_node_launch,
        vllm_track_node,
        camera_node,
    ])
