import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    project_root = os.path.dirname(pkg_dir)

    urdf_file = os.path.join(project_root, 'ros2_urdf', 'xeslam.urdf')
    ekf_file = os.path.join(project_root, 'ros2_urdf', 'ekf.yaml')
    slam_params = os.path.join(pkg_dir, 'config', 'slam_params.yaml')
    rviz_cfg = os.path.join(pkg_dir, 'rviz', 'mapping.rviz')
    odom_tf_script = os.path.join(pkg_dir, 'scripts', 'odom_to_tf.py')
    auto_save_script = os.path.join(pkg_dir, 'scripts', 'auto_map_saver.py')
    maps_dir = os.path.join(pkg_dir, 'maps')

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    use_ekf = LaunchConfiguration('use_ekf')
    start_agent = LaunchConfiguration('start_agent')
    start_rviz = LaunchConfiguration('start_rviz')
    agent_port = LaunchConfiguration('agent_port')
    map_name = LaunchConfiguration('map_name')

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py',
            )
        ),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': 'false',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen',
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='True de dung robot_localization EKF (khi da cam IMU)'),
        DeclareLaunchArgument('start_agent', default_value='true',
                              description='Tu dong bat micro_ros_agent UDP'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              description='Tu dong mo RViz2'),
        DeclareLaunchArgument('agent_port', default_value='8888',
                              description='Cong UDP cua micro-ROS Agent'),
        DeclareLaunchArgument('map_name', default_value='my_map',
                              description='Ten file ban do tu dong luu trong thu muc maps/'),

        # 1. micro-ROS Agent (ket noi Wi-Fi UDP voi ESP32)
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['udp4', '--port', agent_port],
            output='screen',
            condition=IfCondition(start_agent),
        ),

        # 2. Robot State Publisher (phat cay TF tinh tu xeslam.urdf)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),

        # 3a. Phat TF odom -> base_footprint + joint_states truc tiep tu /odom (mac dinh)
        ExecuteProcess(
            cmd=['python3', odom_tf_script],
            output='screen',
            condition=UnlessCondition(use_ekf),
        ),

        # 3b. Hoac dung EKF (robot_localization) khi da cai goi & cam lai IMU
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_file],
            condition=IfCondition(use_ekf),
        ),

        # 4. SLAM Toolbox (ve ban do 2D online)
        slam_toolbox_launch,

        # 5. Auto Map Saver: tu dong luu map lien tuc & luu ban cuoi ngay khi dong RViz2 / Ctrl+C
        ExecuteProcess(
            cmd=['python3', auto_save_script, maps_dir, map_name],
            output='screen',
        ),

        # 6. RViz2 — khi dong cua so RViz2 se tu dong luu map va tat toan bo SLAM sach se
        rviz_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=rviz_node,
                on_exit=[EmitEvent(event=Shutdown(reason='Dong RViz2 -> Tu dong luu map & dung SLAM'))],
            )
        ),
    ])
