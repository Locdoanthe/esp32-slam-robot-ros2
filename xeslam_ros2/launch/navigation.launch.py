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
    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    default_map = os.path.join(pkg_dir, 'maps', 'my_map.yaml')
    odom_tf_script = os.path.join(pkg_dir, 'scripts', 'odom_to_tf.py')
    nav2_share = get_package_share_directory('nav2_bringup')
    nav2_rviz_cfg = os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    map_yaml = LaunchConfiguration('map')
    use_ekf = LaunchConfiguration('use_ekf')
    start_agent = LaunchConfiguration('start_agent')
    start_rviz = LaunchConfiguration('start_rviz')
    agent_port = LaunchConfiguration('agent_port')

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'false',
            'params_file': nav2_params,
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', nav2_rviz_cfg],
        output='screen',
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Duong dan file ban do .yaml da tu dong luu'),
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='True de dung robot_localization EKF (khi da cam IMU)'),
        DeclareLaunchArgument('start_agent', default_value='true',
                              description='Tu dong bat micro_ros_agent UDP'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              description='Tu dong mo RViz2'),
        DeclareLaunchArgument('agent_port', default_value='8888',
                              description='Cong UDP cua micro-ROS Agent'),

        # 1. micro-ROS Agent
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['udp4', '--port', agent_port],
            output='screen',
            condition=IfCondition(start_agent),
        ),

        # 2. Robot State Publisher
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

        # 3a. Phat TF odom -> base_footprint + joint_states truc tiep tu /odom
        ExecuteProcess(
            cmd=['python3', odom_tf_script],
            output='screen',
            condition=UnlessCondition(use_ekf),
        ),

        # 3b. Hoac dung EKF (robot_localization)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_file],
            condition=IfCondition(use_ekf),
        ),

        # 4. Nav2 (map_server + AMCL + planner + controller + behavior_server)
        nav2_bringup,

        # 5. RViz2 — khi dong cua so RViz2 se tu dong tat toan bo Nav2 & micro_ros_agent sach se
        rviz_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=rviz_node,
                on_exit=[EmitEvent(event=Shutdown(reason='Dong RViz2 -> Dung Navigation'))],
            )
        ),
    ])
