import os

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    robot_name_in_model = "Wheelleg_1"
    pkg_share = get_package_share_directory('wheelleg_1')

    default_xacro_path = os.path.join(pkg_share, 'description', 'robot.urdf.xacro')
    default_world_path = os.path.join(pkg_share, 'worlds', 'aruco_2.world')

    declare_model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_xacro_path,
        description='机器人 xacro/urdf 模型文件路径'
    )

    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str
    )

    # ---------------- ROS2 节点（统一用仿真时间） ----------------
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True}
        ]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': True}]
    )

    # ---------------- Gazebo（只起 gzserver） ----------------
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'), '/launch/gazebo.launch.py']
        ),
        launch_arguments={
            'world': default_world_path,
            'verbose': 'true',
            'gui': 'false'
        }.items()
    )

    # ---------------- 在 Gazebo 中生成机器人 ----------------
    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', '/robot_description',
            '-entity', robot_name_in_model,
            # 先抬高一点，避免刚开始卡进地面
            '-x', '0.0', '-y', '0.0', '-z', '0.25',
            # 姿态，如果还是仰着/侧着，可以改 R/P/Y（单位：弧度）
              '-R','0.0','-P','1.5708','-Y','0.0',
        ],
        output='screen'
    )

    # 单独起一个干净的 gzclient
    gzclient_process = ExecuteProcess(
        cmd=['gzclient', '--verbose'],
        output='screen'
    )

    # RViz 在 spawn 完成之后再起
    rviz2_process = ExecuteProcess(
        cmd=['rviz2'],
        output='screen'
    )

    rviz_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity_node,
            on_exit=[rviz2_process]
        )
    )

    return LaunchDescription([
        declare_model_arg,
        robot_state_publisher_node,
        joint_state_publisher_node,
        gazebo_launch,
        spawn_entity_node,
        gzclient_process,
        rviz_after_spawn,
    ])
