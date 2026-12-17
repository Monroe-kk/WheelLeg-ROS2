import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # 获取默认路径
    robot_name_in_model = "Wheelleg_1"
    urdf_tutorial_path = get_package_share_directory('wheelleg_1')  # 获取功能包的share路径
    # print(urdf_tutorial_path)
    default_xacro_path = urdf_tutorial_path + '/description/robot_ros2control.urdf.xacro'
    default_world_path = urdf_tutorial_path + '/worlds/world_empty.world'
    # 为 Launch 声明参数
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(default_xacro_path),
        description='加载的模型文件路径')
    # 获取文件内容生成新的参数
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            ['xacro ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)
  	
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    # joint_state_publisher_node = launch_ros.actions.Node(
    #     package="joint_state_publisher",
    #     executable="joint_state_publisher",
    #     name="joint_state_publisher",
    # )


    # 通过 IncludeLaunchDescription 包含另外一个 launch 文件
    launch_gazebo = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource([get_package_share_directory(
            'gazebo_ros'), '/launch', '/gazebo.launch.py']),
      	# 传递参数
        launch_arguments=[('world', default_world_path),('verbose','true')] # 详细输出日志
    )

    # 请求 Gazebo 加载机器人
    spawn_entity_node = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', '/robot_description',
                   '-entity', robot_name_in_model, ])
    
    # 打开rviz2
    cmd_rviz2 = launch.actions.ExecuteProcess(
        cmd=['rviz2'], #命令，用逗号隔开
        # additional_env={'EXAMPLE_PATH': path}, #可以添加临时的环境变量
        output='screen'
    )

    
    # 加载并激活 WheellegRobot_joint_state_broadcaster 控制器
    load_joint_state_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'WheellegRobot_joint_state_broadcaster'],
        output='screen'
    )

    # 加载并激活 WheellegRobot_effort_controller 控制器
    load_effort_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active','WheellegRobot_effort_controller'], 
        output='screen')

    # 加载并激活 WheellegRobot_position_controller 控制器
    load_position_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active','WheellegRobot_position_controller'], 
        output='screen')


    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        robot_state_publisher_node,
        # joint_state_publisher_node,
        launch_gazebo,
        spawn_entity_node,
        # # 事件动作，当加载机器人事件(launch_gazebo)结束后执行load_joint_state_controller   
        # launch.actions.RegisterEventHandler(
        #     event_handler=launch.event_handlers.OnProcessExit(
        #         target_action=launch_gazebo,
        #         on_exit=[spawn_entity_node],)
        #     ),
        # 事件动作，当加载机器人事件(spawn_entity_node)结束后执行load_joint_state_controller   
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=spawn_entity_node,
                on_exit=[load_joint_state_controller],)
            ),
        # 激活力矩控制器
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=load_joint_state_controller,
                on_exit=[load_effort_controller],)
            ),
        # 激活位置控制器
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=load_effort_controller,
                on_exit=[load_position_controller],)
            ),
        # 打开rviz
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=load_position_controller,
                on_exit=[cmd_rviz2],)
            ),
    ])
