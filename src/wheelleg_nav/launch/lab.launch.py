import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share


def setup(context):
    root = Path(LaunchConfiguration('root').perform(context)).resolve()
    mode = LaunchConfiguration('mode').perform(context)
    config = Path(share('wheelleg_nav'))/'config'
    sim = {'use_sim_time': True}
    platform=mode=='trial' and bool(os.getenv('APRON_TEST'))
    height='.351' if platform else '.001'
    actions = [
        Node(package="wheelleg_nav", executable="scan.py", parameters=[sim]),
        # spawn_entity re-serializes non-ASCII plugin paths as XML references.
        # Resolve short filenames directly in this run, independent of the clone path.
        ExecuteProcess(cwd=str(root), sigterm_timeout="12", cmd=["gzserver", '--lockstep', '--seed', '1317','--verbose', '-s', 'libgazebo_ros_init.so',
                            '-s', 'libgazebo_ros_factory.so', str(root/'deck.world')]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim, {'robot_description': (root/'display.urdf').read_text()}]),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-file', str(root/'survey.sdf'), '-entity', 'survey', '-z', height,'-P','0.018','-x','5.65' if os.getenv('SOLO') else '8.60' if platform else '4.51' if mode=='trial' else '0','-y',os.getenv('RR_Y','0'),'-Y',os.getenv('RR_YAW','0')])]
    spawn_survey=actions[-1]
    if mode!='trial':
        actions.append(Node(package='wheelleg_nav',executable='stereo.py',parameters=[sim]))
    if mode == 'map':
        actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                            name='slam_toolbox', parameters=[str(config/'slam.yaml'), sim]))
    elif mode in ('nav','trial'):
        partner=Node(package="gazebo_ros",executable="spawn_entity.py",
                            arguments=["-file",str(root/"peer.sdf"),"-entity","peer","-x","9.61" if platform else "5.52" if mode=="trial" else "4.99","-Y","0","-z",height,"-P","-0.018"])
        if not os.getenv('SOLO'):actions.insert(0,RegisterEventHandler(OnProcessExit(target_action=spawn_survey,on_exit=[partner])))
        if mode=="trial":
            if LaunchConfiguration("gui").perform(context)=="true":actions.append(ExecuteProcess(cmd=["gzclient"]))
            return actions
        # Explicit servers permit service-based lifecycle bringup on mixed Humble installs.
        servers = [
            ('map_server', 'map_server'), ('amcl', 'amcl'),
            ('controller', 'controller_server'), ('planner', 'planner_server'),
            ('smoother', 'smoother_server'), ('behaviors', 'behavior_server'),
            ('bt_navigator', 'bt_navigator'), ('waypoint_follower', 'waypoint_follower'),
            ('velocity_smoother', 'velocity_smoother')]
        for package, name in servers:
            params = [str(config/'nav2.yaml'), sim]
            remaps = []
            if name == 'map_server':
                params.append({'yaml_filename': str(root/'deck.yaml')})
            if name in ('controller_server','velocity_smoother'):
                remaps.append(('cmd_vel','cmd_vel_nav'))
            if name == 'velocity_smoother':
                remaps.append(('cmd_vel_smoothed','cmd_vel'))
            actions.append(Node(package='nav2_'+package, executable=name, name=name,
                                parameters=params, remappings=remaps))
    else:
        raise ValueError(mode)
    if LaunchConfiguration('gui').perform(context)=='true':
        actions.append(ExecuteProcess(cmd=['gzclient']))
    if LaunchConfiguration('rviz').perform(context)=='true':
        actions.append(Node(package='rviz2',executable='rviz2',parameters=[sim],
                            arguments=['-d',share('nav2_bringup')+'/rviz/nav2_default_view.rviz']))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('root'), DeclareLaunchArgument('mode'),
                              DeclareLaunchArgument('gui', default_value='false'), DeclareLaunchArgument('rviz', default_value='false'), OpaqueFunction(function=setup)])
