import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package_dir = get_package_share_directory('nav2_variant12')
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    params = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    world = os.path.join(package_dir, 'worlds', 'digits.wbt')
    webots = WebotsLauncher(world=world, mode=LaunchConfiguration('mode'), ros2_supervisor=False)

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{
            'robot_description': '<robot name=""><link name="base_link"/></robot>',
            'use_sim_time': use_sim_time,
        }],
    )
    footprint = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor', respawn=True,
        parameters=[{
            'robot_description': os.path.join(package_dir, 'urdf', 'ground_truth_supervisor.urdf'),
            'use_sim_time': use_sim_time,
        }],
    )
    robot = WebotsController(
        robot_name='TurtleBot3Burger', respawn=True,
        parameters=[{
            'robot_description': os.path.join(turtlebot_dir, 'resource', 'turtlebot_webots.urdf'),
            'use_sim_time': use_sim_time, 'set_robot_state_publisher': True,
        }, os.path.join(turtlebot_dir, 'resource', 'ros2control.yml')],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel'),
                    ('/diffdrive_controller/odom', '/odom')],
    )
    timeout = ['--controller-manager-timeout', '50']
    controllers = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['diffdrive_controller',
                        '--controller-ros-args=-p diffdrive_controller:wheel_separation_multiplier:=1.1'] + timeout),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster'] + timeout),
    ]
    waiting = WaitForControllerConnection(target_driver=robot, nodes_to_start=controllers)

    map_file = os.path.join(package_dir, 'maps', 'digits.yaml')
    tree_file = os.path.join(package_dir, 'behavior_trees',
                             'navigate_through_poses_w_replanning_and_recovery.xml')

    def nav_node(package, executable, name=None, **extra):
        return Node(package=package, executable=executable, name=name or executable,
                    output='screen', parameters=[params, {'use_sim_time': use_sim_time, **extra}],
                    remappings=[('cmd_vel_nav', 'cmd_vel')])

    def manager(group, names):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                    name=f'lifecycle_manager_{group}', output='screen',
                    parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'node_names': names}])

    def start_navigation(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='diffdrive_controller failed to activate'))]
        return [
            nav_node('nav2_map_server', 'map_server', yaml_filename=map_file),
            nav_node('nav2_amcl', 'amcl'),
            nav_node('nav2_controller', 'controller_server'),
            nav_node('nav2_planner', 'planner_server'),
            nav_node('nav2_behaviors', 'behavior_server'),
            nav_node('nav2_bt_navigator', 'bt_navigator', default_nav_through_poses_bt_xml=tree_file),
            manager('localization', ['map_server', 'amcl']),
            manager('navigation', ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']),
        ]

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'config.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='realtime'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        webots, state_publisher, footprint, supervisor, robot, waiting,
        rviz,
        RegisterEventHandler(OnProcessExit(target_action=controllers[0], on_exit=start_navigation)),
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
    ])
