"""
Baxter MoveIt 2 bringup.

Uses baxter_ros2_control by default (assumes the baxter-zenoh bridge container
is running when use_mock_hardware:=false). Pass use_ros2_control:=false to use
baxter_interface joint_trajectory_action_server instead.

Usage:
  ros2 launch baxter_moveit_config baxter.launch.py
  ros2 launch baxter_moveit_config baxter.launch.py use_mock_hardware:=true
  ros2 launch baxter_moveit_config baxter.launch.py use_ros2_control:=false use_rviz:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def _launch_setup(context, *args, **kwargs):
    use_ros2_control = LaunchConfiguration('use_ros2_control').perform(context).lower() == 'true'
    use_mock_hardware = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    joint_states_topic = '/joint_states' if use_mock_hardware else '/moveit/joint_states'

    moveit_config = (
        MoveItConfigsBuilder('baxter', package_name='baxter_moveit_config')
        .robot_description(mappings={'use_mock_hardware': 'true' if use_mock_hardware else 'false'})
        .to_moveit_configs()
    )
    launch_package_path = moveit_config.package_path

    actions = [
        # world -> base static transform
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / 'launch/static_virtual_joint_tfs.launch.py')
            )
        ),
        # Connect the bridge's reference/* TF tree to the main tree.
        # Baxter publishes a "reference" (commanded) state as a separate TF tree
        # rooted at reference/base. It's at the same physical location as base,
        # so a zero-offset static transform is correct. Without this, move_group's
        # planning_scene_monitor floods the log with transform warnings.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base', '--child-frame-id', 'reference/base',
            ],
        ),
        # Publish /robot_description; on real hardware the baxter-zenoh bridge owns /tf with
        # Baxter's clock, so keep this RSP off /tf to avoid 2026-vs-2013 TF_OLD_DATA conflicts.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[moveit_config.robot_description],
            remappings=(
                [('/joint_states', joint_states_topic)]
                if use_mock_hardware
                else [
                    ('/joint_states', joint_states_topic),
                    ('/tf', 'baxter_rsp/tf'),
                    ('/tf_static', 'baxter_rsp/tf_static'),
                ]
            ),
        ),
    ]

    if not use_mock_hardware:
        # Baxter's ROS 1 bridge stamps /robot/joint_states with the robot's 2013 clock;
        # joint_state_publisher restamps those measurements on the host clock for MoveIt.
        actions.append(
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='moveit_joint_state_restamper',
                parameters=[{'source_list': ['/robot/joint_states'], 'rate': 100}],
                remappings=[('joint_states', '/moveit/joint_states')],
                output='screen',
            )
        )

    if use_ros2_control:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('baxter_ros2_control'),
                        'launch',
                        'baxter_control.launch.py',
                    ])
                ),
                launch_arguments={
                    'use_mock_hardware': 'true' if use_mock_hardware else 'false',
                    'launch_rsp': 'false',
                }.items(),
            )
        )

    move_group_params = moveit_config.to_dict()
    if not use_ros2_control:
        move_group_params['moveit_simple_controller_manager'] = {
            'controller_names': ['left_arm', 'right_arm'],
            'left_arm': {
                'type': 'FollowJointTrajectory',
                'action_ns': 'follow_joint_trajectory',
                'default': True,
                'joints': [f'left_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')],
            },
            'right_arm': {
                'type': 'FollowJointTrajectory',
                'action_ns': 'follow_joint_trajectory',
                'default': True,
                'joints': [f'right_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')],
            },
        }

    actions.extend([
        Node(
            name='move_group',
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            remappings=[('/joint_states', joint_states_topic)],
            parameters=[
                move_group_params,
                {
                    'publish_robot_description_semantic': True,
                    'allow_trajectory_execution': True,
                    'publish_planning_scene': True,
                    'publish_geometry_updates': True,
                    'publish_state_updates': True,
                    'publish_transforms_updates': True,
                    'monitor_dynamics': False,
                    'moveit_manage_controllers': False,
                    'trajectory_execution.allowed_execution_duration_scaling': 3.0,
                    'trajectory_execution.allowed_goal_duration_margin': 5.0,
                    'trajectory_execution.allowed_start_tolerance': 0.1,
                },
            ],
        ),
        # RViz with MoveIt plugin
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / 'launch/moveit_rviz.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='true',
            description='Launch baxter_ros2_control instead of using joint_trajectory_action_server',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock_components/GenericSystem instead of Baxter bridge topics',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
