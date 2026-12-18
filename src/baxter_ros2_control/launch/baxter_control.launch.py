# Copyright 2026 Andnet DeBoer
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Launch ros2_control controller_manager and Baxter trajectory controllers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    use_mock = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    launch_rsp = LaunchConfiguration('launch_rsp').perform(context).lower() == 'true'

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([
            FindPackageShare('baxter_description'), 'urdf', 'baxter.urdf.xacro'
        ]),
        ' use_mock_hardware:=',
        'true' if use_mock else 'false',
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }
    controllers_yaml = PathJoinSubstitution([
        FindPackageShare('baxter_ros2_control'), 'config', 'ros2_controllers.yaml'
    ])

    actions = []
    if launch_rsp:
        # On real hardware the baxter-zenoh bridge owns /tf with Baxter's clock; keep this
        # RSP off /tf so it publishes /robot_description without causing TF_OLD_DATA.
        rsp_remappings = (
            []
            if use_mock
            else [('/tf', 'baxter_rsp/tf'), ('/tf_static', 'baxter_rsp/tf_static')]
        )
        actions.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[robot_description],
                remappings=rsp_remappings,
                output='screen',
            )
        )

    actions.append(
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers_yaml],
            remappings=[('/controller_manager/robot_description', '/robot_description')],
            output='screen',
        )
    )
    actions.extend(
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
        )
        for name in (
            'joint_state_broadcaster',
            'left_arm_controller',
            'right_arm_controller',
        )
    )
    return actions


def generate_launch_description():
    """Generate launch description for baxter_ros2_control."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock_components/GenericSystem instead of Baxter bridge topics',
        ),
        DeclareLaunchArgument(
            'launch_rsp',
            default_value='true',
            description='Launch robot_state_publisher to provide /robot_description',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
