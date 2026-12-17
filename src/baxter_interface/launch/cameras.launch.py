"""Launch Baxter wrist camera processing (``baxter_interface cameras``)."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_cfg = PathJoinSubstitution(
        [get_package_share_directory('baxter_interface'), 'config', 'cameras.yaml']
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_cfg,
            description='Path to wrist camera correction YAML',
        ),
        DeclareLaunchArgument(
            'enabled',
            default_value='true',
            description='Enable color/gamma/vignetting processing (false = passthrough)',
        ),
        DeclareLaunchArgument(
            'jpeg_quality',
            default_value='90',
            description='JPEG compression quality (1-100)',
        ),
        Node(
            package='baxter_interface',
            executable='cameras',
            name='cameras',
            output='screen',
            parameters=[{
                'config_file': ParameterValue(LaunchConfiguration('config_file'), value_type=str),
                'enabled': ParameterValue(LaunchConfiguration('enabled'), value_type=bool),
                'jpeg_quality': ParameterValue(LaunchConfiguration('jpeg_quality'), value_type=int),
            }],
        ),
    ])
