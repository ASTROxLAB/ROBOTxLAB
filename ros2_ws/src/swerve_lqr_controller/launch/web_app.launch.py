from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    host_arg = DeclareLaunchArgument(
        'web_host',
        default_value='0.0.0.0',
        description='Bind IPv4 address for the Swerve LQR Web Mission Control server',
    )
    port_arg = DeclareLaunchArgument(
        'web_port',
        default_value='8080',
        description='TCP port for the Swerve LQR Web Mission Control server',
    )
    open_browser_arg = DeclareLaunchArgument(
        'open_browser',
        default_value='false',
        description='Automatically open http://localhost:<web_port> in the default browser',
    )

    web_node = Node(
        package='swerve_lqr_controller',
        executable='swerve_web_node',
        name='swerve_web_node',
        output='screen',
        parameters=[{
            'host': LaunchConfiguration('web_host'),
            'port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
            'open_browser': ParameterValue(LaunchConfiguration('open_browser'), value_type=bool),
        }],
    )

    return LaunchDescription([
        host_arg,
        port_arg,
        open_browser_arg,
        web_node,
    ])
