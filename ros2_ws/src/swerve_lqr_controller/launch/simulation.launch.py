from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('swerve_lqr_controller')
    params_yaml = PathJoinSubstitution([pkg_share, 'config', 'node_params.yaml'])
    urdf_xacro = PathJoinSubstitution([pkg_share, 'urdf', 'swerve_robot.urdf.xacro'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'swerve_sim.rviz'])

    preset_arg = DeclareLaunchArgument(
        'preset',
        default_value='scurve',
        description='Preset track: scurve | corner90 | slalom | sprint | circuit | figure8',
    )
    run_mode_arg = DeclareLaunchArgument(
        'run_mode',
        default_value='single',
        description='Run mode: single | loop',
    )
    heading_arg = DeclareLaunchArgument(
        'heading_mode',
        default_value='tangent',
        description='Heading mode: tangent | crab | spin',
    )
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=params_yaml,
        description='Path to ROS 2 parameter YAML file (compatible with Web App Export YAML)',
    )
    exit_arg = DeclareLaunchArgument(
        'exit_on_goal',
        default_value='false',
        description='End the whole launch about 1 s after a single run reaches its goal',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Also launch external desktop RViz2 window (3D Web-RViz is built into the Web App by default)',
    )
    use_web_arg = DeclareLaunchArgument(
        'use_web',
        default_value='true',
        description='Launch standalone Swerve LQR Web Mission Control server (http://localhost:8080)',
    )
    web_host_arg = DeclareLaunchArgument(
        'web_host',
        default_value='0.0.0.0',
        description='Bind IPv4 address for the standalone Web App server',
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port',
        default_value='8080',
        description='TCP port for the standalone Web App server',
    )
    open_browser_arg = DeclareLaunchArgument(
        'open_browser',
        default_value='false',
        description='Automatically open the Web App in the default desktop browser on startup',
    )
    start_paused_arg = DeclareLaunchArgument(
        'start_paused',
        default_value='true',
        description='Start in standby (paused) until started from the Web Control Panel',
    )
    wheelbase_arg = DeclareLaunchArgument(
        'wheelbase',
        default_value='0.60',
        description='Robot wheelbase [m] passed to the URDF xacro model',
    )
    trackwidth_arg = DeclareLaunchArgument(
        'trackwidth',
        default_value='0.60',
        description='Robot trackwidth [m] passed to the URDF xacro model',
    )
    wheel_radius_arg = DeclareLaunchArgument(
        'wheel_radius',
        default_value='0.08',
        description='Drive wheel radius [m] passed to the URDF xacro model',
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', urdf_xacro,
            ' wheelbase:=', LaunchConfiguration('wheelbase'),
            ' trackwidth:=', LaunchConfiguration('trackwidth'),
            ' wheel_radius:=', LaunchConfiguration('wheel_radius'),
        ]),
        value_type=str,
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    ctrl_node = Node(
        package='swerve_lqr_controller',
        executable='swerve_lqr_controller_node',
        name='swerve_lqr_controller',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'run_mode': LaunchConfiguration('run_mode'),
                'heading_mode': LaunchConfiguration('heading_mode'),
            },
        ],
    )

    sim_node = Node(
        package='swerve_lqr_controller',
        executable='swerve_sim_node',
        name='swerve_sim_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'preset': LaunchConfiguration('preset'),
                'run_mode': LaunchConfiguration('run_mode'),
                'heading_mode': LaunchConfiguration('heading_mode'),
                'exit_on_goal': LaunchConfiguration('exit_on_goal'),
                'start_paused': LaunchConfiguration('start_paused'),
            },
        ],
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
        condition=IfCondition(LaunchConfiguration('use_web')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # The controller has nothing to drive without the simulated plant, so the launch ends with
    # the sim node (exit_on_goal:=true, a parameter error, or a crash) or when RViz2 is closed.
    end_with_sim = RegisterEventHandler(
        OnProcessExit(
            target_action=sim_node,
            on_exit=[EmitEvent(event=Shutdown(reason='swerve_sim_node exited'))],
        )
    )
    end_with_rviz = RegisterEventHandler(
        OnProcessExit(
            target_action=rviz_node,
            on_exit=[EmitEvent(event=Shutdown(reason='rviz2 closed'))],
        )
    )
    end_with_web = RegisterEventHandler(
        OnProcessExit(
            target_action=web_node,
            on_exit=[EmitEvent(event=Shutdown(reason='swerve_web_node exited'))],
        )
    )

    return LaunchDescription([
        preset_arg,
        run_mode_arg,
        heading_arg,
        params_arg,
        exit_arg,
        use_rviz_arg,
        use_web_arg,
        web_host_arg,
        web_port_arg,
        open_browser_arg,
        start_paused_arg,
        wheelbase_arg,
        trackwidth_arg,
        wheel_radius_arg,
        rsp_node,
        ctrl_node,
        sim_node,
        web_node,
        rviz_node,
        end_with_sim,
        end_with_rviz,
        end_with_web,
    ])
