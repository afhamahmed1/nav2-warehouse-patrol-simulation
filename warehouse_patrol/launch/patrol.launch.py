"""Start the warehouse, the robot, Nav2 and (by default) the patrol."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from warehouse_patrol.route import load_route

# Nav2's default settings are used, apart from these changes.
NAV2_CHANGES = {
    # Milliseconds one part of Nav2 waits for another to answer. The default of 20
    # is too short on a busy laptop, and makes the robot give up on its goal.
    'default_server_timeout': '1000',
    # The robot finds its position by matching laser beams to the map. The forklift is
    # not on the map, so it can look like a wall and throw the position off. These ignore
    # beams that do not fit the map, use more beams, and correct the position more often.
    'laser_model_type': 'likelihood_field_prob',
    'do_beamskip': 'true',
    'max_beams': '180',
    'update_min_d': '0.1',  # metres driven between corrections
    'update_min_a': '0.1',  # radians turned between corrections
}


def finish(event, _context):
    """Stop everything. Raising makes 'ros2 launch' exit with 1, so CI sees the failure."""
    if event.returncode != 0:
        raise RuntimeError('the patrol did not reach every waypoint safely')
    return [Shutdown(reason='patrol finished')]


def generate_launch_description():
    """Build the list of things to start."""
    here = Path(get_package_share_directory('warehouse_patrol'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    robot = Path(get_package_share_directory('nav2_minimal_tb3_sim'))

    route_file = here / 'config' / 'route.yaml'
    start = load_route(route_file).start
    world = str(here / 'worlds' / 'warehouse.sdf')
    gui = LaunchConfiguration('gui')

    # The simulator and its window are separate programs. Starting both with one command
    # sometimes leaves the simulator waiting for the window forever.
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', world], output='screen'
    )
    gazebo_window = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '--gui-config', str(here / 'config' / 'gazebo.config')],
        output='screen',
        condition=IfCondition(gui),
    )

    spawn_robot = IncludeLaunchDescription(
        str(robot / 'launch' / 'spawn_tb3.launch.py'),
        launch_arguments={
            'x_pose': str(start.x),
            'y_pose': str(start.y),
            'yaw': str(start.yaw),
        }.items(),
    )
    robot_description = (robot / 'urdf' / 'turtlebot3_waffle.urdf').read_text()
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
    )

    navigation = IncludeLaunchDescription(
        str(nav2 / 'launch' / 'bringup_launch.py'),
        launch_arguments={
            'map': str(here / 'maps' / 'warehouse.yaml'),
            'params_file': RewrittenYaml(
                source_file=str(nav2 / 'params' / 'nav2_params.yaml'),
                param_rewrites=NAV2_CHANGES,
                convert_types=True,
            ),
            'use_sim_time': 'true',
            'log_level': 'warn',  # use 'info' to see everything Nav2 is doing
        }.items(),
    )
    rviz = IncludeLaunchDescription(
        str(nav2 / 'launch' / 'rviz_launch.py'),
        launch_arguments={
            'use_sim_time': 'true',
            'rviz_config': str(here / 'config' / 'patrol.rviz'),
        }.items(),
        condition=IfCondition(gui),
    )

    # Without this the forklift and the worker stand still.
    traffic = Node(
        package='warehouse_patrol',
        executable='traffic',
        arguments=[str(here / 'config' / 'layout.yaml')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('traffic')),
    )
    accidents = Node(
        package='warehouse_patrol',
        executable='accidents',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
        }],
        condition=IfCondition(LaunchConfiguration('accidents')),
    )

    # A test: picks the robot up and puts it down somewhere else every 60 seconds.
    kidnap = Node(
        package='warehouse_patrol',
        executable='kidnap',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('kidnap')),
    )

    patrol = Node(
        package='warehouse_patrol',
        executable='patrol',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'route': str(route_file),
            'laps': ParameterValue(LaunchConfiguration('laps'), value_type=int),
            'results': LaunchConfiguration('results'),
        }],
        condition=IfCondition(LaunchConfiguration('patrol')),
    )
    stop_when_done = RegisterEventHandler(
        OnProcessExit(target_action=patrol, on_exit=finish)
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo and RViz'),
        DeclareLaunchArgument('patrol', default_value='true', description='Start patrolling'),
        DeclareLaunchArgument(
            'traffic', default_value='true', description='Move the forklift and the worker'
        ),
        DeclareLaunchArgument(
            'accidents', default_value='true', description='Let things go wrong on the way'
        ),
        DeclareLaunchArgument(
            'seed', default_value='0', description='Repeat the same accidents (0 for new ones)'
        ),
        DeclareLaunchArgument(
            'kidnap', default_value='false', description='Keep moving the robot, as a test'
        ),
        DeclareLaunchArgument('laps', default_value='1', description='Laps of the route'),
        DeclareLaunchArgument(
            'results', default_value='results/patrol.csv', description='Where to save results'
        ),
        # Nav2 can be slow to stop. The results are already saved by then, so don't wait long.
        SetLaunchConfiguration('sigterm_timeout', '3'),
        SetLaunchConfiguration('sigkill_timeout', '2'),
        gazebo,
        gazebo_window,
        spawn_robot,
        robot_state_publisher,
        navigation,
        rviz,
        traffic,
        accidents,
        kidnap,
        patrol,
        stop_when_done,
    ])
