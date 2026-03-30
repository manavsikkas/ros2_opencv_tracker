import os
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    AppendEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch_dir = os.path.join(tb3_gazebo_dir, 'launch')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    gui = LaunchConfiguration('gui', default='true')

    tracker_dir = get_package_share_directory('ros2_opencv_tracker')
    world = os.path.join(tracker_dir, 'worlds', 'coloredPillars.sdf')

    # Gazebo model path
    set_gz_models = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(tb3_gazebo_dir, 'models'),
    )

    # Gazebo server (physics only)
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r -s -v1 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # Gazebo GUI (optional)
    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-g -v1'}.items(),
        condition=IfCondition(gui),
    )

    # Robot state publisher
    robot_state_pub = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # Spawn TurtleBot3
    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={'x_pose': '-2.0', 'y_pose': '-0.5'}.items(),
    )

    # SLAM Toolbox
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'slam_launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # Nav2 (custom params: collision_monitor outputs to /cmd_vel_unstamped)
    explorer_dir = get_package_share_directory('ros2_slam_explorer')
    nav2_params = os.path.join(explorer_dir, 'config', 'nav2_params.yaml')

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
        }.items(),
    )

    # Twist relay: /cmd_vel_unstamped (Twist) -> /cmd_vel (TwistStamped) for Gazebo
    twist_relay = Node(
        package='ros2_slam_explorer',
        executable='twist_relay',
        name='twist_relay',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # Frontier Explorer
    explorer_node = Node(
        package='ros2_slam_explorer',
        executable='frontier_explorer',
        name='frontier_explorer',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'min_frontier_size': 5,
            'exploration_timeout': 300.0,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='false',
                             description='Set to true to show Gazebo GUI'),
        set_gz_models,
        gz_server,
        gz_client,
        spawn_tb3,
        robot_state_pub,
        slam_launch,
        nav2_launch,
        twist_relay,
        rviz_node,
        explorer_node,
        Node(
            package='ros2_opencv_tracker',
            executable='pillar_counter',
            name='pillar_counter',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'colour_topic': '/camera/image_raw',
                'depth_topic': '/intel_realsense_r200_depth/depth/image_raw',
                'min_area': 300,
                'unique_distance': 1.0,
            }],
        ),
    ])
