import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue          # ← FIX 1
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    gazebo_pkg      = get_package_share_directory('robot_arm_gazebo')
    description_pkg = get_package_share_directory('robot_arm_description')

    # ============================================================
    # LAUNCH ARGUMENTS
    # ============================================================
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation time'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz alongside Gazebo'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(gazebo_pkg, 'worlds', 'robot_arm.world.sdf'),
        description='Path to Gazebo world SDF file'
    )

    x_arg = DeclareLaunchArgument('x', default_value='0.0',   description='Spawn X position')
    y_arg = DeclareLaunchArgument('y', default_value='0.0',   description='Spawn Y position')
    z_arg = DeclareLaunchArgument('z', default_value='0.440', description='Spawn Z position')

    # ============================================================
    # ROBOT DESCRIPTION — xacro → URDF
    # ============================================================
    xacro_file = os.path.join(
        description_pkg, 'urdf', 'robot_arm.urdf.xacro'
    )

    robot_description = ParameterValue(                               # ← FIX 2
        Command([
            'xacro ', xacro_file,
            ' use_sim:=true',
            ' use_gazebo:=true',
        ]),
        value_type=str
    )

    robot_description_param = {
        'robot_description': robot_description,
        'use_sim_time':      LaunchConfiguration('use_sim_time'),
    }

    # ============================================================
    # ROBOT STATE PUBLISHER
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description_param],
    )

    # ============================================================
    # GAZEBO HARMONIC
    # gz_ros2_control plugin inside URDF acts as controller_manager
    # NO standalone ros2_control_node needed                        ← FIX 3
    # ============================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={
            'gz_args': [
                '-r ',
                '-v 4 ',
                LaunchConfiguration('world'),
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ============================================================
    # SPAWN ROBOT INTO GAZEBO
    # ============================================================
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot_arm',
        output='screen',
        arguments=[
            '-name',  'robot_arm',
            '-topic', '/robot_description',
            '-x',     LaunchConfiguration('x'),
            '-y',     LaunchConfiguration('y'),
            '-z',     LaunchConfiguration('z'),
        ],
    )

    # ============================================================
    # GZ ↔ ROS BRIDGE — clock only (joint_states via ros2_control)
    # ============================================================
    gz_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # ============================================================
    # JOINT STATE BROADCASTER SPAWNER
    # 5s delay — Gazebo plugin CM needs time to start
    # ============================================================
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    joint_state_broadcaster_delayed = TimerAction(
        period=5.0,
        actions=[joint_state_broadcaster_spawner],
    )

    # ============================================================
    # ARM CONTROLLER SPAWNER
    # ============================================================
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='arm_controller_spawner',
        arguments=[
            'arm_controller',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    arm_controller_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    # ============================================================
    # RVIZ2 (optional)
    # ============================================================
    rviz_config = os.path.join(
        description_pkg, 'rviz', 'display.rviz'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # ============================================================
    # LAUNCH DESCRIPTION
    # Startup order:
    #   1. robot_state_publisher
    #   2. gazebo  (world + gz_ros2_control plugin = CM)
    #   3. spawn_robot
    #   4. gz_ros_bridge (clock)
    #   5. joint_state_broadcaster (5s delay)
    #   6. arm_controller (after broadcaster)
    #   7. rviz
    # ============================================================
    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,
        world_arg,
        x_arg,
        y_arg,
        z_arg,

        robot_state_publisher,
        gazebo,
        spawn_robot,
        gz_ros_bridge,

        joint_state_broadcaster_delayed,
        arm_controller_event,

        rviz,
    ])