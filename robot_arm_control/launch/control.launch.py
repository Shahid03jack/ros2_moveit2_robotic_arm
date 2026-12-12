import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # PACKAGE PATHS
    # ============================================================
    description_pkg = get_package_share_directory('robot_arm_description')
    control_pkg     = get_package_share_directory('robot_arm_control')

    # ============================================================
    # LAUNCH ARGUMENTS
    # ============================================================
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )

    use_sim_arg = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Use mock hardware if true, real hardware if false'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz if true'
    )

    # ============================================================
    # ROBOT DESCRIPTION — xacro → URDF
    # ============================================================
    xacro_file = os.path.join(
        description_pkg, 'urdf', 'robot_arm.urdf.xacro'
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_sim:=',    LaunchConfiguration('use_sim'),
            ' use_gazebo:=', 'false',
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
    # CONTROLLER MANAGER
    # Loads ros2_control hardware interface + spawns controllers
    # ============================================================
    controllers_yaml = os.path.join(
        control_pkg, 'config', 'controllers.yaml'
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[
            robot_description_param,
            controllers_yaml,
        ],
    )

    # ============================================================
    # JOINT STATE BROADCASTER SPAWNER
    # Must be spawned first — publishes /joint_states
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

    # ============================================================
    # ARM CONTROLLER SPAWNER
    # Spawned after joint_state_broadcaster is active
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

    # Delay arm_controller until joint_state_broadcaster is up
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
    # ============================================================
    return LaunchDescription([
        # Args
        use_sim_time_arg,
        use_sim_arg,
        use_rviz_arg,

        # Nodes
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        arm_controller_event,
        rviz,
    ])