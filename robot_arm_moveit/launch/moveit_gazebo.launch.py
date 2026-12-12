import os
import yaml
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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():

    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    gazebo_pkg      = get_package_share_directory('robot_arm_gazebo')
    description_pkg = get_package_share_directory('robot_arm_description')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation time'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz with MoveIt MotionPlanning plugin'
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(gazebo_pkg, 'worlds', 'robot_arm.world.sdf'),
        description='Gazebo world SDF file'
    )

    # ============================================================
    # ROBOT DESCRIPTION — use_gazebo:=true for GazeboSimSystem
    # ============================================================
    xacro_file = os.path.join(description_pkg, 'urdf', 'robot_arm.urdf.xacro')

    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_sim:=true',
            ' use_gazebo:=true',
        ]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}

    # ============================================================
    # SRDF
    # ============================================================
    srdf_file = os.path.join(moveit_pkg, 'config', 'robot_arm.srdf')
    with open(srdf_file, 'r') as f:
        robot_description_semantic_content = f.read()
    robot_description_semantic = {
        'robot_description_semantic': robot_description_semantic_content
    }

    # ============================================================
    # KINEMATICS
    # ============================================================
    robot_description_kinematics = {
        'robot_description_kinematics': {
            'arm': {
                'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
                'kinematics_solver_search_resolution': 0.005,
                'kinematics_solver_timeout': 0.1,
                'kinematics_solver_attempts': 3,
            }
        }
    }

    # ============================================================
    # JOINT LIMITS
    # ============================================================
    joint_limits_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'joint_limits.yaml')
    )
    robot_description_planning = {
        'robot_description_planning': joint_limits_yaml
    }

    # ============================================================
    # PLANNING PIPELINE — OMPL
    # FIX: was missing in moveit_gazebo → move_group crashed →
    #      no get_planning_scene service → "Requesting initial
    #      scene failed" in RViz MotionPlanning plugin
    # ============================================================
    planning_pipeline_config = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': [
                'ompl_interface/OMPLPlanner',
            ],
            'request_adapters': [
                'default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision',
            ],
            'response_adapters': [
                'default_planning_response_adapters/AddTimeOptimalParameterization',
                'default_planning_response_adapters/ValidateSolution',
                'default_planning_response_adapters/DisplayMotionPath',
            ],
            'start_state_max_bounds_error': 0.1,
        },
    }

    # ============================================================
    # MOVEIT CONTROLLERS
    # ============================================================
    moveit_controllers = load_yaml(
        os.path.join(moveit_pkg, 'config', 'moveit_controllers.yaml')
    )

    # ============================================================
    # ROBOT STATE PUBLISHER
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    # ============================================================
    # GAZEBO — gz_ros2_control plugin IS the controller manager
    # ============================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={
            'gz_args': ['-r -v 4 ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ============================================================
    # SPAWN ROBOT
    # ============================================================
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot_arm',
        output='screen',
        arguments=[
            '-name',  'robot_arm',
            '-topic', '/robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.440',
        ],
    )

    # ============================================================
    # CLOCK BRIDGE
    # ============================================================
    gz_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    # ============================================================
    # CONTROLLER SPAWNERS — Gazebo plugin IS the CM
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
    # MOVE GROUP — with planning pipeline (same as move_group.launch)
    # ============================================================
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipeline_config,       # ← ADDED: was missing
            moveit_controllers,
            {
                'use_sim_time':                       LaunchConfiguration('use_sim_time'),
                'publish_robot_description_semantic': True,
                'allow_trajectory_execution':         True,
                'publish_planning_scene':             True,
                'publish_geometry_updates':           True,
                'publish_state_updates':              True,
                'publish_transforms_updates':         True,
                'monitor_dynamics':                   False,
            },
        ],
    )

    # ============================================================
    # RVIZ — delayed 10s for Gazebo + controllers + move_group
    # ============================================================
    rviz_config = os.path.join(moveit_pkg, 'config', 'moveit.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            moveit_controllers,             # ← ADDED: for Plan & Execute
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    rviz_delayed = TimerAction(period=5.0, actions=[rviz])

    # ============================================================
    # LAUNCH DESCRIPTION
    # Order:
    #   0s   — RSP, Gazebo, clock bridge, move_group
    #   0s+  — spawn robot
    #   5s   — joint_state_broadcaster
    #   5s+  — arm_controller (after broadcaster)
    #   10s  — RViz (after move_group + controllers fully ready)
    # ============================================================
    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,
        world_arg,

        robot_state_publisher,
        gazebo,
        spawn_robot,
        gz_ros_bridge,
        move_group,

        joint_state_broadcaster_delayed,
        arm_controller_event,

        rviz_delayed,
    ])