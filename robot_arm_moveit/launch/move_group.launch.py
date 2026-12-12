import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():

    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    description_pkg = get_package_share_directory('robot_arm_description')
    control_pkg     = get_package_share_directory('robot_arm_control')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use sim time — false for mock hardware'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz with MoveIt MotionPlanning plugin'
    )

    # ============================================================
    # ROBOT DESCRIPTION
    # ============================================================
    xacro_file = os.path.join(description_pkg, 'urdf', 'robot_arm.urdf.xacro')

    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_sim:=true',
            ' use_gazebo:=false',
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
    # FIX: now loads ompl_planning.yaml (exists in config/)
    #      instead of inline dict that was missing per-group
    #      planner configs (RRTConnect, RRT, RRTstar etc)
    # The loaded yaml goes under 'ompl' namespace so move_group
    # can find per-group planner configs like arm.RRTConnect
    # ============================================================
    ompl_planning_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'ompl_planning.yaml')
    )

    planning_pipeline_config = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': ompl_planning_yaml,   # full ompl config incl. per-group planners
    }

    # ============================================================
    # MOVEIT CONTROLLERS
    # FIX: now correctly has moveit_controller_manager key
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
    # CONTROLLER MANAGER — mock hardware
    # ============================================================
    controllers_yaml = os.path.join(control_pkg, 'config', 'controllers.yaml')

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[
            robot_description,
            controllers_yaml,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    # ============================================================
    # JOINT STATE BROADCASTER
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
        period=2.0,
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
    # MOVE GROUP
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
            planning_pipeline_config,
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
    # RVIZ — delayed 5s, includes moveit_controllers for execution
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
            moveit_controllers,             # ← needed for Plan & Execute in RViz
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    rviz_delayed = TimerAction(period=5.0, actions=[rviz])

    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,

        robot_state_publisher,
        controller_manager,
        move_group,

        joint_state_broadcaster_delayed,
        arm_controller_event,

        rviz_delayed,
    ])