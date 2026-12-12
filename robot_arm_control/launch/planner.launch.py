# ============================================================
# planner.launch.py
# robot_arm_control — ROS 2 Jazzy + MoveIt 2
#
# PURPOSE:
#   Launches the complete stack needed to run planner_node.
#   planner_node plans and executes a single target pose using
#   OMPL/RRTConnect via MoveGroupInterface.
#
# STACK STARTED BY THIS FILE:
#   1. robot_state_publisher   — publishes URDF to /robot_description
#   2. controller_manager      — ros2_control mock hardware
#   3. joint_state_broadcaster — publishes /joint_states (delay 3 s)
#   4. arm_controller          — JointTrajectoryController  (delay 5 s)
#   5. move_group              — MoveIt 2 planning server
#   6. rviz2                   — optional, delay 10 s
#   7. planner_node            — single-goal planner        (delay 10 s)
#
# NODE STARTUP SEQUENCE (all delays relative to launch start):
#   0 s  — robot_state_publisher, controller_manager, move_group
#   3 s  — joint_state_broadcaster spawner
#   5 s  — arm_controller spawner
#  10 s  — rviz2  (if use_rviz:=true)
#  10 s  — planner_node
#
# ARGS:
#   use_sim_time  false (mock HW, default) | true (Gazebo)
#   use_rviz      true (default)           | false
#
# USAGE:
#   ros2 launch robot_arm_control planner.launch.py
#   ros2 launch robot_arm_control planner.launch.py use_rviz:=false
#
# LOCATION:
#   src/robot_arm_control/launch/planner.launch.py
# ============================================================

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ============================================================
# HELPER — load_yaml()
# ============================================================
def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


# ============================================================
# OpaqueFunction — setup()
# Reads LaunchConfigurations at runtime and returns all actions.
# ============================================================
def setup(context, *args, **kwargs):

    # ----------------------------------------------------------
    # Package paths
    # ----------------------------------------------------------
    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    description_pkg = get_package_share_directory('robot_arm_description')
    control_pkg     = get_package_share_directory('robot_arm_control')

    use_sim_time_str  = LaunchConfiguration('use_sim_time').perform(context)
    use_rviz_str      = LaunchConfiguration('use_rviz').perform(context)
    use_sim_time_bool = use_sim_time_str.lower() == 'true'

    # ----------------------------------------------------------
    # robot_description — xacro → URDF string
    # ----------------------------------------------------------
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

    # ----------------------------------------------------------
    # robot_description_semantic — SRDF
    # ----------------------------------------------------------
    with open(os.path.join(moveit_pkg, 'config', 'robot_arm.srdf'), 'r') as f:
        srdf_content = f.read()
    robot_description_semantic = {'robot_description_semantic': srdf_content}

    # ----------------------------------------------------------
    # robot_description_kinematics — kinematics.yaml
    # Loaded as dict so the KDL plugin nested keys are preserved.
    # ----------------------------------------------------------
    robot_description_kinematics = {
        'robot_description_kinematics': load_yaml(
            os.path.join(moveit_pkg, 'config', 'kinematics.yaml')
        )
    }

    # ----------------------------------------------------------
    # robot_description_planning — joint_limits.yaml
    # Required by TOTG (TimeOptimalTrajectoryGeneration) to read
    # max_acceleration for each joint.
    # ----------------------------------------------------------
    robot_description_planning = {
        'robot_description_planning': load_yaml(
            os.path.join(moveit_pkg, 'config', 'joint_limits.yaml')
        )
    }

    # ----------------------------------------------------------
    # OMPL planning pipeline
    # ----------------------------------------------------------
    ompl_yaml = load_yaml(os.path.join(moveit_pkg, 'config', 'ompl_planning.yaml'))
    planning_pipeline_config = {
        'planning_pipelines':        ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl':                       ompl_yaml,
    }

    # ----------------------------------------------------------
    # MoveIt controllers
    # ----------------------------------------------------------
    moveit_controllers = load_yaml(
        os.path.join(moveit_pkg, 'config', 'moveit_controllers.yaml')
    )

    # ----------------------------------------------------------
    # controllers.yaml path — passed to controller_manager so it
    # knows the type of each controller before spawners run.
    # ----------------------------------------------------------
    controllers_yaml_path = os.path.join(control_pkg, 'config', 'controllers.yaml')

    # ==========================================================
    # NODE 1 — ROBOT STATE PUBLISHER
    # Publishes URDF on /robot_description and TF frames.
    # ==========================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time_bool},
        ],
    )

    # ==========================================================
    # NODE 2 — CONTROLLER MANAGER (mock hardware)
    # ros2_control_node with PassthroughController or mock system.
    # controllers.yaml registers controller types; spawners
    # configure and activate them.
    # ==========================================================
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[
            robot_description,
            controllers_yaml_path,
            {'use_sim_time': use_sim_time_bool},
        ],
    )

    # ==========================================================
    # NODE 3 — JOINT STATE BROADCASTER SPAWNER (delay 3 s)
    # Must start after controller_manager is fully up.
    # ==========================================================
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    joint_state_broadcaster_delayed = TimerAction(
        period=3.0,
        actions=[joint_state_broadcaster_spawner],
    )

    # ==========================================================
    # NODE 4 — ARM CONTROLLER SPAWNER (delay 5 s)
    # Starts after broadcaster is active so joint_states are
    # already being published when arm_controller comes up.
    # ==========================================================
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='arm_controller_spawner',
        arguments=[
            'arm_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    arm_controller_delayed = TimerAction(
        period=5.0,
        actions=[arm_controller_spawner],
    )

    # ==========================================================
    # NODE 5 — MOVE GROUP
    # MoveIt 2 planning server. Must be running before
    # planner_node calls MoveGroupInterface.
    # ==========================================================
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
                'use_sim_time':                       use_sim_time_bool,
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

    # ==========================================================
    # NODE 6 — RViz (optional, delay 10 s)
    # ==========================================================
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
            moveit_controllers,
            {'use_sim_time': use_sim_time_bool},
        ],
        condition=IfCondition(use_rviz_str),
    )

    rviz_delayed = TimerAction(period=10.0, actions=[rviz])

    # ==========================================================
    # NODE 7 — PLANNER NODE (delay 10 s)
    #
    # Parameters passed:
    #   robot_description          — URDF (needed to build robot model)
    #   robot_description_semantic — SRDF (planning groups, etc.)
    #   robot_description_kinematics — kinematics plugin config (dict)
    #   robot_description_planning — joint_limits for TOTG (not used
    #                                by planner_node itself but keeps
    #                                the param set consistent across
    #                                all planning nodes)
    # ==========================================================
    planner_node = Node(
        package='robot_arm_control',
        executable='planner',
        name='planner_node',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,  # dict — kinematics plugin config
            robot_description_planning, # joint limits — consistent with other nodes
            {'use_sim_time': use_sim_time_bool},
        ],
    )

    planner_node_delayed = TimerAction(
        period=10.0,
        actions=[planner_node],
    )

    # ==========================================================
    # RETURN ALL ACTIONS
    # ==========================================================
    return [
        robot_state_publisher,
        controller_manager,
        move_group,
        joint_state_broadcaster_delayed,
        arm_controller_delayed,
        rviz_delayed,
        planner_node_delayed,
    ]


# ============================================================
# GENERATE LAUNCH DESCRIPTION
# ============================================================
def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time — false for mock hardware, true for Gazebo'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz with MoveIt MotionPlanning plugin'
        ),

        OpaqueFunction(function=setup),
    ])