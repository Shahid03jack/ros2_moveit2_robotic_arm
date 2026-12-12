# ============================================================
# motion_planning.launch.py
# robot_arm_control — ROS 2 Jazzy + MoveIt 2
#
# PURPOSE:
#   Launches the full motion planning stack:
#     - robot_state_publisher  (URDF → /robot_description)
#     - controller_manager     (mock hardware)
#     - joint_state_broadcaster
#     - arm_controller
#     - move_group             (MoveIt 2 planning server)
#     - planner_node           (single goal planning)
#     - waypoint_node          (Cartesian waypoint trajectory)
#     - pick_place_node        (full pick and place pipeline)
#
# LOCATION:
#   src/robot_arm_control/launch/motion_planning.launch.py
#
# USAGE:
#   # Default — mock hardware, no Gazebo, launches move_group only
#   ros2 launch robot_arm_control motion_planning.launch.py
#
#   # Run planner node after move_group is ready
#   ros2 launch robot_arm_control motion_planning.launch.py run_node:=planner
#
#   # Run waypoint node
#   ros2 launch robot_arm_control motion_planning.launch.py run_node:=waypoint
#
#   # Run pick_place node
#   ros2 launch robot_arm_control motion_planning.launch.py run_node:=pick_place
#
# ARGS:
#   use_sim_time  : false (mock HW) / true (Gazebo)
#   use_rviz      : true / false
#   run_node      : none / planner / waypoint / pick_place
#
# NODE STARTUP ORDER:
#   0s   — RSP, controller_manager, move_group
#   2s   — joint_state_broadcaster
#   2s+  — arm_controller (after broadcaster exits)
#   8s   — selected planning node (after move_group fully ready)
#  10s   — RViz (optional)
# ============================================================

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    TimerAction,
    OpaqueFunction,
)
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
# HELPER — build_move_group_params()
# Assembles all parameter dicts needed by move_group.
# Kept as a function so motion_node() can reuse them too.
# ============================================================
def build_move_group_params(context):

    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    description_pkg = get_package_share_directory('robot_arm_description')
    control_pkg     = get_package_share_directory('robot_arm_control')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    # ----------------------------------------------------------
    # ROBOT DESCRIPTION — xacro → URDF string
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
    # SRDF
    # ----------------------------------------------------------
    srdf_file = os.path.join(moveit_pkg, 'config', 'robot_arm.srdf')
    with open(srdf_file, 'r') as f:
        srdf_content = f.read()
    robot_description_semantic = {'robot_description_semantic': srdf_content}

    # ----------------------------------------------------------
    # KINEMATICS — loaded from file (not inline dict)
    # Loading from yaml file ensures the kinematics plugin
    # is found correctly by both move_group and planning nodes.
    # ----------------------------------------------------------
    kinematics_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'kinematics.yaml')
    )
    robot_description_kinematics = {
        'robot_description_kinematics': kinematics_yaml
    }

    # ----------------------------------------------------------
    # JOINT LIMITS
    # ----------------------------------------------------------
    joint_limits_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'joint_limits.yaml')
    )
    robot_description_planning = {
        'robot_description_planning': joint_limits_yaml
    }

    # ----------------------------------------------------------
    # OMPL PLANNING PIPELINE
    # ----------------------------------------------------------
    ompl_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'ompl_planning.yaml')
    )
    planning_pipeline_config = {
        'planning_pipelines':       ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl':                      ompl_yaml,
    }

    # ----------------------------------------------------------
    # MOVEIT CONTROLLERS
    # ----------------------------------------------------------
    moveit_controllers = load_yaml(
        os.path.join(moveit_pkg, 'config', 'moveit_controllers.yaml')
    )

    return (
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        planning_pipeline_config,
        moveit_controllers,
        control_pkg,
        use_sim_time,
    )


# ============================================================
# OpaqueFunction — setup()
# Reads LaunchConfigurations at runtime (after arg evaluation)
# and returns the full list of actions.
# ============================================================
def setup(context, *args, **kwargs):

    (
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        planning_pipeline_config,
        moveit_controllers,
        control_pkg,
        use_sim_time_str,
    ) = build_move_group_params(context)

    use_sim_time_bool = use_sim_time_str.lower() == 'true'
    run_node          = LaunchConfiguration('run_node').perform(context)
    use_rviz_str      = LaunchConfiguration('use_rviz').perform(context)

    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    description_pkg = get_package_share_directory('robot_arm_description')

    # Rebuild robot_description for nodes that need it without ParameterValue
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

    # ==========================================================
    # NODE 1 — ROBOT STATE PUBLISHER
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
    # ==========================================================
    # controllers.yaml IS passed to ros2_control_node.
    # In Jazzy this registers controller type definitions only —
    # it does NOT auto-activate them. The spawner still owns
    # configure + activate. Without it, spawner gets:
    #   "The 'type' param was not defined for 'joint_state_broadcaster'"
    controllers_yaml_path = os.path.join(control_pkg, 'config', 'controllers.yaml')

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
    # NODE 3 — JOINT STATE BROADCASTER SPAWNER
    # Delayed 3s to let controller_manager fully initialize.
    #
    # controllers.yaml is passed here via --param-file so the
    # spawner knows the controller TYPE to load.
    # It must NOT be passed to ros2_control_node (causes
    # auto-load conflict). Only the spawner owns loading.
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
    # NODE 4 — ARM CONTROLLER SPAWNER
    # Delayed 5s — after broadcaster is fully active.
    # controllers.yaml passed so spawner knows JointTrajectory type.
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

    # alias kept for return list compatibility
    arm_controller_event = arm_controller_delayed

    # ==========================================================
    # NODE 5 — MOVE GROUP
    # Core MoveIt 2 planning server — must be running before
    # any of the 3 planning nodes are started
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
    # NODE 6 — RVIZ (optional, delayed 10s)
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
    # PLANNING NODES — planner / waypoint / pick_place
    #
    # All 3 nodes need move_group fully ready before they call
    # MoveGroupInterface. We delay 8s to be safe.
    # (move_group typically ready in 3-5s on mock hardware)
    #
    # Only ONE node is launched per run, selected by run_node arg.
    # ==========================================================

    # Common parameters all 3 planning nodes need
    # kinematics.yaml passed as FILE PATH — dict form loses
    # the nested structure that KDL plugin needs to load.
    moveit_pkg_dir = get_package_share_directory('robot_arm_moveit')
    kinematics_yaml_path = os.path.join(moveit_pkg_dir, 'config', 'kinematics.yaml')

    planning_node_params = [
        robot_description,
        robot_description_semantic,
        kinematics_yaml_path,          # file path — preserves full yaml structure
        robot_description_planning,    # joint_limits.yaml — required by TOTG for acc limits
        {'use_sim_time': use_sim_time_bool},
    ]

    # ----------------------------------------------------------
    # planner_node — single goal pose planning
    # ros2 launch ... run_node:=planner
    # ----------------------------------------------------------
    planner_node = Node(
        package='robot_arm_control',
        executable='planner',
        name='planner_node',
        output='screen',
        parameters=planning_node_params,
    )

    # ----------------------------------------------------------
    # waypoint_node — Cartesian multi-point trajectory
    # ros2 launch ... run_node:=waypoint
    # ----------------------------------------------------------
    waypoint_node = Node(
        package='robot_arm_control',
        executable='waypoint',
        name='waypoint_node',
        output='screen',
        parameters=planning_node_params,
    )

    # ----------------------------------------------------------
    # pick_place_node — full pick and place pipeline
    # ros2 launch ... run_node:=pick_place
    # ----------------------------------------------------------
    pick_place_node = Node(
        package='robot_arm_control',
        executable='pick_place',
        name='pick_place_node',
        output='screen',
        parameters=planning_node_params,
    )

    # Select which node to run based on run_node argument
    node_map = {
        'planner':    planner_node,
        'waypoint':   waypoint_node,
        'pick_place': pick_place_node,
    }

    actions = []

    if run_node in node_map:
        selected_node = node_map[run_node]
        planning_node_delayed = TimerAction(
            period=10.0,
            actions=[selected_node],
        )
        actions.append(planning_node_delayed)

    # ==========================================================
    # RETURN ALL ACTIONS
    # ==========================================================
    return [
        # Infrastructure
        robot_state_publisher,
        controller_manager,
        move_group,

        # Controllers (sequenced — broadcaster at 3s, arm at 4s)
        joint_state_broadcaster_delayed,
        arm_controller_delayed,

        # RViz (optional)
        rviz_delayed,

        # Selected planning node (optional, delayed 8s)
        *actions,
    ]


# ============================================================
# GENERATE LAUNCH DESCRIPTION
# ============================================================
def generate_launch_description():

    return LaunchDescription([

        # ======================================================
        # LAUNCH ARGUMENTS
        # ======================================================
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time — false for mock hardware'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz with MoveIt MotionPlanning plugin'
        ),

        DeclareLaunchArgument(
            'run_node',
            default_value='none',
            choices=['none', 'planner', 'waypoint', 'pick_place'],
            description=(
                'Which planning node to run:\n'
                '  none       — only move_group (use ros2 run separately)\n'
                '  planner    — single goal pose planning\n'
                '  waypoint   — Cartesian waypoint trajectory\n'
                '  pick_place — full pick and place pipeline'
            )
        ),

        # ======================================================
        # SETUP FUNCTION (reads args at runtime)
        # ======================================================
        OpaqueFunction(function=setup),
    ])