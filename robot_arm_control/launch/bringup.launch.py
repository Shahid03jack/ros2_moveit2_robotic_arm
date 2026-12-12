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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ============================================================
    # BRINGUP LAUNCH — Terminal 1
    # Starts everything EXCEPT the pick_place node.
    #
    # Terminal 1:
    #   ros2 launch robot_arm_control bringup.launch.py
    #
    # Terminal 2 (after arm is ready — controllers active):
    #   ros2 run robot_arm_control pick_place \
    #     --ros-args \
    #     -p use_sim_time:=true \
    #     -p pick_box:=box_red
    #
    # Startup order:
    #   1. robot_state_publisher
    #   2. gazebo
    #   3. spawn_robot         (10s delay — Gazebo MUST be fully up
    #                           before spawning or the sensor system
    #                           is not yet loaded and camera never inits)
    #   4. gz_ros_bridge       (12s delay — bridge starts AFTER spawn
    #                           so the GZ topics already exist when
    #                           the bridge subscribes to them)
    #   5. move_group
    #   6. joint_state_broadcaster  (15s delay)
    #   7. arm_controller           (after broadcaster)
    #   8. rviz (optional)
    #   9. rqt_image_view           (15s delay — camera live feed)
    #
    # CAMERA:
    #   - Sensor defined in gazebo.xacro on camera_link
    #   - GZ topic  : /gripper_camera/image      (gz.msgs.Image)
    #   - GZ topic  : /gripper_camera/camera_info (gz.msgs.CameraInfo,
    #                  auto-published by Sensors system alongside image)
    #   - ROS topic : /gripper_camera/image_raw  (sensor_msgs/Image)
    #   - ROS topic : /gripper_camera/camera_info (sensor_msgs/CameraInfo)
    #   - rqt_image_view opens automatically showing live gripper feed
    #
    # MAGNETIC GRIPPER:
    #   - DetachableJoint plugin lives in gazebo.xacro (not world SDF)
    #   - pick_place.cpp publishes /detach at place table to release
    #   - pick_place.cpp publishes /attach to re-pick for next cycle
    # ============================================================

    # ============================================================
    # PACKAGE PATHS
    # ============================================================
    description_pkg = get_package_share_directory('robot_arm_description')
    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    gazebo_pkg      = get_package_share_directory('robot_arm_gazebo')

    # ============================================================
    # LAUNCH ARGUMENTS
    # ============================================================
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo sim time'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz with MoveIt MotionPlanning panel'
    )

    use_camera_view_arg = DeclareLaunchArgument(
        'use_camera_view',
        default_value='true',
        description='Launch rqt_image_view showing gripper camera feed'
    )

    # ============================================================
    # ROBOT DESCRIPTION
    # ============================================================
    xacro_file = os.path.join(
        description_pkg, 'urdf', 'robot_arm.urdf.xacro'
    )

    robot_description_content = ParameterValue(Command([
        'xacro ', xacro_file,
        ' use_sim:=true',
        ' use_gazebo:=true',
    ]), value_type=str)

    robot_description = {
        'robot_description': robot_description_content,
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }

    # ============================================================
    # SRDF
    # ============================================================
    srdf_file = os.path.join(moveit_pkg, 'config', 'robot_arm.srdf')
    with open(srdf_file, 'r') as f:
        robot_description_semantic_content = f.read()

    robot_description_semantic = {
        'robot_description_semantic': robot_description_semantic_content,
    }

    # ============================================================
    # MOVEIT YAML CONFIGS
    # ============================================================
    def load_yaml(path):
        with open(path, 'r') as f:
            return yaml.safe_load(f)

    robot_description_kinematics = {
        'robot_description_kinematics': load_yaml(
            os.path.join(moveit_pkg, 'config', 'kinematics.yaml'))
    }

    ompl_yaml_raw = load_yaml(os.path.join(moveit_pkg, 'config', 'ompl_planning.yaml'))

    moveit_ctrl = load_yaml(os.path.join(moveit_pkg, 'config', 'moveit_controllers.yaml'))

    joint_limits_raw = load_yaml(os.path.join(moveit_pkg, 'config', 'joint_limits.yaml'))

    planning_pipeline_config = {
        'planning_pipelines':        ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl':                       ompl_yaml_raw,
    }
    robot_description_planning = {
        'robot_description_planning': joint_limits_raw
    }

    # ============================================================
    # ROBOT STATE PUBLISHER
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # ============================================================
    # GAZEBO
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
                '-r -v 2 ',
                os.path.join(gazebo_pkg, 'worlds', 'robot_arm.world.sdf'),
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ============================================================
    # SPAWN ROBOT — 10s delay
    #
    # WHY DELAYED:
    #   Gazebo Harmonic's gz-sim-sensors-system (which owns camera
    #   rendering) finishes loading AFTER the gz_sim process prints
    #   its "ready" line. If the robot is spawned too early the
    #   Sensors system is not yet registered, the camera sensor
    #   entity is created but never connected to the renderer, and
    #   zero frames are ever published.
    #   10 seconds gives Gazebo + all world plugins time to fully
    #   initialise before the robot model (with its camera sensor)
    #   is injected.
    # ============================================================
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot_arm',
        output='screen',
        arguments=[
            '-name',  'robot_arm',
            '-topic', '/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.020',
        ],
    )

    spawn_robot_delayed = TimerAction(
        period=2.0,
        actions=[spawn_robot],
    )

    # ============================================================
    # GZ ↔ ROS BRIDGE — 12s delay (starts AFTER spawn)
    #
    # WHY DELAYED:
    #   The bridge subscribes to GZ topics on startup. If it starts
    #   before the robot is spawned the camera topics don't exist
    #   yet in GZ transport, the bridge logs "topic not found" and
    #   never re-subscribes — so images never reach ROS even after
    #   the sensor starts publishing.
    #   Starting 2s after spawn gives the sensor time to publish
    #   its first frame before the bridge connects.
    #
    # Topics bridged:
    #   /clock                            GZ→ROS  sim time
    #   /gripper_box_red_joint/attach     ROS→GZ  magnet on
    #   /gripper_box_red_joint/detach     ROS→GZ  magnet off
    #   /gripper_camera/image             GZ→ROS  camera image
    #                                     remapped → /gripper_camera/image_raw
    #   /gripper_camera/camera_info       GZ→ROS  camera calibration
    #
    # Bridge direction syntax:
    #   [  = GZ → ROS   (subscriber on GZ side)
    #   ]  = ROS → GZ   (publisher on GZ side)
    #   @  = bidirectional
    # ============================================================
    gz_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        output='screen',
        arguments=[
            # Sim time — GZ → ROS
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Magnetic gripper — ROS → GZ
            '/gripper_box_red_joint/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/gripper_box_red_joint/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            # Gripper camera image — GZ → ROS
            # Remapped below to /gripper_camera/image_raw
            '/gripper_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            # Gripper camera info — GZ → ROS
            # Published automatically by gz-sim-sensors-system
            # alongside the image topic at the same rate
            '/gripper_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            # /gripper_camera/image (GZ name) → /gripper_camera/image_raw (ROS convention)
            ('/gripper_camera/image', '/gripper_camera/image_raw'),
        ],
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    gz_ros_bridge_delayed = TimerAction(
        period=2.0,
        actions=[gz_ros_bridge],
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
            moveit_ctrl,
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
    # JOINT STATE BROADCASTER — 15s delay
    # (was 5s — increased to account for spawn now being at 10s)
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

    # ============================================================
    # ARM CONTROLLER — fires after broadcaster exits cleanly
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
    # RVIZ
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
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # ============================================================
    # RQT IMAGE VIEW — Gripper camera live feed
    #
    # Opens automatically on launch showing /gripper_camera/image_raw
    # Delayed 15s:
    #   - Gazebo starts      ~0s
    #   - Robot spawned      ~10s  → camera sensor initialises
    #   - Bridge starts      ~12s  → ROS topics appear
    #   - rqt connects       ~15s  → guaranteed to find image_raw
    #
    # Disable with: ros2 launch ... use_camera_view:=false
    # ============================================================
    rqt_image_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='gripper_camera_view',
        output='screen',
        arguments=['/gripper_camera/image_raw'],
        condition=IfCondition(LaunchConfiguration('use_camera_view')),
    )

    rqt_image_view_delayed = TimerAction(
        period=7.0,
        actions=[rqt_image_view],
    )

    # ============================================================
    # LAUNCH DESCRIPTION
    # ============================================================
    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,
        use_camera_view_arg,

        robot_state_publisher,
        gazebo,

        # Spawn delayed — Gazebo sensors system must be ready first
        spawn_robot_delayed,

        # Bridge delayed — robot topics must exist in GZ before bridge connects
        gz_ros_bridge_delayed,

        move_group,

        joint_state_broadcaster_delayed,
        arm_controller_event,

        rviz,
        rqt_image_view_delayed,
    ])