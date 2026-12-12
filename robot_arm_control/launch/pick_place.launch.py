import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # RUN PICK PLACE — Terminal 2
    # Single command to run the pick_place node with all params.
    #
    # Usage:
    #   ros2 launch robot_arm_control run_pick_place.launch.py
    #   ros2 launch robot_arm_control run_pick_place.launch.py pick_box:=box_blue
    #
    # Run ONLY after bringup.launch.py is fully up and you see:
    #   "arm_controller: Configured and activated"
    # ============================================================

    description_pkg = get_package_share_directory('robot_arm_description')
    control_pkg     = get_package_share_directory('robot_arm_control')
    moveit_pkg      = get_package_share_directory('robot_arm_moveit')

    # ============================================================
    # LAUNCH ARGUMENT
    # ============================================================
    pick_box_arg = DeclareLaunchArgument(
        'pick_box',
        default_value='box_red',
        description='Box to pick: box_red, box_blue, box_green, box_yellow'
    )

    # ============================================================
    # ROBOT DESCRIPTION — needed for MoveGroupInterface init
    # ============================================================
    from launch.substitutions import Command
    from launch_ros.parameter_descriptions import ParameterValue

    xacro_file = os.path.join(
        description_pkg, 'urdf', 'robot_arm.urdf.xacro'
    )
    robot_description_content = ParameterValue(Command([
        'xacro ', xacro_file,
        ' use_sim:=true',
        ' use_gazebo:=true',
    ]), value_type=str)

    robot_description = {'robot_description': robot_description_content}

    # ============================================================
    # SRDF
    # ============================================================
    srdf_file = os.path.join(moveit_pkg, 'config', 'robot_arm.srdf')
    with open(srdf_file, 'r') as f:
        srdf_content = f.read()
    robot_description_semantic = {'robot_description_semantic': srdf_content}

    # ============================================================
    # KINEMATICS
    # ============================================================
    def load_yaml(path):
        with open(path, 'r') as f:
            return yaml.safe_load(f)

    robot_description_kinematics = {
        'robot_description_kinematics': load_yaml(
            os.path.join(moveit_pkg, 'config', 'kinematics.yaml'))
    }

    # ============================================================
    # PICK PLACE CONFIG
    # ============================================================
    pick_place_config = os.path.join(
        control_pkg, 'config', 'pick_place_config.yaml'
    )

    # ============================================================
    # PICK PLACE NODE
    # ============================================================
    pick_place_node = Node(
        package='robot_arm_control',
        executable='pick_place',
        name='pick_place_node',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            pick_place_config,
            {
                'use_sim_time': True,
                'pick_box': LaunchConfiguration('pick_box'),
            },
        ],
    )

    return LaunchDescription([
        pick_box_arg,
        pick_place_node,
    ])