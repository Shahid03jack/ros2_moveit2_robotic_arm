import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():

    # ============================================================
    # PACKAGE PATHS
    # ============================================================
    moveit_pkg      = get_package_share_directory('robot_arm_moveit')
    description_pkg = get_package_share_directory('robot_arm_description')

    # ============================================================
    # LAUNCH ARGUMENTS
    # ============================================================
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use sim time — false for mock hardware'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(moveit_pkg, 'config', 'moveit.rviz'),
        description='Path to RViz config file'
    )

    # ============================================================
    # ROBOT DESCRIPTION
    # ============================================================
    xacro_file = os.path.join(
        description_pkg, 'urdf', 'robot_arm.urdf.xacro'
    )

    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_sim:=true',
            ' use_gazebo:=false',
        ]),
        value_type=str
    )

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
    # KINEMATICS — loaded as dict (NOT passed as file path)
    # ============================================================
    kinematics_yaml = load_yaml(
        os.path.join(moveit_pkg, 'config', 'kinematics.yaml')
    )

    # ============================================================
    # RVIZ2
    # ============================================================
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    # ============================================================
    # LAUNCH DESCRIPTION
    # ============================================================
    return LaunchDescription([
        use_sim_time_arg,
        rviz_config_arg,
        rviz,
    ])