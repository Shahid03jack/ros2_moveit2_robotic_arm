import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # PACKAGE PATH
    # ============================================================
    pkg = get_package_share_directory('robot_arm_description')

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

    use_gazebo_arg = DeclareLaunchArgument(
        'use_gazebo',
        default_value='false',
        description='Include Gazebo plugins if true'
    )

    # ============================================================
    # XACRO → URDF
    # ============================================================
    xacro_file = os.path.join(pkg, 'urdf', 'robot_arm.urdf.xacro')

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' use_sim:=', LaunchConfiguration('use_sim'),
            ' use_gazebo:=', LaunchConfiguration('use_gazebo'),
        ]),
    value_type=str
)

    robot_description_param = {
        'robot_description': robot_description,
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }

    # ============================================================
    # ROBOT STATE PUBLISHER
    # Publishes TF transforms from URDF joint states
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description_param],
    )

    # ============================================================
    # JOINT STATE PUBLISHER GUI
    # Sliders to manually drive each joint — great for URDF debug
    # ============================================================
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # ============================================================
    # RVIZ2
    # ============================================================
    rviz_config = os.path.join(pkg, 'rviz', 'display.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # ============================================================
    # LAUNCH DESCRIPTION
    # ============================================================
    return LaunchDescription([
        use_sim_time_arg,
        use_sim_arg,
        use_gazebo_arg,
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz,
    ])