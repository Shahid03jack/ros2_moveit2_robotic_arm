// ============================================================
// planner.cpp
// robot_arm_control — ROS 2 Jazzy + MoveIt 2
//
// PURPOSE:
//   Single-goal motion planning node.
//   Plans and executes ONE target pose using MoveGroupInterface.
//   This is the foundation node — use it to verify that:
//     - move_group is running
//     - IK solver (KDL) works
//     - arm_controller executes trajectories
//
// WHAT IT DOES:
//   1. Initialises MoveGroupInterface for the "arm" group
//   2. Sets planner (RRTConnect), velocity/accel scaling
//   3. Builds a target Pose (position + orientation)
//   4. Plans → if success, executes
//   5. Reports result and shuts down
//
// NODE NAME : planner_node
// PLANNING  : OMPL / RRTConnect
// GROUP     : arm
// EEF LINK  : tool_flange
// BASE LINK : base_link
//
// USAGE (after motion_planning.launch.py is running):
//   ros2 run robot_arm_control planner
// ============================================================

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// ============================================================
// CONSTANTS
// ============================================================
static const std::string PLANNING_GROUP    = "arm";
static const std::string NODE_NAME         = "planner_node";
static const std::string BASE_FRAME        = "base_link";
static const std::string EEF_LINK          = "tool_flange";

// Planner settings
static const std::string PLANNER_ID        = "RRTConnect";
static const double      PLANNING_TIME     = 5.0;   // seconds
static const int         PLANNING_ATTEMPTS = 10;
static const double      VEL_SCALE         = 0.3;   // 30% max velocity
static const double      ACC_SCALE         = 0.3;   // 30% max acceleration

// Target pose — safe "ready" position in front of arm
// Adjust these to a pose that is reachable by your robot
static const double TARGET_X    =  0.200;   // metres forward
static const double TARGET_Y    =  0.000;   // metres left/right
static const double TARGET_Z    =  0.300;   // metres up
static const double TARGET_ROLL =  0.000;   // radians
static const double TARGET_PITCH=  1.5708;  // 90 deg — EEF pointing down
static const double TARGET_YAW  =  0.000;   // radians

// ============================================================
// build_target_pose()
// Converts roll/pitch/yaw to quaternion and fills Pose msg
// ============================================================
geometry_msgs::msg::Pose build_target_pose(
    double x, double y, double z,
    double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    geometry_msgs::msg::Pose pose;
    pose.position.x    = x;
    pose.position.y    = y;
    pose.position.z    = z;
    pose.orientation   = tf2::toMsg(q);

    return pose;
}

// ============================================================
// MAIN
// ============================================================
int main(int argc, char ** argv)
{
    // ----------------------------------------------------------
    // 1. ROS 2 INIT
    // ----------------------------------------------------------
    rclcpp::init(argc, argv);

    // MoveGroupInterface needs a node with executor spinning
    // Use NodeOptions to allow parameter undeclared access
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    auto node = rclcpp::Node::make_shared(NODE_NAME, node_options);

    // Spin node in background thread — MoveGroupInterface requires this
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    auto logger = node->get_logger();

    RCLCPP_INFO(logger, "============================================");
    RCLCPP_INFO(logger, "  planner_node  — robot_arm_control");
    RCLCPP_INFO(logger, "  Planning group : %s", PLANNING_GROUP.c_str());
    RCLCPP_INFO(logger, "  Planner        : %s", PLANNER_ID.c_str());
    RCLCPP_INFO(logger, "============================================");

    // ----------------------------------------------------------
    // 2. MOVE GROUP INTERFACE
    // ----------------------------------------------------------
    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    // Set reference frames
    move_group.setPoseReferenceFrame(BASE_FRAME);
    move_group.setEndEffectorLink(EEF_LINK);

    // Planner configuration
    move_group.setPlannerId(PLANNER_ID);
    move_group.setPlanningTime(PLANNING_TIME);
    move_group.setNumPlanningAttempts(PLANNING_ATTEMPTS);

    // Velocity / acceleration scaling (0.0 – 1.0)
    move_group.setMaxVelocityScalingFactor(VEL_SCALE);
    move_group.setMaxAccelerationScalingFactor(ACC_SCALE);

    // Goal tolerances
    move_group.setGoalPositionTolerance(0.001);       // 1 mm
    move_group.setGoalOrientationTolerance(0.01);     // ~0.57 deg
    move_group.setGoalJointTolerance(0.001);

    RCLCPP_INFO(logger, "MoveGroupInterface ready.");
    RCLCPP_INFO(logger, "Planning frame  : %s",
        move_group.getPlanningFrame().c_str());
    RCLCPP_INFO(logger, "EEF link        : %s",
        move_group.getEndEffectorLink().c_str());

    // ----------------------------------------------------------
    // 3. BUILD TARGET POSE
    // ----------------------------------------------------------
    geometry_msgs::msg::Pose target_pose = build_target_pose(
        TARGET_X, TARGET_Y, TARGET_Z,
        TARGET_ROLL, TARGET_PITCH, TARGET_YAW
    );

    RCLCPP_INFO(logger, "--------------------------------------------");
    RCLCPP_INFO(logger, "Target pose:");
    RCLCPP_INFO(logger, "  position    : [%.3f, %.3f, %.3f]",
        target_pose.position.x,
        target_pose.position.y,
        target_pose.position.z);
    RCLCPP_INFO(logger, "  orientation : [x=%.3f, y=%.3f, z=%.3f, w=%.3f]",
        target_pose.orientation.x,
        target_pose.orientation.y,
        target_pose.orientation.z,
        target_pose.orientation.w);
    RCLCPP_INFO(logger, "--------------------------------------------");

    // Set the target
    move_group.setPoseTarget(target_pose, EEF_LINK);

    // ----------------------------------------------------------
    // 4. PLAN
    // ----------------------------------------------------------
    RCLCPP_INFO(logger, "Planning trajectory ...");

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    moveit::core::MoveItErrorCode plan_result = move_group.plan(plan);

    if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(logger, "Planning FAILED — error code: %d",
            plan_result.val);
        RCLCPP_ERROR(logger, "Check: move_group running? Pose reachable? IK solver ok?");

        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // Log trajectory info
    auto & traj = plan.trajectory.joint_trajectory;
    RCLCPP_INFO(logger, "Planning SUCCEEDED.");
    RCLCPP_INFO(logger, "  Trajectory points : %zu", traj.points.size());
    RCLCPP_INFO(logger, "  Duration          : %.3f s",
        traj.points.empty() ? 0.0 :
        rclcpp::Duration(traj.points.back().time_from_start).seconds());

    // ----------------------------------------------------------
    // 5. EXECUTE
    // ----------------------------------------------------------
    RCLCPP_INFO(logger, "Executing trajectory ...");

    moveit::core::MoveItErrorCode exec_result = move_group.execute(plan);

    if (exec_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(logger, "Execution FAILED — error code: %d",
            exec_result.val);

        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(logger, "============================================");
    RCLCPP_INFO(logger, "  Execution SUCCEEDED — arm reached target.");
    RCLCPP_INFO(logger, "============================================");

    // ----------------------------------------------------------
    // 6. SHUTDOWN
    // ----------------------------------------------------------
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 0;
}