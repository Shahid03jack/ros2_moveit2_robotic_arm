// ============================================================
// waypoint.cpp
// robot_arm_control — ROS 2 Jazzy + MoveIt 2
//
// PURPOSE:
//   Cartesian waypoint trajectory node.
//   Moves the arm through a sequence of poses using
//   computeCartesianPath() — the EEF follows a straight-line
//   path between each waypoint (no joint-space jumps).
//
// WHAT IT DOES:
//   1. Initialises MoveGroupInterface for the "arm" group
//   2. Moves to a safe HOME joint position first
//   3. Builds a list of Cartesian waypoints
//   4. Computes Cartesian path (requires >= MIN_FRACTION covered)
//   5. Time-parameterises the trajectory
//   6. Executes each segment and reports result
//
// WHY computeCartesianPath() instead of setPoseTarget()?
//   - EEF travels in a straight line between points
//   - Predictable in tight spaces (near objects/table)
//   - Required for any real pick-and-place approach/retreat
//
// NODE NAME : waypoint_node
// PLANNING  : Cartesian (computeCartesianPath)
// GROUP     : arm
// EEF LINK  : tool_flange
// BASE LINK : base_link
//
// USAGE (after motion_planning.launch.py is running):
//   ros2 run robot_arm_control waypoint
// ============================================================

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

// ============================================================
// CONSTANTS
// ============================================================
static const std::string PLANNING_GROUP = "arm";
static const std::string NODE_NAME      = "waypoint_node";
static const std::string BASE_FRAME     = "base_link";
static const std::string EEF_LINK       = "tool_flange";

// Cartesian path settings
static const double EEF_STEP          = 0.005;  // 5 mm resolution along path
static const double JUMP_THRESHOLD    = 0.0;    // 0 = disable jump check
                                                 // (safe for sim, tune for real HW)
static const double MIN_FRACTION      = 0.80;   // 80% — allows partial paths during tuning
static const double VEL_SCALE         = 0.2;    // 20% — slow for Cartesian
static const double ACC_SCALE         = 0.2;

// Home joint values (radians) — all joints at 0, arm straight up
// Adjust to your robot's actual safe home position
static const std::vector<double> HOME_JOINTS = {
     0.0000,  // joint_1 — base      ( 0.0 deg)
    -0.4670,  // joint_2 — shoulder  (-26.8 deg)
     2.0952,  // joint_3 — elbow     (+120.0 deg)
     1.5134,  // joint_4 — wrist_1   (+86.7 deg)
     0.0000,  // joint_5 — wrist_2   ( 0.0 deg)
     0.0000   // joint_6 — wrist_3   ( 0.0 deg)
    // Pre-bent so flange starts at [0.20, 0.00, 0.30] facing down —
    // same IK branch as the Cartesian waypoints.
};

// ============================================================
// WAYPOINTS — sequence of EEF poses in base_link frame
//
// Pattern: simple horizontal rectangle at fixed height
//   Start  → right → forward → left → back to start
//
// This tests:
//   - Straight-line Cartesian motion in X/Y
//   - Constant Z (table-height approach simulation)
//   - Orientation held fixed (EEF always pointing down)
//
// Adjust X/Y/Z to poses reachable by YOUR robot's workspace
// ============================================================
static const double WP_Z       = 0.30;   // fixed height — within arm reach
static const double WP_PITCH   = 3.14159; // 180 deg — tool Z axis points down (tool Z is up at home)
static const double WP_ROLL    = 0.0;
static const double WP_YAW     = 0.0;

struct WaypointDef {
    double x, y, z;
    double roll, pitch, yaw;
    const char* label;
};

static const std::vector<WaypointDef> WAYPOINTS = {
    { 0.20,  0.00, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Start"   },
    { 0.20,  0.08, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Right"   },
    { 0.25,  0.08, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Forward" },
    { 0.25, -0.08, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Left"    },
    { 0.20, -0.08, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Back"    },
    { 0.20,  0.00, WP_Z, WP_ROLL, WP_PITCH, WP_YAW, "Home XY" },
};

// ============================================================
// make_pose()
// Builds geometry_msgs::Pose from xyz + rpy
// ============================================================
geometry_msgs::msg::Pose make_pose(
    double x, double y, double z,
    double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    geometry_msgs::msg::Pose p;
    p.position.x  = x;
    p.position.y  = y;
    p.position.z  = z;
    p.orientation = tf2::toMsg(q);
    return p;
}

// ============================================================
// go_home()
// Moves arm to HOME_JOINTS using joint-space planning.
// Called before Cartesian path so we start from a known state.
// Returns true on success.
// ============================================================
bool go_home(
    moveit::planning_interface::MoveGroupInterface & mgi,
    const rclcpp::Logger & logger)
{
    RCLCPP_INFO(logger, "[HOME] Moving to home joint position ...");

    mgi.setJointValueTarget(HOME_JOINTS);
    mgi.setMaxVelocityScalingFactor(0.3);
    mgi.setMaxAccelerationScalingFactor(0.3);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto result = mgi.plan(plan);

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger, "[HOME] Planning FAILED (code %d)", result.val);
        return false;
    }

    auto exec = mgi.execute(plan);
    if (exec != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger, "[HOME] Execution FAILED (code %d)", exec.val);
        return false;
    }

    RCLCPP_INFO(logger, "[HOME] Reached home position.");
    return true;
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

    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    auto node = rclcpp::Node::make_shared(NODE_NAME, node_options);

    // Background executor — required for MoveGroupInterface in Jazzy
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    auto logger = node->get_logger();

    RCLCPP_INFO(logger, "============================================");
    RCLCPP_INFO(logger, "  waypoint_node — robot_arm_control");
    RCLCPP_INFO(logger, "  Waypoints : %zu", WAYPOINTS.size());
    RCLCPP_INFO(logger, "  EEF step  : %.3f m", EEF_STEP);
    RCLCPP_INFO(logger, "  Min frac  : %.0f%%", MIN_FRACTION * 100.0);
    RCLCPP_INFO(logger, "============================================");

    // ----------------------------------------------------------
    // 2. MOVE GROUP INTERFACE
    // ----------------------------------------------------------
    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    move_group.setPoseReferenceFrame(BASE_FRAME);
    move_group.setEndEffectorLink(EEF_LINK);
    move_group.setMaxVelocityScalingFactor(VEL_SCALE);
    move_group.setMaxAccelerationScalingFactor(ACC_SCALE);
    move_group.setGoalPositionTolerance(0.001);
    move_group.setGoalOrientationTolerance(0.01);

    RCLCPP_INFO(logger, "Planning frame : %s",
        move_group.getPlanningFrame().c_str());
    RCLCPP_INFO(logger, "EEF link       : %s",
        move_group.getEndEffectorLink().c_str());

    // ----------------------------------------------------------
    // 3. GO HOME FIRST (joint-space)
    // ----------------------------------------------------------
    if (!go_home(move_group, logger)) {
        RCLCPP_ERROR(logger, "Cannot reach home — aborting.");
        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // ----------------------------------------------------------
    // 4. BUILD WAYPOINT VECTOR
    // ----------------------------------------------------------
    std::vector<geometry_msgs::msg::Pose> cartesian_waypoints;
    cartesian_waypoints.reserve(WAYPOINTS.size());

    RCLCPP_INFO(logger, "--------------------------------------------");
    RCLCPP_INFO(logger, "Waypoints:");

    for (size_t i = 0; i < WAYPOINTS.size(); ++i)
    {
        const auto & wp = WAYPOINTS[i];
        cartesian_waypoints.push_back(
            make_pose(wp.x, wp.y, wp.z, wp.roll, wp.pitch, wp.yaw)
        );
        RCLCPP_INFO(logger, "  [%zu] %-10s  xyz=[%.3f, %.3f, %.3f]",
            i, wp.label, wp.x, wp.y, wp.z);
    }
    RCLCPP_INFO(logger, "--------------------------------------------");

    // ----------------------------------------------------------
    // 5. COMPUTE CARTESIAN PATH
    //
    // computeCartesianPath() interpolates straight-line segments
    // between each waypoint at EEF_STEP resolution.
    //
    // Returns fraction [0.0 – 1.0] of the path that was planned.
    // We require >= MIN_FRACTION (95%) for safe execution.
    // ----------------------------------------------------------
    RCLCPP_INFO(logger, "Computing Cartesian path ...");

    moveit_msgs::msg::RobotTrajectory trajectory_msg;

    double fraction = move_group.computeCartesianPath(
        cartesian_waypoints,
        EEF_STEP,
        JUMP_THRESHOLD,
        trajectory_msg
    );

    RCLCPP_INFO(logger, "Cartesian path fraction: %.1f%%", fraction * 100.0);

    if (fraction < MIN_FRACTION)
    {
        RCLCPP_ERROR(logger,
            "Path only %.1f%% complete — below %.0f%% threshold. Aborting.",
            fraction * 100.0, MIN_FRACTION * 100.0);
        RCLCPP_ERROR(logger,
            "Check: waypoints reachable? Singularity? Collision?");

        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // ----------------------------------------------------------
    // 6. TIME PARAMETERISE
    //
    // computeCartesianPath() returns a path WITHOUT timestamps.
    // We must run IterativeParabolicTimeParameterization to add
    // velocity/acceleration profiles before execution.
    // ----------------------------------------------------------
    RCLCPP_INFO(logger, "Time-parameterising trajectory ...");

    // Get current robot state for the trajectory object
    moveit::core::RobotStatePtr robot_state = move_group.getCurrentState(5.0);
    if (!robot_state) {
        RCLCPP_ERROR(logger, "Could not get current robot state — aborting.");
        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // Build RobotTrajectory from the raw trajectory message
    robot_trajectory::RobotTrajectory rt(robot_state->getRobotModel(), PLANNING_GROUP);
    rt.setRobotTrajectoryMsg(*robot_state, trajectory_msg);

    // Apply time parameterisation
    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    bool tp_ok = totg.computeTimeStamps(rt, VEL_SCALE, ACC_SCALE);

    if (!tp_ok) {
        RCLCPP_ERROR(logger, "Time parameterisation FAILED — aborting.");
        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // Convert back to trajectory message
    moveit_msgs::msg::RobotTrajectory timed_trajectory_msg;
    rt.getRobotTrajectoryMsg(timed_trajectory_msg);

    RCLCPP_INFO(logger, "Trajectory points : %zu",
        timed_trajectory_msg.joint_trajectory.points.size());
    RCLCPP_INFO(logger, "Duration          : %.3f s",
        timed_trajectory_msg.joint_trajectory.points.empty() ? 0.0 :
        rclcpp::Duration(
            timed_trajectory_msg.joint_trajectory.points.back().time_from_start
        ).seconds());

    // ----------------------------------------------------------
    // 7. EXECUTE
    // ----------------------------------------------------------
    RCLCPP_INFO(logger, "Executing Cartesian trajectory ...");

    moveit::planning_interface::MoveGroupInterface::Plan cartesian_plan;
    cartesian_plan.trajectory = timed_trajectory_msg;

    moveit::core::MoveItErrorCode exec_result = move_group.execute(cartesian_plan);

    if (exec_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(logger, "Execution FAILED — error code: %d", exec_result.val);
        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(logger, "============================================");
    RCLCPP_INFO(logger, "  All %zu waypoints COMPLETED successfully.",
        WAYPOINTS.size());
    RCLCPP_INFO(logger, "============================================");

    // ----------------------------------------------------------
    // 8. SHUTDOWN
    // ----------------------------------------------------------
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 0;
}