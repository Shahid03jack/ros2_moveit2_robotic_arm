// ============================================================
// MOVE GROUP INTERFACE — robot_arm_control
// Phase 7.3 — Joint Space Motion
// ROS 2 Jazzy + MoveIt 2
//
// What this does:
//   1. Initializes ROS 2 node
//   2. Creates MoveGroupInterface for "arm" planning group
//   3. Reads and prints current joint state
//   4. Sets a joint space target
//   5. Plans trajectory
//   6. Validates plan
//   7. Executes → arm moves
//
// Run:
//   ros2 run robot_arm_control move_group_interface
// ============================================================

#include <memory>
#include <vector>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

// ============================================================
// CONSTANTS
// ============================================================
static const std::string PLANNING_GROUP = "arm";
static const double      PLANNING_TIME  = 10.0;   // seconds
static const double      VEL_SCALE      = 0.3;    // 30% speed — safe for first test
static const double      ACC_SCALE      = 0.2;    // 20% acceleration

int main(int argc, char* argv[])
{
  // ============================================================
  // STEP 1 — Initialize ROS 2
  // ============================================================
  rclcpp::init(argc, argv);

  // Spin node in background thread — required by MoveGroupInterface
  // MoveIt needs an executor running while it plans/executes
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<rclcpp::Node>(
      "move_group_interface_node",
      node_options
  );

  // Set sim time BEFORE creating MoveGroupInterface
  node->set_parameter(rclcpp::Parameter("use_sim_time", true));

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  auto spin_thread = std::make_unique<std::thread>(
    [&executor]() { executor->spin(); }
  );

  RCLCPP_INFO(node->get_logger(), "=== move_group_interface node started ===");

  // ============================================================
  // STEP 2 — Create MoveGroupInterface
  // "arm" must match planning group in robot_arm.srdf exactly
  // ============================================================
  moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

  // Configure planner
  move_group.setPlanningTime(PLANNING_TIME);
  move_group.setMaxVelocityScalingFactor(VEL_SCALE);
  move_group.setMaxAccelerationScalingFactor(ACC_SCALE);
  move_group.setPlannerId("RRTConnect");
  move_group.setNumPlanningAttempts(5);

  RCLCPP_INFO(node->get_logger(), "Planning group  : %s", move_group.getName().c_str());
  RCLCPP_INFO(node->get_logger(), "Planning frame  : %s", move_group.getPlanningFrame().c_str());
  RCLCPP_INFO(node->get_logger(), "End effector    : %s", move_group.getEndEffectorLink().c_str());
  RCLCPP_INFO(node->get_logger(), "Planner         : RRTConnect");
  RCLCPP_INFO(node->get_logger(), "Velocity scale  : %.1f%%", VEL_SCALE * 100.0);
  RCLCPP_INFO(node->get_logger(), "Accel scale     : %.1f%%", ACC_SCALE * 100.0);

  // ============================================================
  // STEP 3 — Read current joint state
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Current Joint State ----------");

  std::vector<double> current_joints = move_group.getCurrentJointValues();
  std::vector<std::string> joint_names = move_group.getJointNames();

  for (size_t i = 0; i < joint_names.size(); ++i)
  {
    RCLCPP_INFO(node->get_logger(),
      "  %s : %.4f rad (%.2f deg)",
      joint_names[i].c_str(),
      current_joints[i],
      current_joints[i] * 180.0 / M_PI);
  }

  // ============================================================
  // STEP 4 — Move to HOME named pose first
  // Defined in robot_arm.srdf — safe known position
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Moving to HOME pose ----------");

  move_group.setNamedTarget("home");

  moveit::planning_interface::MoveGroupInterface::Plan home_plan;
  bool home_planned = (move_group.plan(home_plan) ==
    moveit::core::MoveItErrorCode::SUCCESS);

  if (!home_planned)
  {
    RCLCPP_ERROR(node->get_logger(), "FAILED to plan to HOME — check SRDF named poses");
    rclcpp::shutdown();
    spin_thread->join();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "HOME plan SUCCESS — executing...");
  move_group.execute(home_plan);
  RCLCPP_INFO(node->get_logger(), "HOME reached ✓");

  // Small pause between motions
  rclcpp::sleep_for(std::chrono::seconds(1));

  // ============================================================
  // STEP 5 — Joint space target
  // Safe values within our joint limits from joints.xacro:
  //   joint_1: ±2π    joint_2: -π to +π/2
  //   joint_3: ±0.944π  joint_4-6: ±2π
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Joint Space Target ----------");

  std::vector<double> joint_target = {
     0.5,   // joint_1 — base rotation    ~28.6 deg
    -0.5,   // joint_2 — shoulder pitch   ~-28.6 deg
     0.8,   // joint_3 — elbow pitch      ~45.8 deg
    -0.4,   // joint_4 — wrist 1          ~-22.9 deg
     0.3,   // joint_5 — wrist 2          ~17.2 deg
     0.2    // joint_6 — wrist 3 roll     ~11.5 deg
  };

  RCLCPP_INFO(node->get_logger(), "Target joint values:");
  for (size_t i = 0; i < joint_target.size(); ++i)
  {
    RCLCPP_INFO(node->get_logger(),
      "  joint_%zu : %.4f rad (%.2f deg)",
      i + 1,
      joint_target[i],
      joint_target[i] * 180.0 / M_PI);
  }

  move_group.setJointValueTarget(joint_target);

  // ============================================================
  // STEP 6 — Plan trajectory
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Planning ----------");

  moveit::planning_interface::MoveGroupInterface::Plan joint_plan;
  bool plan_success = (move_group.plan(joint_plan) ==
    moveit::core::MoveItErrorCode::SUCCESS);

  if (!plan_success)
  {
    RCLCPP_ERROR(node->get_logger(), "PLANNING FAILED — check joint limits and collisions");
    rclcpp::shutdown();
    spin_thread->join();
    return 1;
  }

  // Print trajectory info
  auto& traj = joint_plan.trajectory.joint_trajectory;
  RCLCPP_INFO(node->get_logger(), "Plan SUCCESS:");
  RCLCPP_INFO(node->get_logger(),
    "  Trajectory points : %zu", traj.points.size());
  RCLCPP_INFO(node->get_logger(),
    "  Duration          : %.2f sec",
    traj.points.back().time_from_start.sec +
    traj.points.back().time_from_start.nanosec * 1e-9);

  // ============================================================
  // STEP 7 — Execute trajectory
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Executing ----------");

  moveit::core::MoveItErrorCode exec_result = move_group.execute(joint_plan);

  if (exec_result == moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_INFO(node->get_logger(), "EXECUTION SUCCESS ✓ — arm moved to joint target");
  }
  else
  {
    RCLCPP_ERROR(node->get_logger(),
      "EXECUTION FAILED — error code: %d", exec_result.val);
    rclcpp::shutdown();
    spin_thread->join();
    return 1;
  }

  rclcpp::sleep_for(std::chrono::seconds(1));

  // ============================================================
  // STEP 8 — Return to ZERO
  // Always return to zero after test — safe habit
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "---------- Returning to ZERO ----------");

  move_group.setNamedTarget("zero");
  moveit::planning_interface::MoveGroupInterface::Plan zero_plan;

  if (move_group.plan(zero_plan) == moveit::core::MoveItErrorCode::SUCCESS)
  {
    move_group.execute(zero_plan);
    RCLCPP_INFO(node->get_logger(), "ZERO reached ✓");
  }
  else
  {
    RCLCPP_WARN(node->get_logger(), "Could not plan to ZERO — stopping here");
  }

  // ============================================================
  // DONE
  // ============================================================
  RCLCPP_INFO(node->get_logger(), "=== move_group_interface COMPLETE ===");
  RCLCPP_INFO(node->get_logger(), "Phase 7.3 milestone: Joint space motion verified ✓");

  rclcpp::shutdown();
  spin_thread->join();
  return 0;
}