// ============================================================
// PICK AND PLACE — Waypoint-based, robot_arm_control
// ROS 2 Jazzy + MoveIt 2 + Magnetic Gripper (DetachableJoint)
//
// gz-sim8 DetachableJoint behavior (from source):
//   attachRequested = true  (hardcoded default — joint fires tick 1)
//   isAttached      = false
//
// Problem: auto-attach on tick 1 snaps box to magnet_pad_link while
// arm is at HOME → box flies through the air.
//
// Fix: publish DETACH immediately at node startup to cancel the
// auto-attach, then publish ATTACH only after arm reaches AT_PICK.
//
// Workflow:
//   STARTUP  → publish DETACH (cancel auto-attach, box stays on table)
//   HOME     → arm goes to safe home pose
//   ABOVE_PICK → position over box
//   AT_PICK  → descend until pad touches box top
//   ATTACH   → publish ATTACH → joint creates fixed link (box moves with arm)
//   ABOVE_PICK → lift with box
//   ABOVE_PLACE → transit to place table
//   AT_PLACE → lower box onto place table surface
//   DETACH   → publish DETACH → joint removed (box rests on table)
//   ABOVE_PLACE → retract clear
//   HOME     → return home
//
// Measured poses (radians, from RViz Joints panel):
//   HOME:        [0.0, 0.123, 0.259, 0.891, -3.064, -0.708]  (gravity rest pose)
//   ABOVE_PICK:  [-0.777, 0.320, 0.280, 0.731, -3.176, -1.645]
//   AT_PICK:     [-0.777, 0.384, 0.375, 0.777, -3.176, -1.645]
//   ABOVE_PLACE: [+0.777, 0.320, 0.280, 0.731, -3.176, -1.645]
//   AT_PLACE:    [+0.777, 0.375, 0.375, 0.800, -3.176, -1.645]
// ============================================================

#include <memory>
#include <vector>
#include <string>
#include <thread>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

// ============================================================
// HELPER — Plan and Execute joint target
// ============================================================
bool planAndExecute(
  moveit::planning_interface::MoveGroupInterface& move_group,
  const rclcpp::Logger& logger,
  const std::string& label)
{
  RCLCPP_INFO(logger, "--- Planning: %s ---", label.c_str());

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (move_group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "[%s] PLANNING FAILED", label.c_str());
    return false;
  }

  auto& traj = plan.trajectory.joint_trajectory;
  RCLCPP_INFO(logger, "[%s] Plan OK — %zu pts, %.2f sec",
    label.c_str(), traj.points.size(),
    traj.points.back().time_from_start.sec +
    traj.points.back().time_from_start.nanosec * 1e-9);

  if (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(logger, "[%s] EXECUTION OK ✓", label.c_str());
    return true;
  }

  RCLCPP_ERROR(logger, "[%s] EXECUTION FAILED", label.c_str());
  return false;
}

// ============================================================
// HELPER — Move to named joint waypoint
// ============================================================
bool moveToJoints(
  moveit::planning_interface::MoveGroupInterface& arm,
  const rclcpp::Logger& logger,
  const std::string& label,
  const std::vector<double>& joints)
{
  arm.setJointValueTarget(joints);
  return planAndExecute(arm, logger, label);
}

// ============================================================
// HELPER — Add collision box to planning scene
// ============================================================
void addCollisionBox(
  moveit::planning_interface::PlanningSceneInterface& psi,
  const std::string& id,
  double x, double y, double z,
  double sx, double sy, double sz,
  const std::string& frame_id = "world")
{
  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;

  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {sx, sy, sz};

  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;

  obj.primitives.push_back(box);
  obj.primitive_poses.push_back(pose);
  psi.applyCollisionObject(obj);
}

// ============================================================
// HELPER — Publish gripper command N times with delay
// ============================================================
void publishGripper(
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub,
  const rclcpp::Logger& logger,
  const std::string& action,
  int times = 5,
  int delay_ms = 200)
{
  std_msgs::msg::Empty msg;
  for (int i = 0; i < times; ++i) {
    pub->publish(msg);
    rclcpp::sleep_for(std::chrono::milliseconds(delay_ms));
  }
  RCLCPP_INFO(logger, "Gripper %s sent ✓", action.c_str());
}

// ============================================================
// MAIN
// ============================================================
int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  node_options.parameter_overrides({
    rclcpp::Parameter("use_sim_time", true)
  });

  auto node = std::make_shared<rclcpp::Node>("pick_place_node", node_options);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  auto spin_thread = std::make_unique<std::thread>(
    [&executor]() { executor->spin(); });

  auto logger = node->get_logger();
  RCLCPP_INFO(logger, "=== pick_place_node started ===");

  // ============================================================
  // GRIPPER PUBLISHERS
  // ============================================================
  auto attach_pub = node->create_publisher<std_msgs::msg::Empty>(
    "/gripper_box_red_joint/attach", rclcpp::QoS(1).reliable());

  auto detach_pub = node->create_publisher<std_msgs::msg::Empty>(
    "/gripper_box_red_joint/detach", rclcpp::QoS(1).reliable());

  // ============================================================
  // STEP 0 — Cancel auto-attach immediately
  //
  // gz-sim8 DetachableJoint hardcodes attachRequested=true so the
  // joint fires on tick 1 regardless of SDF params. Publishing DETACH
  // right at startup resets isAttached=false before the arm moves,
  // keeping the box on the pick table where it belongs.
  //
  // Wait 2s first so the bridge + plugin are both subscribed before
  // we publish — if we publish before the gz transport subscriber is
  // ready the message is dropped and the box still launches.
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 0: Cancel auto-attach ==========");
  rclcpp::sleep_for(std::chrono::seconds(2));
  publishGripper(detach_pub, logger, "DETACH (cancel auto-attach)", 10, 100);
  RCLCPP_INFO(logger, "Box stays on pick table ✓");
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // WAYPOINTS
  // ============================================================
  const std::vector<double> HOME        = {0.0,    0.123, 0.259, 0.891, -3.064, -0.708};
  const std::vector<double> ABOVE_PICK  = {-0.777, 0.320, 0.280, 0.731, -3.176, -1.645};
  const std::vector<double> AT_PICK     = {-0.777, 0.354, 0.345, 0.777, -3.176, -1.645};
  const std::vector<double> ABOVE_PLACE = { 0.777, 0.320, 0.280, 0.731, -3.176, -1.645};
  const std::vector<double> AT_PLACE    = { 0.777, 0.345, 0.345, 0.800, -3.176, -1.645};

  // ============================================================
  // MOVEIT SETUP
  // ============================================================
  moveit::planning_interface::MoveGroupInterface arm(node, "arm");
  moveit::planning_interface::PlanningSceneInterface psi;

  arm.setPlanningTime(10.0);
  arm.setMaxVelocityScalingFactor(0.3);
  arm.setMaxAccelerationScalingFactor(0.2);
  arm.setNumPlanningAttempts(5);
  // Loosen joint goal tolerance so minor sim jitter doesn't abort execution
  arm.setGoalJointTolerance(0.01);     // 0.01 rad (~0.6 deg), default is 0.0001
  arm.setGoalPositionTolerance(0.005); // 5mm
  arm.setGoalOrientationTolerance(0.01);

  // ============================================================
  // PLANNING SCENE — collision objects
  // ============================================================
  addCollisionBox(psi, "pick_table",  0.46, -0.46, 0.540, 0.50, 0.50, 0.300);
  addCollisionBox(psi, "place_table", 0.46,  0.46, 0.540, 0.50, 0.50, 0.300);
  addCollisionBox(psi, "box_red",     0.40, -0.40, 0.740, 0.10, 0.10, 0.100);
  RCLCPP_INFO(logger, "Planning scene: tables + box_red added ✓");
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 1 — HOME
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 1: HOME ==========");
  if (!moveToJoints(arm, logger, "HOME", HOME)) {
    RCLCPP_ERROR(logger, "Cannot reach HOME — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  rclcpp::sleep_for(std::chrono::seconds(1));

  // ============================================================
  // STEP 2 — ABOVE_PICK
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 2: ABOVE_PICK ==========");
  if (!moveToJoints(arm, logger, "ABOVE_PICK", ABOVE_PICK)) {
    RCLCPP_ERROR(logger, "Cannot reach ABOVE_PICK — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 3 — AT_PICK (descend to box)
  // Remove pick_table + box_red from scene so descent isn't
  // blocked by collision checks (pad physically touches box here).
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 3: AT_PICK ==========");
  psi.removeCollisionObjects({"pick_table", "box_red"});
  rclcpp::sleep_for(std::chrono::milliseconds(300));

  if (!moveToJoints(arm, logger, "AT_PICK", AT_PICK)) {
    RCLCPP_ERROR(logger, "Cannot reach AT_PICK — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 4 — Activate magnet (Gazebo ATTACH)
  // Pad is now touching box top. Publish ATTACH to create the
  // DetachableJoint fixed link between magnet_pad_link and box_link.
  // Box will move with the arm from this point.
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 4: ATTACH magnet ==========");
  publishGripper(attach_pub, logger, "ATTACH", 5, 200);
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 5 — Attach box in MoveIt scene
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 5: Attach box in MoveIt ==========");
  arm.attachObject("box_red", "tool_flange",
    {"gripper_base_link", "magnet_pad_link",
     "wrist_1_link", "wrist_2_link", "wrist_2_cap_disc", "wrist_2_cap_ring",
     "wrist_3_link", "wrist_3_cap_disc", "wrist_3_cap_ring", "tool_flange"});
  psi.removeCollisionObjects({"box_red"});
  RCLCPP_INFO(logger, "Box attached in MoveIt ✓");
  rclcpp::sleep_for(std::chrono::milliseconds(700));

  // ============================================================
  // STEP 6 — Lift (back to ABOVE_PICK)
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 6: Lift ==========");
  if (!moveToJoints(arm, logger, "LIFT_TO_ABOVE_PICK", ABOVE_PICK)) {
    RCLCPP_ERROR(logger, "Cannot lift — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  addCollisionBox(psi, "pick_table", 0.46, -0.46, 0.540, 0.50, 0.50, 0.300);
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 7 — Transit to ABOVE_PLACE
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 7: ABOVE_PLACE ==========");
  if (!moveToJoints(arm, logger, "ABOVE_PLACE", ABOVE_PLACE)) {
    RCLCPP_ERROR(logger, "Cannot reach ABOVE_PLACE — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 8 — AT_PLACE (lower box onto place table)
  //
  // Order matters:
  //   1. Detach box from MoveIt FIRST — so the attached object no
  //      longer exists during execution monitoring. Without this,
  //      MoveIt sees the attached box_red entering the place_table
  //      volume and aborts execution mid-trajectory.
  //   2. Remove place_table from scene — so joint target planning
  //      doesn't reject the pose as colliding.
  //   3. Execute descent — clean path, no monitored collisions.
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 8: AT_PLACE ==========");

  // 8a — Detach box from MoveIt before descent
  //       (Gazebo joint still active — box still physically attached)
  arm.detachObject("box_red");
  RCLCPP_INFO(logger, "[AT_PLACE] MoveIt detach done (Gazebo joint still active) ✓");
  rclcpp::sleep_for(std::chrono::milliseconds(300));

  // 8b — Remove place_table + box_red from planning scene
  psi.removeCollisionObjects({"place_table", "box_red"});
  rclcpp::sleep_for(std::chrono::milliseconds(300));

  // 8c — Descend
  if (!moveToJoints(arm, logger, "AT_PLACE", AT_PLACE)) {
    RCLCPP_ERROR(logger, "Cannot reach AT_PLACE — aborting");
    rclcpp::shutdown(); spin_thread->join(); return 1;
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 9 — Deactivate magnet (Gazebo DETACH)
  // Arm is at AT_PLACE, box is resting on place table surface.
  // Publish DETACH to remove the Gazebo fixed joint — box stays put.
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 9: DETACH magnet ==========");
  publishGripper(detach_pub, logger, "DETACH", 5, 200);
  // Wait for physics impulse from joint release to damp out before moving
  rclcpp::sleep_for(std::chrono::seconds(1));

  // ============================================================
  // STEP 10 — Restore place_table + box_red in MoveIt scene
  // Box is now a free object on the place table.
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 10: Restore place scene ==========");
  addCollisionBox(psi, "box_red",     0.40,  0.40, 0.740, 0.10, 0.10, 0.100);
  addCollisionBox(psi, "place_table", 0.46,  0.46, 0.540, 0.50, 0.50, 0.300);
  RCLCPP_INFO(logger, "Place scene restored ✓");
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 11 — Retract to ABOVE_PLACE
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 11: Retract ==========");
  psi.removeCollisionObjects({"place_table", "box_red"});
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!moveToJoints(arm, logger, "RETRACT_ABOVE_PLACE", ABOVE_PLACE)) {
    RCLCPP_WARN(logger, "Retract failed — going directly home");
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // ============================================================
  // STEP 12 — HOME
  // ============================================================
  RCLCPP_INFO(logger, "========== STEP 12: HOME ==========");
  psi.removeCollisionObjects({"pick_table", "place_table", "box_red"});
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  moveToJoints(arm, logger, "HOME_RETURN", HOME);

  // Hold HOME for 5s so joints settle before node shuts down
  rclcpp::sleep_for(std::chrono::seconds(2));
  auto hold_start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - hold_start < std::chrono::seconds(5)) {
    arm.setJointValueTarget(HOME);
    arm.move();
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  // ============================================================
  // DONE
  // ============================================================
  RCLCPP_INFO(logger, "================================================");
  RCLCPP_INFO(logger, "=== PICK AND PLACE COMPLETE ✓                ===");
  RCLCPP_INFO(logger, "    box_red: pick table → place table          ");
  RCLCPP_INFO(logger, "================================================");

  rclcpp::shutdown();
  spin_thread->join();
  return 0;
}