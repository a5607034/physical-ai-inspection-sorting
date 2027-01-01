#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#endif
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using namespace std::chrono_literals;

namespace
{
const std::vector<std::string> kJoints{
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
const std::string kBase = "base_link";
const std::string kTool = "tool_link";
const std::string kGripper = "gripper_base_link";
const std::string kFinger = "gripper_left_finger_joint";
constexpr double kOffset = 0.06;
constexpr double kStartTol = 0.005;
constexpr double kTcpTol = 0.005;  // metres
constexpr double kAngleTol = 0.02; // radians
using Values = std::map<std::string, double>;

Values make_values(const std::vector<std::string> & names, const std::vector<double> & positions)
{
  if (names.size() != positions.size()) {
    throw std::runtime_error("Invalid joint state sizes");
  }
  Values values;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (!std::isfinite(positions[i]) || !values.emplace(names[i], positions[i]).second) {
      throw std::runtime_error("Invalid or duplicated joint " + names[i]);
    }
  }
  return values;
}
Values arm_values(const moveit::core::RobotState & state)
{
  Values values;
  for (const auto & joint : kJoints) {
    values[joint] = state.getVariablePosition(joint);
    if (!std::isfinite(values[joint])) {
      throw std::runtime_error("Non-finite current joint state");
    }
  }
  return values;
}
double max_error(const Values & expected, const Values & observed)
{
  double error = 0.0;
  for (const auto & [name, value] : expected) {
    error = std::max(error, std::abs(value - observed.at(name)));
  }
  return error;
}

template <typename ServiceT>
typename ServiceT::Response::SharedPtr call(
  const typename rclcpp::Client<ServiceT>::SharedPtr & client,
  const typename ServiceT::Request::SharedPtr & request)
{
  if (!client->wait_for_service(10s)) {
    throw std::runtime_error(std::string("Service unavailable: ") + client->get_service_name());
  }
  auto future = client->async_send_request(request);
  if (future.wait_for(10s) != std::future_status::ready) {
    throw std::runtime_error(std::string("Service timed out: ") + client->get_service_name());
  }
  return future.get();
}
void check_scene(
  const rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr & client)
{
  using Scene = moveit_msgs::srv::GetPlanningScene;
  auto request = std::make_shared<Scene::Request>();
  request->components.components = 16 | 4;  // WORLD_OBJECT_GEOMETRY | ROBOT_STATE_ATTACHED_OBJECTS
  const auto result = call<Scene>(client, request);
  if (!result->scene.robot_state.attached_collision_objects.empty()) {
    throw std::runtime_error("This descent test requires no attached object");
  }
  std::set<std::string> ids;
  for (const auto & object : result->scene.world.collision_objects) {
    ids.insert(object.id);
  }
  for (const auto * id : {"work_table", "part_01", "inspection_fixture", "pass_tray", "review_tray"}) {
    if (!ids.count(id)) {
      throw std::runtime_error(std::string("Missing workcell object: ") + id);
    }
  }
  if (ids.count("test_block")) {
    throw std::runtime_error("Remove test_block before this test");
  }
}

Eigen::Isometry3d tool_transform(moveit::core::RobotState & state)
{
  state.update();
  return state.getGlobalLinkTransform(kBase).inverse() * state.getGlobalLinkTransform(kTool);
}

void verify_tcp(
  const rclcpp::Logger & logger, moveit::core::RobotState & state,
  const Eigen::Vector3d & goal, const Eigen::Quaterniond & orientation, const char * label)
{
  const Eigen::Isometry3d transform = tool_transform(state);
  const Eigen::Vector3d tcp = transform * Eigen::Vector3d(0.0, 0.0, kOffset);
  const Eigen::Quaterniond actual(transform.rotation());
  const double error = (tcp - goal).norm();
  const double angle = orientation.angularDistance(actual);
  RCLCPP_INFO(logger, "%s TCP: [%.6f, %.6f, %.6f] m, error=%.6f m, angle_error=%.6f rad",
    label, tcp.x(), tcp.y(), tcp.z(), error, angle);
  if (!std::isfinite(error) || !std::isfinite(angle) || error > kTcpTol || angle > kAngleTol) {
    throw std::runtime_error(std::string(label) + " TCP pose error exceeds tolerance");
  }
}

// Support both MoveGroupInterface signatures, depending on installed MoveIt version.
// Older versions take an additional jump_threshold argument. We check absolute
// joint increments independently, including on versions where it is ignored.
template <typename Arm>
auto cartesian(Arm & arm, const std::vector<geometry_msgs::msg::Pose> & waypoints,
  moveit_msgs::msg::RobotTrajectory & trajectory, moveit_msgs::msg::MoveItErrorCodes & code, int)
  -> decltype(arm.computeCartesianPath(waypoints, 0.005, trajectory, true, &code))
{
  return arm.computeCartesianPath(waypoints, 0.005, trajectory, true, &code);
}

template <typename Arm>
auto cartesian(Arm & arm, const std::vector<geometry_msgs::msg::Pose> & waypoints,
  moveit_msgs::msg::RobotTrajectory & trajectory, moveit_msgs::msg::MoveItErrorCodes & code, long)
  -> decltype(arm.computeCartesianPath(waypoints, 0.005, 0.0, trajectory, true, &code))
{
  return arm.computeCartesianPath(waypoints, 0.005, 0.0, trajectory, true, &code);
}

using Validity = moveit_msgs::srv::GetStateValidity;

void check_validity(const rclcpp::Client<Validity>::SharedPtr & client,
  const Values & joints, double finger, std::size_t waypoint)
{
  auto request = std::make_shared<Validity::Request>();
  request->robot_state.is_diff = true;
  request->robot_state.joint_state.name = kJoints;
  for (const auto & name : kJoints) {
    request->robot_state.joint_state.position.push_back(joints.at(name));
  }
  request->robot_state.joint_state.name.push_back(kFinger);
  request->robot_state.joint_state.position.push_back(finger);
  request->group_name = "";  // whole robot, not just arm
  if (!call<Validity>(client, request)->valid) {
    throw std::runtime_error("Collision/state validity rejected at waypoint " +
      std::to_string(waypoint));
  }
}

void stretch_timing(moveit_msgs::msg::RobotTrajectory & trajectory)
{
  // Preserve all positions; stretch existing time parameterization by 3x.
  // This is conservative even if the installed Cartesian service ignores the
  // requested MoveGroup velocity scaling; it is not a certified speed limit.
  constexpr std::int64_t scale = 3;
  constexpr std::int64_t billion = 1000000000LL;
  std::int64_t previous = -1;
  for (auto & point : trajectory.joint_trajectory.points) {
    auto & time = point.time_from_start;
    const std::int64_t ns = std::int64_t(time.sec) * billion + time.nanosec;
    if (ns < 0 || ns <= previous || ns > 300LL * billion || time.nanosec >= billion) {
      throw std::runtime_error("Missing/non-increasing/invalid Cartesian trajectory timing");
    }
    previous = ns;
    const auto longer = ns * scale;
    time.sec = static_cast<std::int32_t>(longer / billion);
    time.nanosec = static_cast<std::uint32_t>(longer % billion);
    for (auto * values : {&point.velocities, &point.accelerations}) {
      if (!values->empty() && values->size() != kJoints.size()) {
        throw std::runtime_error("Invalid trajectory derivative size");
      }
      const double divisor = values == &point.velocities ? scale : scale * scale;
      for (auto & value : *values) {
        if (!std::isfinite(value)) {
          throw std::runtime_error("Non-finite trajectory derivative");
        }
        value /= divisor;
      }
    }
    if (!point.effort.empty()) {
      throw std::runtime_error("Unexpected effort trajectory for position controller");
    }
  }
  if (previous <= 0) {
    throw std::runtime_error("Cartesian trajectory duration is zero");
  }
}

void run(const rclcpp::Node::SharedPtr & node)
{
  const auto logger = node->get_logger();
  const bool execute = node->get_parameter("execute_motion").as_bool();
  const double target_z = node->get_parameter("tcp_z").as_double();
  const Eigen::Vector3d nominal_start(0.23, 1.00, 0.38);
  const Eigen::Vector3d nominal_goal(0.23, 1.00, target_z);
  const Eigen::Quaterniond downward(0.0, 1.0, 0.0, 0.0);
  const Eigen::Vector3d offset(0.0, 0.0, kOffset);
  if (!std::isfinite(target_z) || target_z < 0.25 || target_z > 0.37) {
    throw std::runtime_error("tcp_z must be within [0.25, 0.37] m for this descent test");
  }

  using Scene = moveit_msgs::srv::GetPlanningScene;
  auto scene_client = node->create_client<Scene>("/get_planning_scene");
  auto validity_client = node->create_client<Validity>("/check_state_validity");
  check_scene(scene_client);
  RCLCPP_INFO(logger, "WORKCELL CHECK: 5 required objects present; no test_block or attached object");

  MoveGroup arm(node, "arm");
  const auto model = arm.getRobotModel();
  const auto * group = model->getJointModelGroup("arm");
  const std::set<std::string> expected(kJoints.begin(), kJoints.end());
  if (!group ||
      std::set<std::string>(group->getVariableNames().begin(), group->getVariableNames().end()) != expected ||
      !model->getLinkModel(kBase) || !model->getLinkModel(kTool) ||
      !model->getLinkModel(kGripper) ||
      std::find(model->getVariableNames().begin(), model->getVariableNames().end(), kFinger) ==
        model->getVariableNames().end()) {
    throw std::runtime_error("Unexpected robot model or planning group");
  }
  const auto current = arm.getCurrentState(5.0);
  if (!current) {
    throw std::runtime_error("Cannot obtain current robot state");
  }
  const auto start = arm_values(*current);
  const double finger = current->getVariablePosition(kFinger);
  if (!std::isfinite(finger) || std::abs(finger) > 0.001) {
    throw std::runtime_error("Open the gripper before this descent test");
  }
  current->update();
  const Eigen::Isometry3d tool_to_gripper =
    current->getGlobalLinkTransform(kTool).inverse() * current->getGlobalLinkTransform(kGripper);
  if (tool_to_gripper.translation().norm() > 1e-6 ||
      Eigen::AngleAxisd(tool_to_gripper.rotation()).angle() > 1e-6) {
    throw std::runtime_error("tool_link and gripper_base_link not coincident; revise TCP offset");
  }

  const Eigen::Isometry3d start_tool = tool_transform(*current);
  const Eigen::Vector3d start_tcp = start_tool * offset;
  const Eigen::Quaterniond orientation(start_tool.rotation());
  verify_tcp(logger, *current, nominal_start, downward, "START");
  if (start_tcp.z() - target_z < 0.005) {
    throw std::runtime_error("Target is not below approach position by at least 5 mm");
  }

  // Hold the actual X/Y and orientation, not rounded nominal coordinates.
  // Fixed orientation makes the tool_link and TCP translations identical.
  Eigen::Vector3d goal = start_tcp;
  goal.z() = target_z;
  const Eigen::Vector3d target_tool = goal - orientation * offset;
  geometry_msgs::msg::Pose pose;
  pose.position.x = target_tool.x();
  pose.position.y = target_tool.y();
  pose.position.z = target_tool.z();
  pose.orientation.x = orientation.x();
  pose.orientation.y = orientation.y();
  pose.orientation.z = orientation.z();
  pose.orientation.w = orientation.w();
  RCLCPP_INFO(logger, "Mode: %s", execute ? "EXECUTE" : "PLAN ONLY");
  RCLCPP_INFO(logger, "TARGET TCP: [%.6f, %.6f, %.6f] m, descent=%.3f mm",
    goal.x(), goal.y(), goal.z(), (start_tcp.z() - goal.z()) * 1000.0);
  check_validity(validity_client, start, finger, 0);

  arm.setPoseReferenceFrame(kBase);
  if (!arm.setEndEffectorLink(kTool)) {
    throw std::runtime_error("Cannot select tool_link as end-effector");
  }
  arm.setStartState(*current);
  arm.setMaxVelocityScalingFactor(0.1);
  arm.setMaxAccelerationScalingFactor(0.1);
  moveit_msgs::msg::RobotTrajectory trajectory;
  moveit_msgs::msg::MoveItErrorCodes code;
  const auto begin = std::chrono::steady_clock::now();
  const double fraction = cartesian(arm, {pose}, trajectory, code, 0);
  const double planning_wall = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - begin).count();
  RCLCPP_INFO(logger, "CARTESIAN FRACTION: %.6f (%.2f%%), error_code=%d, wall=%.3f s",
    fraction, fraction * 100.0, code.val, planning_wall);
  if (!std::isfinite(fraction) || fraction < 1.0 - 1e-9 ||
      code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    throw std::runtime_error("Incomplete/failed Cartesian path; no execution");
  }

  const auto & joint_trajectory = trajectory.joint_trajectory;
  if (joint_trajectory.points.size() < 2 || !trajectory.multi_dof_joint_trajectory.points.empty() ||
      std::set<std::string>(joint_trajectory.joint_names.begin(),
        joint_trajectory.joint_names.end()) != expected) {
    throw std::runtime_error("Invalid returned Cartesian trajectory");
  }
  const auto first = make_values(joint_trajectory.joint_names,
    joint_trajectory.points.front().positions);
  if (max_error(start, first) > kStartTol) {
    throw std::runtime_error("Trajectory does not begin at current state");
  }

  double max_lateral = 0.0, max_jump = 0.0, max_angle = 0.0, prev_z = start_tcp.z();
  Values previous = start;
  moveit::core::RobotState state(*current);
  std::size_t checked = 0;
  for (const auto & point : joint_trajectory.points) {
    const auto values = make_values(joint_trajectory.joint_names, point.positions);
    max_jump = std::max(max_jump, max_error(previous, values));
    if (max_jump > 0.10) {
      throw std::runtime_error("Excessive joint change between Cartesian trajectory points");
    }
    for (const auto & name : kJoints) {
      state.setVariablePosition(name, values.at(name));
    }
    state.update();
    if (!state.satisfiesBounds(group)) {
      throw std::runtime_error("Cartesian trajectory exceeds joint limits");
    }
    const Eigen::Isometry3d tool = tool_transform(state);
    const Eigen::Vector3d tcp = tool * offset;
    const double lateral = std::hypot(tcp.x() - start_tcp.x(), tcp.y() - start_tcp.y());
    const double angle = orientation.angularDistance(Eigen::Quaterniond(tool.rotation()));
    if (!tcp.allFinite() || !std::isfinite(angle) || lateral > 0.003 || angle > kAngleTol ||
        tcp.z() > prev_z + 0.001 ||
        tcp.z() < goal.z() - 0.002 || tcp.z() > start_tcp.z() + 0.002) {
      throw std::runtime_error("Cartesian waypoint deviates from vertical descent");
    }
    max_lateral = std::max(max_lateral, lateral);
    max_angle = std::max(max_angle, angle);
    prev_z = tcp.z();
    previous = values;
    // Also check each returned post-timing waypoint against the MoveIt scene.
    check_validity(validity_client, values, finger, ++checked);
  }
  verify_tcp(logger, state, goal, orientation, "PLANNED");
  verify_tcp(logger, state, nominal_goal, downward, "NOMINAL GOAL");
  stretch_timing(trajectory);
  const auto & d = joint_trajectory.points.back().time_from_start;
  RCLCPP_INFO(logger, "PATH VALIDATED: points=%zu, valid_states=%zu/%zu, duration=%.3f s",
    joint_trajectory.points.size(), checked, joint_trajectory.points.size(),
    d.sec + d.nanosec * 1e-9);
  RCLCPP_INFO(logger, "VERTICAL PATH: max_lateral=%.3f mm, max_angle=%.6f rad, max_joint_step=%.6f rad",
    max_lateral * 1000.0, max_angle, max_jump);

  if (execute) {
    check_scene(scene_client);
    const auto before = arm.getCurrentState(5.0);
    if (!before || max_error(first, arm_values(*before)) > kStartTol ||
        !std::isfinite(before->getVariablePosition(kFinger)) ||
        std::abs(before->getVariablePosition(kFinger) - finger) > 0.001) {
      throw std::runtime_error("Robot state changed after planning; execution refused");
    }
    verify_tcp(logger, *before, start_tcp, orientation, "PRE-EXECUTION");
    RCLCPP_INFO(logger, "EXECUTING COMPLETE CARTESIAN TRAJECTORY");
    if (!static_cast<bool>(arm.execute(trajectory))) {
      throw std::runtime_error("Cartesian trajectory execution failed");
    }
    const auto measured = arm.getCurrentState(5.0);
    if (!measured) {
      throw std::runtime_error("Measured state unavailable");
    }
    verify_tcp(logger, *measured, goal, orientation, "MEASURED");
    verify_tcp(logger, *measured, nominal_goal, downward, "MEASURED NOMINAL");
    RCLCPP_INFO(logger, "CARTESIAN EXECUTION SUCCESS");
  } else {
    RCLCPP_INFO(logger, "PLAN ONLY: no trajectory sent for execution");
  }
  RCLCPP_INFO(logger, "TEST COMPLETE");
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "arm_cartesian_test", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });
  int status = 0;
  try {
    run(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  executor.cancel();
  spinner.join();
  executor.remove_node(node);
  rclcpp::shutdown();
  return status;
}
