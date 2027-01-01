#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/allowed_collision_matrix.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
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
#include <utility>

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
using Scene = moveit_msgs::srv::GetPlanningScene;
using Matrix = moveit_msgs::msg::AllowedCollisionMatrix;
const std::string kTable = "work_table";
const std::string kPart = "part_01";

moveit_msgs::msg::PlanningScene get_scene(const rclcpp::Client<Scene>::SharedPtr & client)
{
  auto request = std::make_shared<Scene::Request>();
  request->components.components = 4 | 16 | 128; // attached bodies, world geometry, ACM
  return call<Scene>(client, request)->scene;
}

void check_objects(const moveit_msgs::msg::PlanningScene & scene)
{
  std::set<std::string> world;
  for (const auto & object : scene.world.collision_objects) {
    world.insert(object.id);
  }
  for (const auto * id : {"work_table", "inspection_fixture", "pass_tray", "review_tray"}) {
    if (!world.count(id)) {
      throw std::runtime_error(std::string("Missing world object: ") + id);
    }
  }
  if (world.count(kPart) || world.count("test_block")) {
    throw std::runtime_error("Duplicate world part or test_block present");
  }
  const auto & attached = scene.robot_state.attached_collision_objects;
  if (attached.size() != 1 || attached.front().link_name != kTool ||
      attached.front().object.id != kPart) {
    throw std::runtime_error("Expected exactly part_01 attached to tool_link");
  }
  std::set<std::string> touch(attached.front().touch_links.begin(),
                              attached.front().touch_links.end());
  touch.erase(kTool);  // attached parent link may be included implicitly
  const std::set<std::string> required{"gripper_left_finger_link", "gripper_right_finger_link"};
  if (touch != required) {
    throw std::runtime_error("Unexpected touch_links; inspect attachment before lift");
  }
}

std::map<std::string, bool> defaults(const Matrix & m)
{
  if (m.default_entry_names.size() != m.default_entry_values.size()) {
    throw std::runtime_error("Malformed ACM defaults");
  }
  std::map<std::string, bool> out;
  for (std::size_t i = 0; i < m.default_entry_names.size(); ++i) {
    if (!out.emplace(m.default_entry_names[i], m.default_entry_values[i]).second) {
      throw std::runtime_error("Duplicated ACM default name");
    }
  }
  return out;
}

void validate_matrix(const Matrix & m)
{
  const auto n = m.entry_names.size();
  if (n == 0 || m.entry_values.size() != n ||
      std::set<std::string>(m.entry_names.begin(), m.entry_names.end()).size() != n) {
    throw std::runtime_error("Missing or malformed ACM; refusing to edit");
  }
  for (const auto & row : m.entry_values) {
    if (row.enabled.size() != n) {
      throw std::runtime_error("Non-square ACM");
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j < n; ++j) {
      if (m.entry_values[i].enabled[j] != m.entry_values[j].enabled[i]) {
        throw std::runtime_error("Non-symmetric ACM");
      }
    }
  }
  (void)defaults(m);
}

bool allowed(const Matrix & m, const std::string & a, const std::string & b)
{
  const auto ia = std::find(m.entry_names.begin(), m.entry_names.end(), a);
  const auto ib = std::find(m.entry_names.begin(), m.entry_names.end(), b);
  if (ia != m.entry_names.end() && ib != m.entry_names.end()) {
    return m.entry_values[ia - m.entry_names.begin()].enabled[ib - m.entry_names.begin()];
  }
  const auto d = defaults(m);
  const auto da = d.find(a), db = d.find(b);
  if (da != d.end() && db != d.end()) return da->second && db->second;
  if (da != d.end()) return da->second;
  if (db != d.end()) return db->second;
  return false;
}

bool same_matrix(const Matrix & a, const Matrix & b)
{
  validate_matrix(a);
  validate_matrix(b);
  const std::set<std::string> an(a.entry_names.begin(), a.entry_names.end());
  const std::set<std::string> bn(b.entry_names.begin(), b.entry_names.end());
  if (an != bn || defaults(a) != defaults(b)) return false;
  for (const auto & i : an) {
    for (const auto & j : an) {
      if (allowed(a, i, j) != allowed(b, i, j)) return false;
    }
  }
  return true;
}

// This node does not write the ACM or modify any collision object.
void check_strict_scene(const moveit_msgs::msg::PlanningScene & scene)
{
  check_objects(scene);
  const auto & matrix = scene.allowed_collision_matrix;
  validate_matrix(matrix);
  for (const auto * name : {"work_table", "inspection_fixture", "pass_tray", "review_tray"}) {
    if (allowed(matrix, kPart, name)) {
      throw std::runtime_error(std::string("Unexpected allowed part/support collision: ") + name);
    }
  }
}

Eigen::Isometry3d pose_transform(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x,
                                 pose.orientation.y, pose.orientation.z);
  if (!position.allFinite() || !orientation.coeffs().allFinite() ||
      std::abs(orientation.norm() - 1.0) > 0.001) {
    throw std::runtime_error("Invalid object pose in Planning Scene");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = position;
  result.linear() = orientation.normalized().toRotationMatrix();
  return result;
}

Eigen::Vector3d destination_center(
  const moveit_msgs::msg::PlanningScene & scene, const std::string & target)
{
  for (const auto & object : scene.world.collision_objects) {
    if (object.id != target) continue;
    if (object.header.frame_id != kBase || object.primitives.size() != 1 ||
        object.primitives.front().type != 1 ||  // BOX
        object.primitives.front().dimensions.size() != 3 ||
        object.primitive_poses.size() != 1) {
      throw std::runtime_error("Destination must have one box in base_link");
    }
    for (const double dimension : object.primitives.front().dimensions) {
      if (!std::isfinite(dimension) || dimension <= 0.0) {
        throw std::runtime_error("Invalid box geometry");
      }
    }
    const Eigen::Isometry3d box = pose_transform(object.pose) *
      pose_transform(object.primitive_poses.front());
    const Eigen::Vector3d center = box.translation();
    if (center.x() < 0.1 || center.x() > 0.9 || center.y() < 0.6 ||
        center.y() > 1.3 || center.z() < 0.15 || center.z() > 0.25) {
      throw std::runtime_error("Destination outside expected workcell");
    }
    return center;
  }
  throw std::runtime_error("Destination not found in Planning Scene");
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

moveit_msgs::msg::RobotState state_diff(const Values & joints, double finger)
{
  moveit_msgs::msg::RobotState state;
  state.is_diff = true;
  state.joint_state.name = kJoints;
  for (const auto & name : kJoints) {
    state.joint_state.position.push_back(joints.at(name));
  }
  state.joint_state.name.push_back(kFinger);
  state.joint_state.position.push_back(finger);
  return state;
}

Validity::Response::SharedPtr validity(const rclcpp::Client<Validity>::SharedPtr & client,
  const Values & joints, double finger)
{
  auto request = std::make_shared<Validity::Request>();
  request->robot_state = state_diff(joints, finger);
  request->group_name = "";
  return call<Validity>(client, request);
}

void check_validity(const rclcpp::Client<Validity>::SharedPtr & client,
  const Values & joints, double finger, std::size_t waypoint)
{
  if (!validity(client, joints, finger)->valid) {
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
  const std::string target = node->get_parameter("target").as_string();
  if (target != "inspection_fixture" && target != "pass_tray" && target != "review_tray") {
    throw std::runtime_error("target must be inspection_fixture, pass_tray or review_tray");
  }
  const Eigen::Quaterniond downward(0.0, 1.0, 0.0, 0.0);
  const Eigen::Vector3d offset(0.0, 0.0, kOffset);
  auto scene_client = node->create_client<Scene>("/get_planning_scene");
  auto validity_client = node->create_client<Validity>("/check_state_validity");
  const auto scene = get_scene(scene_client);
  check_strict_scene(scene);
  const auto destination = destination_center(scene, target);
  RCLCPP_INFO(logger, "WORKCELL CHECK: 4 required world objects; part_01 attached to tool_link; strict ACM");
  RCLCPP_INFO(logger, "DESTINATION: %s; center=[%.6f, %.6f, %.6f] m",
    target.c_str(), destination.x(), destination.y(), destination.z());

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
  if (!std::isfinite(finger) || std::abs(finger - 0.019) > 0.001) {
    throw std::runtime_error("Expected gripper position 0.019 m before transfer");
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
  const Eigen::Vector3d nominal_start(start_tcp.x(), start_tcp.y(), 0.38);
  verify_tcp(logger, *current, nominal_start, downward, "START");
  Eigen::Vector3d goal = destination;
  goal.z() = start_tcp.z();
  const Eigen::Vector3d nominal_goal(goal.x(), goal.y(), 0.38);
  const Eigen::Vector3d displacement = goal - start_tcp;
  const double distance = displacement.norm();
  if (!std::isfinite(distance) || distance < 0.005 || distance > 0.8) {
    throw std::runtime_error("Invalid transfer distance (already at target or too far)");
  }
  const Eigen::Vector3d direction = displacement / distance;
  // Hold the actual transport height and orientation throughout horizontal motion.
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
  RCLCPP_INFO(logger, "TARGET TCP: [%.6f, %.6f, %.6f] m, transfer=%.3f mm",
    goal.x(), goal.y(), goal.z(), distance * 1000.0);
  check_validity(validity_client, start, finger, 0);

  arm.setPoseReferenceFrame(kBase);
  if (!arm.setEndEffectorLink(kTool)) {
    throw std::runtime_error("Cannot select tool_link as end-effector");
  }
  arm.setStartState(state_diff(start, finger)); // retain attached part in server scene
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

  double max_lateral = 0.0, max_jump = 0.0, max_angle = 0.0, max_height_error = 0.0, prev_progress = 0.0;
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
    const Eigen::Vector3d delta = tcp - start_tcp;
    const double progress = delta.dot(direction);
    const double lateral = (delta - progress * direction).norm();
    const double height_error = std::abs(tcp.z() - start_tcp.z());
    const double angle = orientation.angularDistance(Eigen::Quaterniond(tool.rotation()));
    if (!tcp.allFinite() || !std::isfinite(angle) || lateral > 0.003 ||
        height_error > 0.003 || angle > 0.002 || progress < prev_progress - 0.0005 ||
        progress < -0.002 || progress > distance + 0.002) {
      throw std::runtime_error("Cartesian waypoint deviates from horizontal transfer");
    }
    max_lateral = std::max(max_lateral, lateral);
    max_height_error = std::max(max_height_error, height_error);
    max_angle = std::max(max_angle, angle);
    prev_progress = progress;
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
  RCLCPP_INFO(logger, "HORIZONTAL PATH: max_line_error=%.3f mm, max_height_error=%.3f mm, max_angle=%.6f rad, max_joint_step=%.6f rad",
    max_lateral * 1000.0, max_height_error * 1000.0, max_angle, max_jump);
  check_validity(validity_client, previous, finger, checked);
  RCLCPP_INFO(logger, "STRICT GOAL VALID: original ACM, attached part included");

  if (execute) {
    const auto pre_scene = get_scene(scene_client);
    check_strict_scene(pre_scene);
    if (!same_matrix(pre_scene.allowed_collision_matrix, scene.allowed_collision_matrix) ||
        (destination_center(pre_scene, target) - destination).norm() > 0.00001) {
      throw std::runtime_error("Scene settings changed after planning; refusing motion");
    }
    const auto before = arm.getCurrentState(5.0);
    if (!before || max_error(first, arm_values(*before)) > kStartTol ||
        !std::isfinite(before->getVariablePosition(kFinger)) ||
        std::abs(before->getVariablePosition(kFinger) - finger) > 0.001) {
      throw std::runtime_error("Robot state changed after planning; execution refused");
    }
    verify_tcp(logger, *before, start_tcp, orientation, "PRE-EXECUTION");
    check_validity(validity_client, arm_values(*before), before->getVariablePosition(kFinger), 0);
    RCLCPP_INFO(logger, "EXECUTING COMPLETE CARTESIAN TRANSFER");
    if (!static_cast<bool>(arm.execute(trajectory))) {
      throw std::runtime_error("Cartesian transfer execution failed");
    }
    const auto measured = arm.getCurrentState(5.0);
    if (!measured) {
      throw std::runtime_error("Measured state unavailable");
    }
    const auto final_scene = get_scene(scene_client);
    check_strict_scene(final_scene);
    if (!same_matrix(final_scene.allowed_collision_matrix, scene.allowed_collision_matrix)) {
      throw std::runtime_error("ACM changed during transfer");
    }
    const double measured_finger = measured->getVariablePosition(kFinger);
    if (!std::isfinite(measured_finger) || std::abs(measured_finger - finger) > 0.001) {
      throw std::runtime_error("Gripper position changed during transfer");
    }
    check_validity(validity_client, arm_values(*measured), measured_finger, checked);
    RCLCPP_INFO(logger, "STRICT CURRENT STATE VALID: original ACM unchanged");
    verify_tcp(logger, *measured, goal, orientation, "MEASURED");
    verify_tcp(logger, *measured, nominal_goal, downward, "MEASURED NOMINAL");
    RCLCPP_INFO(logger, "TRANSFER EXECUTION SUCCESS");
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
    "arm_transfer_test", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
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
