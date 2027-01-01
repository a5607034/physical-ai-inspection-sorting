#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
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
constexpr double kJointTol = 0.001;
constexpr double kStartTol = 0.01;
constexpr double kTcpTol = 0.005;  // metres
constexpr double kAngleTol = 0.02; // radians
using Values = std::map<std::string, double>;

template <typename Plan>
auto joint_trajectory(const Plan & plan, int)
  -> decltype((plan.trajectory_.joint_trajectory))
{
  return plan.trajectory_.joint_trajectory;
}

template <typename Plan>
auto joint_trajectory(const Plan & plan, long)
  -> decltype((plan.trajectory.joint_trajectory))
{
  return plan.trajectory.joint_trajectory;
}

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
    throw std::runtime_error("Required MoveIt service not available");
  }
  auto future = client->async_send_request(request);
  if (future.wait_for(10s) != std::future_status::ready) {
    throw std::runtime_error("MoveIt service request timed out");
  }
  return future.get();
}
void check_scene(
  const rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr & client)
{
  using Scene = moveit_msgs::srv::GetPlanningScene;
  auto request = std::make_shared<Scene::Request>();
  request->components.components = 16;  // WORLD_OBJECT_GEOMETRY
  const auto result = call<Scene>(client, request);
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

void run(const rclcpp::Node::SharedPtr & node)
{
  const auto logger = node->get_logger();
  const Eigen::Vector3d target_tcp(
    node->get_parameter("tcp_x").as_double(),
    node->get_parameter("tcp_y").as_double(),
    node->get_parameter("tcp_z").as_double());
  if (!target_tcp.allFinite()) {
    throw std::runtime_error("Invalid TCP coordinate");
  }
  const bool execute = node->get_parameter("execute_motion").as_bool();

  using IK = moveit_msgs::srv::GetPositionIK;
  using Scene = moveit_msgs::srv::GetPlanningScene;
  auto ik_client = node->create_client<IK>("/compute_ik");
  auto scene_client = node->create_client<Scene>("/get_planning_scene");
  check_scene(scene_client);
  RCLCPP_INFO(logger, "WORKCELL CHECK: 5 objects present, test_block absent");

  MoveGroup arm(node, "arm");
  const auto model = arm.getRobotModel();
  const auto * group = model->getJointModelGroup("arm");
  const std::set<std::string> expected(kJoints.begin(), kJoints.end());
  if (!group || std::set<std::string>(group->getVariableNames().begin(),
      group->getVariableNames().end()) != expected ||
      !model->getLinkModel(kBase) || !model->getLinkModel(kTool) ||
      !model->getLinkModel(kGripper) ||
      std::find(model->getVariableNames().begin(), model->getVariableNames().end(), kFinger)
        == model->getVariableNames().end()) {
    throw std::runtime_error("Unexpected robot model or planning group");
  }
  const auto current = arm.getCurrentState(5.0);
  if (!current) {
    throw std::runtime_error("Cannot obtain current robot state");
  }
  if (std::abs(current->getVariablePosition(kFinger)) > 0.001) {
    throw std::runtime_error("Open the gripper before testing the approach pose");
  }
  current->update();
  const Eigen::Isometry3d tool_to_gripper =
    current->getGlobalLinkTransform(kTool).inverse() * current->getGlobalLinkTransform(kGripper);
  if (tool_to_gripper.translation().norm() > 1e-6 ||
      Eigen::AngleAxisd(tool_to_gripper.rotation()).angle() > 1e-6) {
    throw std::runtime_error("tool_link and gripper_base_link are not coincident; revise TCP offset");
  }

  // Gripper +Z points down in base_link, by rotation PI about X.
  const Eigen::Quaterniond orientation(0.0, 1.0, 0.0, 0.0);  // w,x,y,z
  const Eigen::Vector3d target_tool = target_tcp - orientation * Eigen::Vector3d(0.0, 0.0, kOffset);
  RCLCPP_INFO(logger, "Mode: %s", execute ? "EXECUTE" : "PLAN ONLY");
  RCLCPP_INFO(logger, "Target TCP [%.3f, %.3f, %.3f] m; tool_link [%.3f, %.3f, %.3f] m",
    target_tcp.x(), target_tcp.y(), target_tcp.z(),
    target_tool.x(), target_tool.y(), target_tool.z());

  auto request = std::make_shared<IK::Request>();
  auto & ik = request->ik_request;
  ik.group_name = "arm";
  ik.ik_link_name = kTool;
  ik.avoid_collisions = true;
  ik.timeout.sec = 3;
  ik.robot_state.is_diff = true;
  ik.robot_state.joint_state.name = kJoints;
  const auto start = arm_values(*current);
  for (const auto & joint : kJoints) {
    ik.robot_state.joint_state.position.push_back(start.at(joint));
  }
  ik.pose_stamped.header.frame_id = kBase;
  auto & pose = ik.pose_stamped.pose;
  pose.position.x = target_tool.x();
  pose.position.y = target_tool.y();
  pose.position.z = target_tool.z();
  pose.orientation.x = orientation.x();
  pose.orientation.y = orientation.y();
  pose.orientation.z = orientation.z();
  pose.orientation.w = orientation.w();

  auto result = call<IK>(ik_client, request);
  if (result->error_code.val != 1) {
    // Pose A is close to the workcell. It is only an IK seed, not a motion start.
    const auto seed = node->get_parameter("fallback_ik_seed").as_double_array();
    if (seed.size() != kJoints.size()) {
      throw std::runtime_error("Invalid fallback IK seed");
    }
    RCLCPP_WARN(logger, "IK from current seed failed (%d); retry with pose A seed",
      result->error_code.val);
    ik.robot_state.joint_state.position = seed;
    result = call<IK>(ik_client, request);
  }
  if (result->error_code.val != 1) {
    throw std::runtime_error("Collision-aware IK failed, error " +
      std::to_string(result->error_code.val));
  }
  const auto solved = make_values(
    result->solution.joint_state.name, result->solution.joint_state.position);
  Values goal;
  moveit::core::RobotState ik_state(*current);
  for (const auto & joint : kJoints) {
    goal[joint] = solved.at(joint);
    ik_state.setVariablePosition(joint, goal.at(joint));
    RCLCPP_INFO(logger, "%s: start=%.6f, IK=%.6f rad",
      joint.c_str(), start.at(joint), goal.at(joint));
  }
  RCLCPP_INFO(logger, "IK SUCCESS");
  verify_tcp(logger, ik_state, target_tcp, orientation, "IK");

  // Start is always the measured state, independent of the IK seed.
  arm.setStartState(*current);
  arm.setPlanningTime(5.0);
  arm.setNumPlanningAttempts(3);
  arm.setMaxVelocityScalingFactor(0.1);
  arm.setMaxAccelerationScalingFactor(0.1);
  arm.setGoalJointTolerance(kJointTol);
  if (!arm.setJointValueTarget(goal)) {
    throw std::runtime_error("IK target violates joint limits");
  }

  MoveGroup::Plan plan;
  const auto begin = std::chrono::steady_clock::now();
  if (!static_cast<bool>(arm.plan(plan))) {
    throw std::runtime_error("Planning failed");
  }
  const double wall = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - begin).count();
  const auto & trajectory = joint_trajectory(plan, 0);
  if (trajectory.points.empty() ||
      std::set<std::string>(trajectory.joint_names.begin(), trajectory.joint_names.end()) != expected) {
    throw std::runtime_error("Invalid planned trajectory");
  }
  const auto first = make_values(trajectory.joint_names, trajectory.points.front().positions);
  const auto last = make_values(trajectory.joint_names, trajectory.points.back().positions);
  if (max_error(start, first) > kStartTol || max_error(goal, last) > kJointTol + 1e-6) {
    throw std::runtime_error("Planned joint endpoint error exceeds tolerance");
  }
  moveit::core::RobotState end_state(*current);
  for (const auto & joint : kJoints) {
    end_state.setVariablePosition(joint, last.at(joint));
  }
  const auto & d = trajectory.points.back().time_from_start;
  RCLCPP_INFO(logger, "PLAN SUCCESS: points=%zu, wall=%.3f s, duration=%.3f s",
    trajectory.points.size(), wall, d.sec + d.nanosec * 1e-9);
  verify_tcp(logger, end_state, target_tcp, orientation, "PLANNED");

  if (execute) {
    check_scene(scene_client);
    const auto before = arm.getCurrentState(5.0);
    if (!before || max_error(first, arm_values(*before)) > kStartTol ||
        std::abs(before->getVariablePosition(kFinger)) > 0.001) {
      throw std::runtime_error("Robot state changed after planning; execution refused");
    }
    if (!static_cast<bool>(arm.execute(plan))) {
      throw std::runtime_error("Execution failed");
    }
    const auto measured = arm.getCurrentState(5.0);
    if (!measured) {
      throw std::runtime_error("Measured state unavailable");
    }
    verify_tcp(logger, *measured, target_tcp, orientation, "MEASURED");
    RCLCPP_INFO(logger, "EXECUTION SUCCESS");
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
    "arm_tcp_pose_test", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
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
