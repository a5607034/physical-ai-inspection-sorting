#include <rclcpp/rclcpp.hpp>
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using JointValues = std::map<std::string, double>;

namespace
{
constexpr double kGoalTolerance = 0.005;   // rad (planned endpoint)
constexpr double kStartTolerance = 0.01;   // rad
constexpr double kActualTolerance = 0.01;  // rad (measured endpoint)

// MoveIt releases differ in the spelling of the Plan trajectory member.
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

JointValues make_values(
  const std::vector<std::string> & names, const std::vector<double> & positions)
{
  if (names.size() != positions.size() || names.empty()) {
    throw std::runtime_error("Joint names and positions have inconsistent sizes");
  }
  JointValues result;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (!std::isfinite(positions[i]) || !result.emplace(names[i], positions[i]).second) {
      throw std::runtime_error("Non-finite position or duplicate joint: " + names[i]);
    }
  }
  return result;
}

double max_error(const JointValues & expected, const JointValues & actual)
{
  double error = 0.0;
  for (const auto & [name, value] : expected) {
    error = std::max(error, std::abs(value - actual.at(name)));
  }
  return error;
}

JointValues state_values(
  const moveit::core::RobotState & state, const std::vector<std::string> & names)
{
  std::vector<double> values;
  for (const auto & name : names) {
    values.push_back(state.getVariablePosition(name));
  }
  return make_values(names, values);
}

void run(const rclcpp::Node::SharedPtr & node)
{
  const auto group_name = node->get_parameter("planning_group").as_string();
  const auto names = node->get_parameter("joint_names").as_string_array();
  const auto pose_a = make_values(names, node->get_parameter("pose_a").as_double_array());
  const auto pose_b = make_values(names, node->get_parameter("pose_b").as_double_array());
  const auto target = node->get_parameter("target").as_string();
  const bool execute = node->get_parameter("execute_motion").as_bool();
  const auto logger = node->get_logger();

  const std::set<std::string> expected_names{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  if (group_name != "arm" ||
      std::set<std::string>(names.begin(), names.end()) != expected_names) {
    throw std::runtime_error("Expected group arm with joint1 through joint6");
  }
  if (target != "A" && target != "B" && target != "ABA") {
    throw std::runtime_error("target must be A, B, or ABA");
  }
  if (!execute && target == "ABA") {
    throw std::runtime_error("For plan-only tests, choose A or B separately");
  }

  MoveGroup arm(node, group_name);
  const auto model = arm.getRobotModel();
  const auto * group = model->getJointModelGroup(group_name);
  if (!group) {
    throw std::runtime_error("Planning group not found");
  }
  const auto & variables = group->getVariableNames();
  if (std::set<std::string>(variables.begin(), variables.end()) != expected_names) {
    throw std::runtime_error("Robot model group joints differ from YAML");
  }

  arm.setPlanningTime(5.0);
  arm.setNumPlanningAttempts(3);
  arm.setMaxVelocityScalingFactor(0.1);
  arm.setMaxAccelerationScalingFactor(0.1);
  arm.setGoalJointTolerance(kGoalTolerance);

  RCLCPP_INFO(logger, "Mode: %s; target: %s", execute ? "EXECUTE" : "PLAN ONLY",
    target.c_str());

  for (const char label : target) {
    if (!rclcpp::ok()) {
      throw std::runtime_error("ROS shutdown requested");
    }
    const JointValues & goal = label == 'A' ? pose_a : pose_b;

    // Read the latest joint state for EACH segment; never assume home.
    const auto current = arm.getCurrentState(5.0);
    if (!current) {
      throw std::runtime_error("Cannot obtain current robot state");
    }
    const auto start = state_values(*current, names);
    arm.setStartState(*current);

    // Name-based targets prevent changes in joint ordering from misrouting values.
    if (!arm.setJointValueTarget(goal)) {
      throw std::runtime_error("Target violates joint limits or is invalid");
    }
    for (const auto & name : names) {
      RCLCPP_INFO(logger, "%s: current=%.6f goal=%.6f rad",
        name.c_str(), start.at(name), goal.at(name));
    }

    MoveGroup::Plan plan;
    const auto begin = std::chrono::steady_clock::now();
    if (!static_cast<bool>(arm.plan(plan))) {
      throw std::runtime_error(std::string("Planning failed for pose ") + label);
    }
    const double planning_seconds = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - begin).count();

    const auto & trajectory = joint_trajectory(plan, 0);
    if (trajectory.points.empty() ||
        std::set<std::string>(trajectory.joint_names.begin(), trajectory.joint_names.end())
          != expected_names) {
      throw std::runtime_error("Unexpected or empty planned trajectory");
    }

    const auto first = make_values(
      trajectory.joint_names, trajectory.points.front().positions);
    const auto last = make_values(
      trajectory.joint_names, trajectory.points.back().positions);
    const double start_error = max_error(start, first);
    const double goal_error = max_error(goal, last);
    const auto & duration = trajectory.points.back().time_from_start;
    const double trajectory_seconds = duration.sec + duration.nanosec * 1e-9;

    RCLCPP_INFO(logger, "PLAN SUCCESS: %c, points=%zu, planning_wall=%.3f s, duration=%.3f s",
      label, trajectory.points.size(), planning_seconds, trajectory_seconds);
    RCLCPP_INFO(logger, "start_error_max=%.6f rad, planned_goal_error_max=%.6f rad",
      start_error, goal_error);

    if (start_error > kStartTolerance || goal_error > kGoalTolerance + 1e-6) {
      throw std::runtime_error("Planned start or goal error exceeds tolerance");
    }

    if (!execute) {
      RCLCPP_INFO(logger, "PLAN ONLY: no trajectory sent for execution");
      continue;
    }

    // Recheck the latest state to catch a change since planning.
    const auto before_execute = arm.getCurrentState(5.0);
    if (!before_execute ||
        max_error(first, state_values(*before_execute, names)) > kStartTolerance) {
      throw std::runtime_error("Current state changed after planning; execution refused");
    }
    if (!static_cast<bool>(arm.execute(plan))) {
      throw std::runtime_error(std::string("Execution failed for pose ") + label);
    }

    const auto actual = arm.getCurrentState(5.0);
    if (!actual) {
      throw std::runtime_error("Execution returned but measured state unavailable");
    }
    const double actual_error = max_error(goal, state_values(*actual, names));
    RCLCPP_INFO(logger, "EXECUTION RESULT: %c, actual_goal_error_max=%.6f rad",
      label, actual_error);
    if (actual_error > kActualTolerance) {
      throw std::runtime_error("Measured endpoint error exceeds tolerance; sequence stopped");
    }
    RCLCPP_INFO(logger, "POSE %c COMPLETE", label);
  }
  RCLCPP_INFO(logger, "TEST COMPLETE");
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "arm_pose_test",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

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
