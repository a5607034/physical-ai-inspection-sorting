#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/msg/allowed_collision_matrix.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <unistd.h>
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
using Apply = moveit_msgs::srv::ApplyPlanningScene;
using Matrix = moveit_msgs::msg::AllowedCollisionMatrix;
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
    throw std::runtime_error("Unexpected touch_links; inspect attachment before placement");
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

Matrix permit_support_pair(const Matrix & original, const std::string & support)
{
  validate_matrix(original);
  Matrix m = original;
  for (const auto & name : {support, kPart}) {
    if (std::find(m.entry_names.begin(), m.entry_names.end(), name) == m.entry_names.end()) {
      m.entry_names.push_back(name);
    }
  }
  const auto n = m.entry_names.size();
  m.entry_values.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    m.entry_values[i].enabled.resize(n);
    for (std::size_t j = 0; j < n; ++j) {
      const auto & a = m.entry_names[i];
      const auto & b = m.entry_names[j];
      const bool pair = (a == support && b == kPart) || (a == kPart && b == support);
      m.entry_values[i].enabled[j] = pair || allowed(original, a, b);
    }
  }
  return m;
}

void apply_matrix(const rclcpp::Client<Apply>::SharedPtr & client, const Matrix & matrix)
{
  auto request = std::make_shared<Apply::Request>();
  request->scene.is_diff = true;
  request->scene.robot_state.is_diff = true; // retain existing attached bodies
  request->scene.allowed_collision_matrix = matrix;
  if (!call<Apply>(client, request)->success) {
    throw std::runtime_error("ACM update failed");
  }
}

template <class Range>
void write_names(std::ostream & out, const Range & names)
{
  out << "[";
  bool first = true;
  for (const auto & n : names) {
    if (!first) out << ", ";
    out << std::quoted(n);
    first = false;
  }
  out << "]";
}

template <class Range>
void write_bools(std::ostream & out, const Range & values)
{
  out << "[";
  bool first = true;
  for (const auto v : values) {
    if (!first) out << ", ";
    out << (v ? "true" : "false");
    first = false;
  }
  out << "]";
}

// Persist original full ACM before changing the live scene. The file is a valid
// ApplyPlanningScene request, for recovery if ROS dies or the process is killed.
void write_backup(const std::string & path, const Matrix & m)
{
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  out << "scene:\n  is_diff: true\n  robot_state:\n    is_diff: true\n"
      << "  allowed_collision_matrix:\n    entry_names: ";
  write_names(out, m.entry_names);
  out << "\n    entry_values:\n";
  for (const auto & row : m.entry_values) {
    out << "      - enabled: ";
    write_bools(out, row.enabled);
    out << "\n";
  }
  out << "    default_entry_names: ";
  write_names(out, m.default_entry_names);
  out << "\n    default_entry_values: ";
  write_bools(out, m.default_entry_values);
  out << "\n";
  out.close();
  if (!out) throw std::runtime_error("Unable to save ACM recovery file");
}

class SupportGuard
{
public:
  SupportGuard(rclcpp::Logger logger, rclcpp::Client<Scene>::SharedPtr scene,
      rclcpp::Client<Apply>::SharedPtr apply, Matrix original, std::string support)
    : logger_(logger), scene_(scene), apply_(apply), original_(std::move(original)),
      support_(std::move(support)), backup_("")
  {
    validate_matrix(original_);
    for (const auto * name : {"work_table", "inspection_fixture", "pass_tray", "review_tray"}) {
      if (allowed(original_, name, kPart)) {
        throw std::runtime_error("Support pair already allowed; restore original ACM first");
      }
    }
  }

  void enable()
  {
    if (active_) throw std::runtime_error("ACM guard already active");
    const auto before = get_scene(scene_);
    check_objects(before);
    if (!same_matrix(before.allowed_collision_matrix, original_)) {
      throw std::runtime_error("ACM changed externally; refusing to edit");
    }
    const auto permitted = permit_support_pair(original_, support_);
    char path[] = "/tmp/arm_place_acm_restore_XXXXXX";
    const int fd = ::mkstemp(path);
    if (fd < 0) throw std::runtime_error("Cannot create ACM recovery file");
    ::close(fd);
    backup_ = path;
    write_backup(backup_, original_);
    RCLCPP_WARN(logger_, "ACM RECOVERY FILE: %s", backup_.c_str());
    active_ = true; // even a timed-out service may have changed the scene
    apply_matrix(apply_, permitted);
    const auto after = get_scene(scene_);
    check_objects(after);
    if (!same_matrix(after.allowed_collision_matrix, permitted)) {
      throw std::runtime_error("ACM readback mismatch; no motion allowed");
    }
    RCLCPP_INFO(logger_, "ACM TEMPORARY: only %s <-> part_01 permitted", support_.c_str());
  }

  void restore()
  {
    if (!active_) return;
    // No other nodes should edit the scene/ACM during this single-user test.
    apply_matrix(apply_, original_);
    const auto after = get_scene(scene_);
    if (!same_matrix(after.allowed_collision_matrix, original_)) {
      throw std::runtime_error("ACM restore readback mismatch");
    }
    active_ = false;
    std::remove(backup_.c_str());
    RCLCPP_INFO(logger_, "ACM RESTORED: original matrix verified");
  }

  ~SupportGuard()
  {
    if (active_) {
      try { restore(); }
      catch (const std::exception & e) {
        RCLCPP_ERROR(logger_, "ACM RESTORE FAILED: %s; recovery file: %s",
          e.what(), backup_.c_str());
      }
    }
  }

private:
  rclcpp::Logger logger_;
  rclcpp::Client<Scene>::SharedPtr scene_;
  rclcpp::Client<Apply>::SharedPtr apply_;
  Matrix original_;
  std::string support_;
  std::string backup_;
  bool active_{false};
};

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

// Rectangular horizontal support and cylindrical part, as in workcell_scene.yaml.
const moveit_msgs::msg::CollisionObject & world_object(
  const moveit_msgs::msg::PlanningScene & scene, const std::string & id)
{
  for (const auto & o : scene.world.collision_objects) {
    if (o.id == id) return o;
  }
  throw std::runtime_error("Missing world object: " + id);
}

Eigen::Isometry3d primitive_transform(const moveit_msgs::msg::CollisionObject & o,
  const std::string & frame, int type, std::size_t dims)
{
  if (o.header.frame_id != frame || o.primitives.size() != 1 ||
      o.primitives.front().type != type ||
      o.primitives.front().dimensions.size() != dims || o.primitive_poses.size() != 1 ||
      !o.meshes.empty() || !o.planes.empty()) {
    throw std::runtime_error("Unexpected geometry/frame of " + o.id);
  }
  for (double d : o.primitives.front().dimensions) {
    if (!std::isfinite(d) || d <= 0) throw std::runtime_error("Invalid shape dimensions");
  }
  return pose_transform(o.pose) * pose_transform(o.primitive_poses.front());
}

struct SupportGeometry
{
  Eigen::Isometry3d box;
  double top;
  double half_x;
  double half_y;
};

SupportGeometry support_geometry(const moveit_msgs::msg::PlanningScene & scene,
  const std::string & target)
{
  const auto & o = world_object(scene, target);
  const auto box = primitive_transform(o, kBase, 1, 3);  // BOX
  const auto & d = o.primitives.front().dimensions;
  if (std::abs(box.linear()(2, 2) - 1.0) > 1e-8) {
    throw std::runtime_error("This test requires horizontal support");
  }
  return {box, box.translation().z() + d[2] / 2.0, d[0] / 2.0, d[1] / 2.0};
}

struct PartGeometry
{
  Eigen::Isometry3d tool_to_cylinder;
  double radius;
  double height;
};

PartGeometry part_geometry(const moveit_msgs::msg::PlanningScene & scene)
{
  const auto & o = scene.robot_state.attached_collision_objects.front().object;
  const auto transform = primitive_transform(o, kTool, 3, 2);  // CYLINDER
  const auto & d = o.primitives.front().dimensions;  // height, radius
  return {transform, d[1], d[0]};
}

double bottom_z(const Eigen::Isometry3d & cylinder, double height, double radius)
{
  const double cos_z = std::clamp(std::abs(cylinder.linear()(2, 2)), 0.0, 1.0);
  const double extent = 0.5 * height * cos_z + radius * std::sqrt(std::max(0.0, 1.0 - cos_z * cos_z));
  return cylinder.translation().z() - extent;
}

double clearance(const Eigen::Isometry3d & cylinder, const PartGeometry & part,
  const SupportGeometry & support)
{
  if (std::abs(cylinder.linear()(2, 2)) < 0.9999) {
    throw std::runtime_error("Part axis is not vertical enough for placement");
  }
  const Eigen::Vector3d relative = support.box.inverse() * cylinder.translation();
  // Bound the horizontal footprint conservatively, even with a small axis tilt.
  const double footprint = part.radius + 0.5 * part.height *
    std::sqrt(std::max(0.0, 1.0 - cylinder.linear()(2, 2) * cylinder.linear()(2, 2)));
  if (std::abs(relative.x()) + footprint > support.half_x - 0.002 ||
      std::abs(relative.y()) + footprint > support.half_y - 0.002 ||
      std::hypot(relative.x(), relative.y()) > 0.005) {
    throw std::runtime_error("Part is not sufficiently centered within the destination");
  }
  return bottom_z(cylinder, part.height, part.radius) - support.top;
}

void detach_part(const rclcpp::Client<Apply>::SharedPtr & client)
{
  auto request = std::make_shared<Apply::Request>();
  request->scene.is_diff = true;
  request->scene.robot_state.is_diff = true;
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = kTool;
  attached.object.id = kPart;
  attached.object.operation = 1; // CollisionObject::REMOVE, detach into world
  request->scene.robot_state.attached_collision_objects.push_back(attached);
  if (!call<Apply>(client, request)->success) {
    throw std::runtime_error("Detach service failed; inspect scene before retrying");
  }
}

void verify_detached(const moveit_msgs::msg::PlanningScene & scene,
  const Eigen::Isometry3d & expected, const PartGeometry & part, const SupportGeometry & support)
{
  if (!scene.robot_state.attached_collision_objects.empty()) {
    throw std::runtime_error("Object still attached after detach");
  }
  const auto & o = world_object(scene, kPart);
  const Eigen::Isometry3d cylinder = primitive_transform(o, kBase, 3, 2);
  const auto & d = o.primitives.front().dimensions;
  if (std::abs(d[0] - part.height) > 1e-8 || std::abs(d[1] - part.radius) > 1e-8 ||
      (cylinder.translation() - expected.translation()).norm() > 0.001 ||
      std::abs(clearance(cylinder, part, support)) > 0.0005) {
    throw std::runtime_error("Detached world part pose/shape does not match placement");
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
  const std::string stage = node->get_parameter("stage").as_string();
  if (target != "inspection_fixture" && target != "pass_tray" && target != "review_tray") {
    throw std::runtime_error("Unsupported destination");
  }
  if (stage != "approach" && stage != "place") {
    throw std::runtime_error("stage must be approach or place");
  }
  const bool place = stage == "place";
  const Eigen::Quaterniond downward(0.0, 1.0, 0.0, 0.0);
  const Eigen::Vector3d offset(0.0, 0.0, kOffset);

  auto scene_client = node->create_client<Scene>("/get_planning_scene");
  auto apply_client = node->create_client<Apply>("/apply_planning_scene");
  auto validity_client = node->create_client<Validity>("/check_state_validity");
  const auto scene = get_scene(scene_client);
  check_objects(scene);
  SupportGuard guard(logger, scene_client, apply_client, scene.allowed_collision_matrix, target);
  const auto support = support_geometry(scene, target);
  const auto part = part_geometry(scene);
  RCLCPP_INFO(logger, "WORKCELL CHECK: part_01 attached to tool_link; target=%s; stage=%s",
    target.c_str(), stage.c_str());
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
    throw std::runtime_error("Expected gripper position 0.019 m before placement");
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
  const Eigen::Vector3d nominal_start(start_tcp.x(), start_tcp.y(), place ? start_tcp.z() : 0.38);
  verify_tcp(logger, *current, nominal_start, downward, "START");
  const double initial_gap = clearance(start_tool * part.tool_to_cylinder, part, support);
  const double desired_gap = place ? 0.0 : 0.010;
  const double descent = initial_gap - desired_gap;
  if (place ? (initial_gap < 0.005 || initial_gap > 0.015) :
              (descent < 0.005 || descent > 0.15)) {
    throw std::runtime_error("Unexpected initial clearance for placement stage");
  }
  // Use the real cylinder transform instead of hard-coded TCP heights.
  Eigen::Vector3d goal = start_tcp;
  goal.z() -= descent;
  const Eigen::Vector3d nominal_goal(goal.x(), goal.y(), goal.z());
  RCLCPP_INFO(logger, "GEOMETRY: support_top=%.6f m, initial_gap=%.3f mm, target_gap=%.3f mm",
    support.top, initial_gap * 1000.0, desired_gap * 1000.0);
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
    goal.x(), goal.y(), goal.z(), descent * 1000.0);
  check_validity(validity_client, start, finger, 0);
  RCLCPP_INFO(logger, "START VALID: strict ACM");
  if (place) guard.enable();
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
    if (!tcp.allFinite() || !std::isfinite(angle) || lateral > 0.003 || angle > 0.002 ||
        tcp.z() > prev_z + 0.0001 ||
        tcp.z() < goal.z() - 0.0002 || tcp.z() > start_tcp.z() + 0.0002) {
      throw std::runtime_error("Cartesian waypoint deviates from vertical descent");
    }
    const double gap = clearance(tool * part.tool_to_cylinder, part, support);
    if (gap < desired_gap - 0.0002) {
      throw std::runtime_error("Planned part descends below desired support clearance");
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
  const double planned_gap = clearance(tool_transform(state) * part.tool_to_cylinder, part, support);
  if (std::abs(planned_gap - desired_gap) > 0.0002) {
    throw std::runtime_error("Planned placement clearance outside 0.2 mm tolerance");
  }
  RCLCPP_INFO(logger, "PLANNED SUPPORT GAP: %.6f mm", planned_gap * 1000.0);
  stretch_timing(trajectory);
  const auto & d = joint_trajectory.points.back().time_from_start;
  RCLCPP_INFO(logger, "PATH VALIDATED: points=%zu, valid_states=%zu/%zu, duration=%.3f s",
    joint_trajectory.points.size(), checked, joint_trajectory.points.size(),
    d.sec + d.nanosec * 1e-9);
  RCLCPP_INFO(logger, "VERTICAL PATH: max_lateral=%.3f mm, max_angle=%.6f rad, max_joint_step=%.6f rad",
    max_lateral * 1000.0, max_angle, max_jump);

  guard.restore();
  check_objects(get_scene(scene_client));
  if (!place) {
    check_validity(validity_client, previous, finger, checked);
    RCLCPP_INFO(logger, "STRICT GOAL VALID: part above support");
  } else {
    RCLCPP_INFO(logger, "PLACEMENT GOAL VALID with selected support permission; gap verified");
  }

  if (execute) {
    if (place) guard.enable();
    const auto pre_scene = get_scene(scene_client);
    check_objects(pre_scene);
    const auto pre_support = support_geometry(pre_scene, target);
    const auto pre_part = part_geometry(pre_scene);
    if ((!place && !same_matrix(pre_scene.allowed_collision_matrix, scene.allowed_collision_matrix)) ||
        (pre_support.box.matrix() - support.box.matrix()).norm() > 1e-8 ||
        std::abs(pre_support.top - support.top) > 1e-8 ||
        std::abs(pre_support.half_x - support.half_x) > 1e-8 ||
        std::abs(pre_support.half_y - support.half_y) > 1e-8 ||
        (pre_part.tool_to_cylinder.matrix() - part.tool_to_cylinder.matrix()).norm() > 1e-8 ||
        std::abs(pre_part.radius - part.radius) > 1e-8 ||
        std::abs(pre_part.height - part.height) > 1e-8) {
      throw std::runtime_error("Placement scene changed after planning");
    }
    const auto before = arm.getCurrentState(5.0);
    if (!before || max_error(first, arm_values(*before)) > kStartTol ||
        !std::isfinite(before->getVariablePosition(kFinger)) ||
        std::abs(before->getVariablePosition(kFinger) - finger) > 0.001) {
      throw std::runtime_error("Robot state changed after planning; execution refused");
    }
    verify_tcp(logger, *before, start_tcp, orientation, "PRE-EXECUTION");
    check_validity(validity_client, arm_values(*before), before->getVariablePosition(kFinger), 0);
    RCLCPP_INFO(logger, "EXECUTING COMPLETE CARTESIAN DESCENT");
    if (!static_cast<bool>(arm.execute(trajectory))) {
      throw std::runtime_error("Cartesian placement trajectory execution failed");
    }
    const auto measured = arm.getCurrentState(5.0);
    if (!measured) {
      throw std::runtime_error("Measured state unavailable");
    }
    const double measured_finger = measured->getVariablePosition(kFinger);
    if (!std::isfinite(measured_finger) || std::abs(measured_finger - finger) > 0.001) {
      throw std::runtime_error("Gripper position changed during placement");
    }
    verify_tcp(logger, *measured, goal, orientation, "MEASURED");
    const auto expected_cylinder = tool_transform(*measured) * part.tool_to_cylinder;
    const double measured_gap = clearance(expected_cylinder, part, support);
    RCLCPP_INFO(logger, "MEASURED SUPPORT GAP: %.6f mm", measured_gap * 1000.0);
    if (std::abs(measured_gap - desired_gap) > 0.0002) {
      throw std::runtime_error("Measured gap invalid; do not detach");
    }
    check_validity(validity_client, arm_values(*measured), measured_finger, checked);
    if (place) {
      // Detach only after checking position, grip state and all planned constraints.
      // Gripper opening is a separate verified step; no physical force is modeled.
      check_objects(get_scene(scene_client));
      detach_part(apply_client);
      RCLCPP_INFO(logger, "DETACH REQUEST SUCCESS: part_01");
      guard.restore();
      const auto detached = get_scene(scene_client);
      verify_detached(detached, expected_cylinder, part, support);
      check_validity(validity_client, arm_values(*measured), measured_finger, checked);
      RCLCPP_INFO(logger, "PLACEMENT SUCCESS: world object verified; original ACM restored");
    } else {
      guard.restore();
      const auto final_scene = get_scene(scene_client);
      check_objects(final_scene);
      if (!same_matrix(final_scene.allowed_collision_matrix, scene.allowed_collision_matrix)) {
        throw std::runtime_error("ACM changed during approach");
      }
      check_validity(validity_client, arm_values(*measured), measured_finger, checked);
      RCLCPP_INFO(logger, "APPROACH SUCCESS: part attached, strict ACM");
    }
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
    "arm_place_test", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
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
