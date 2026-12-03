#include "closed_loop_kinematics/closed_loop_kinematics_plugin.hpp"

#include <chrono>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <robot_model/kinematics/levenberg_marquardt.hpp>
#include <std_msgs/msg/string.hpp>

namespace clk
{

namespace
{
rclcpp::Logger getLogger() { return rclcpp::get_logger("closed_loop_kinematics"); }

// Write a std::vector into q using its filter matrix F: q += F^T * (v - F * q).
void writeMasked(Eigen::VectorXd& q, const Eigen::MatrixXd& F, const std::vector<double>& vals)
{
  const Eigen::Map<const Eigen::VectorXd> v(vals.data(), static_cast<Eigen::Index>(vals.size()));
  q += F.transpose() * (v - F * q);
}

// Read entries selected by filter matrix F into a std::vector.
std::vector<double> readMasked(const Eigen::VectorXd& q, const Eigen::MatrixXd& F)
{
  const Eigen::VectorXd v = F * q;
  return std::vector<double>(v.data(), v.data() + v.size());
}

// Declare (if needed) and read a ROS parameter with a fallback default.
template <typename T>
void getParam(
  const rclcpp::Node::SharedPtr& node, const std::string& name, T& out, const T& fallback)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, fallback);
  }
  node->get_parameter(name, out);
}

// Fetch /robot_description from robot_state_publisher when the plugin's node lacks the parameter
// (e.g. RViz's internal MotionPlanning node). Uses WaitSet to avoid executor conflicts.
std::string fetchRobotDescriptionFromTopic(const rclcpp::Node::SharedPtr& node)
{
  auto sub = node->create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local(),
    [](const std_msgs::msg::String::SharedPtr) {});
  rclcpp::WaitSet wait_set;
  wait_set.add_subscription(sub);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline) {
    if (wait_set.wait(std::chrono::milliseconds(100)).kind() == rclcpp::WaitResultKind::Ready) {
      std_msgs::msg::String msg;
      rclcpp::MessageInfo info;
      if (sub->take(msg, info) && !msg.data.empty()) {
        return msg.data;
      }
    }
  }
  return {};
}
}  // namespace

bool ClosedLoopKinematicsPlugin::initKdlSolver(
  const rclcpp::Node::SharedPtr& node,
  const moveit::core::RobotModel& robot_model,
  const std::string& ee_group_name,
  const std::string& base_frame,
  const std::vector<std::string>& tip_frames,
  double search_discretization)
{
  try {
    kdl_loader_ = std::make_unique<pluginlib::ClassLoader<kinematics::KinematicsBase>>(
      "moveit_core", "kinematics::KinematicsBase");
    kdl_solver_ = kdl_loader_->createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
    return kdl_solver_->initialize(
      node, robot_model, ee_group_name, base_frame, tip_frames, search_discretization);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(getLogger(), "Failed to initialize KDLKinematicsPlugin: %s", e.what());
    return false;
  }
}

bool ClosedLoopKinematicsPlugin::initRobotModel(const std::string& urdf_xml)
{
  // Precompute filter matrices for fast read/write between std::vector and Pinocchio q.
  try {
    clk_model_ = std::make_unique<robot_model::RobotModel>(urdf_xml, true);
    group_mask_ = clk_model_->getJoints().getMask(joint_names_);
    F_group_ = robot_model::maskToFilterMatrix(group_mask_);
    F_ee_ = same_group_as_ee_
      ? F_group_
      : robot_model::maskToFilterMatrix(
          clk_model_->getJoints().getMask(kdl_solver_->getJointNames()));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(getLogger(), "Failed to initialize robot_model: %s", e.what());
    return false;
  }

  // Compute a valid closed-loop seed for passive joints during FK/IK.
  auto [valid_state, ok] = robot_model::calcValidMotionState(
    *clk_model_, robot_model::RobotConfiguration::LOWER,
    constraint_tol_, max_lm_iterations_, max_step_line_search_);
  nominal_state_ = ok ? valid_state : clk_model_->neutralMotionConfiguration();
  return true;
}

bool ClosedLoopKinematicsPlugin::initialize(
  const rclcpp::Node::SharedPtr& node,
  const moveit::core::RobotModel& robot_model,
  const std::string& group_name,
  const std::string& base_frame,
  const std::vector<std::string>& tip_frames,
  double search_discretization)
{
  storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);
  const auto* jmg = (tip_frames_.size() == 1) ? robot_model_->getJointModelGroup(group_name_) : nullptr;
  if (!jmg) {
    RCLCPP_ERROR(getLogger(), "Invalid group '%s' or tip_frames count", group_name_.c_str());
    return false;
  }
  joint_names_ = jmg->getActiveJointModelNames();
  link_names_ = jmg->getLinkModelNames();

  // Read raw robot_description XML so ARDF <constraint> tags are preserved.
  std::string urdf_xml;
  getParam(node, "robot_description", urdf_xml, std::string(""));
  if (urdf_xml.empty()) {
    urdf_xml = fetchRobotDescriptionFromTopic(node);
  }
  if (urdf_xml.empty()) {
    RCLCPP_ERROR(getLogger(), "robot_description is empty (neither parameter nor /robot_description topic)");
    return false;
  }

  std::string ee_group_name = group_name_;
  getParam(node, "ee_group_name", ee_group_name, group_name_);
  same_group_as_ee_ = (ee_group_name == group_name_);
  getParam(node, "constraint_tolerance", constraint_tol_, 1e-6);
  getParam(node, "max_lm_iterations", max_lm_iterations_, 100);
  getParam(node, "max_step_line_search", max_step_line_search_, 10);

  if (!initKdlSolver(
        node, robot_model, ee_group_name, base_frame, tip_frames, search_discretization) ||
      !initRobotModel(urdf_xml))
  {
    return false;
  }

  initialized_ = true;
  return true;
}

bool ClosedLoopKinematicsPlugin::getPositionIK(
  const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
  std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  return solveIK(ik_pose, ik_seed_state, default_timeout_, {}, solution, {}, error_code, options);
}

bool ClosedLoopKinematicsPlugin::searchPositionIK(
  const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
  double timeout, std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  return solveIK(ik_pose, ik_seed_state, timeout, {}, solution, {}, error_code, options);
}

bool ClosedLoopKinematicsPlugin::searchPositionIK(
  const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
  double timeout, const std::vector<double>& consistency_limits, std::vector<double>& solution,
  moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  return solveIK(
    ik_pose, ik_seed_state, timeout, consistency_limits, solution, {}, error_code, options);
}

bool ClosedLoopKinematicsPlugin::searchPositionIK(
  const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
  double timeout, std::vector<double>& solution, const IKCallbackFn& solution_callback,
  moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  return solveIK(
    ik_pose, ik_seed_state, timeout, {}, solution, solution_callback, error_code, options);
}

bool ClosedLoopKinematicsPlugin::searchPositionIK(
  const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
  double timeout, const std::vector<double>& consistency_limits, std::vector<double>& solution,
  const IKCallbackFn& solution_callback, moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  return solveIK(
    ik_pose, ik_seed_state, timeout, consistency_limits, solution,
    solution_callback, error_code, options);
}

void ClosedLoopKinematicsPlugin::validateClosedLoopIK(
  Eigen::VectorXd& q,
  const geometry_msgs::msg::Pose& ik_pose,
  const std::vector<double>& ee_sol,
  const std::vector<double>& ik_seed_state,
  const std::vector<double>& consistency_limits,
  const IKCallbackFn& solution_callback,
  std::vector<double>& solution,
  moveit_msgs::msg::MoveItErrorCodes& error_code) const
{
  // Write Stage 1 KDL EE solution into q, then close parallel loops via LM.
  writeMasked(q, F_ee_, ee_sol);
  auto [q_closed, closed_ok] = robot_model::levenbergMarquardt(
    *clk_model_, robot_model::CoordinateType::EE, &q,
    constraint_tol_, max_lm_iterations_, max_step_line_search_);
  if (!closed_ok || !clk_model_->isStateValid(&q_closed)) {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    return;
  }

  // Extract the MoveIt planning group's joints and enforce consistency limits.
  solution = readMasked(q_closed, F_group_);
  for (size_t i = 0; i < consistency_limits.size(); ++i) {
    if (std::abs(solution[i] - ik_seed_state[i]) > consistency_limits[i]) {
      error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
      return;
    }
  }

  error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  if (solution_callback) {
    solution_callback(ik_pose, solution, error_code);
  }
}

bool ClosedLoopKinematicsPlugin::solveIK(
  const geometry_msgs::msg::Pose& ik_pose,
  const std::vector<double>& ik_seed_state,
  double timeout,
  const std::vector<double>& consistency_limits,
  std::vector<double>& solution,
  const IKCallbackFn& solution_callback,
  moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& options) const
{
  if (!initialized_ || ik_seed_state.size() != joint_names_.size() ||
      (!consistency_limits.empty() && consistency_limits.size() != joint_names_.size()))
  {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    return false;
  }

  std::lock_guard<std::mutex> lock(model_mutex_);
  Eigen::VectorXd q = nominal_state_;
  writeMasked(q, F_group_, ik_seed_state);
  q = clk_model_->normalizeRotationalJoints(q);

  // KDL solves Stage 1 (open-chain EE); the callback runs Stage 2 (LM + limits)
  // so KDL automatically retries other seeds if a branch fails Stage 2.
  std::vector<double> ee_sol;
  const IKCallbackFn cb = [&](const auto& pose, const auto& sol, auto& err) {
    validateClosedLoopIK(
      q, pose, sol, ik_seed_state, consistency_limits, solution_callback, solution, err);
  };
  return kdl_solver_->searchPositionIK(
    ik_pose, readMasked(q, F_ee_), timeout, ee_sol, cb, error_code, options);
}

bool ClosedLoopKinematicsPlugin::getPositionFK(
  const std::vector<std::string>& link_names,
  const std::vector<double>& joint_angles,
  std::vector<geometry_msgs::msg::Pose>& poses) const
{
  if (!initialized_ || joint_angles.size() != joint_names_.size()) {
    return false;
  }

  // Fast path: EE group already forms an open serial chain to tip_frames_.
  if (same_group_as_ee_) {
    return kdl_solver_->getPositionFK(link_names, joint_angles, poses);
  }

  // General path: close loops from group joints first, then evaluate FK via KDL.
  std::lock_guard<std::mutex> lock(model_mutex_);
  Eigen::VectorXd q = nominal_state_;
  writeMasked(q, F_group_, joint_angles);

  auto [q_closed, ok] = robot_model::levenbergMarquardt(
    *clk_model_, group_mask_, &q, constraint_tol_, max_lm_iterations_, max_step_line_search_);
  return ok && kdl_solver_->getPositionFK(link_names, readMasked(q_closed, F_ee_), poses);
}

}  // namespace clk

// Export plugin for pluginlib discovery (matches closed_loop_kinematics_plugin_description.xml).
PLUGINLIB_EXPORT_CLASS(clk::ClosedLoopKinematicsPlugin, kinematics::KinematicsBase)
