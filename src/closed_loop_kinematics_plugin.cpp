#include "closed_loop_kinematics/closed_loop_kinematics_plugin.hpp"

#include <chrono>
#include <cmath>

#include <pinocchio/math/rpy.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <robot_model/kinematics/levenberg_marquardt.hpp>
#include <robot_model/kinematics/serial_chain_kinematics.hpp>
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

geometry_msgs::msg::Pose se3ToPoseMsg(const pinocchio::SE3& se3)
{
  const Eigen::Quaterniond quat(se3.rotation());
  geometry_msgs::msg::Pose pose;
  pose.position.x = se3.translation().x();
  pose.position.y = se3.translation().y();
  pose.position.z = se3.translation().z();
  pose.orientation.x = quat.x();
  pose.orientation.y = quat.y();
  pose.orientation.z = quat.z();
  pose.orientation.w = quat.w();
  return pose;
}

pinocchio::SE3 poseMsgToSe3(const geometry_msgs::msg::Pose& pose)
{
  const Eigen::Quaterniond quat(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  return pinocchio::SE3(
    quat.normalized().toRotationMatrix(),
    Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z));
}
}  // namespace

bool ClosedLoopKinematicsPlugin::initRobotModel(const std::string& urdf_xml)
{
  try {
    clk_model_ = std::make_unique<robot_model::RobotModel>(urdf_xml, true);
    const auto& pin_model = clk_model_->getModel();
    if (!pin_model.existFrame(base_frame_) || !pin_model.existFrame(tip_link_)) {
      RCLCPP_ERROR(
        getLogger(), "Base ('%s') or tip ('%s') frame not found in Pinocchio model",
        base_frame_.c_str(), tip_link_.c_str());
      return false;
    }
    base_frame_id_ = pin_model.getFrameId(base_frame_);
    group_mask_ = clk_model_->getJoints().getMask(joint_names_);
    F_group_ = robot_model::maskToFilterMatrix(group_mask_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(getLogger(), "Failed to initialize robot_model: %s", e.what());
    return false;
  }

  // Compute a valid closed-loop seed for passive joints during FK/IK.
  auto [valid_state, ok] = robot_model::calcValidMotionState(
    *clk_model_, robot_model::RobotConfiguration::LOWER,
    constraint_tol_, max_lm_iterations_);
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
  const auto* jmg = robot_model_->getJointModelGroup(group_name_);
  if (!jmg) {
    RCLCPP_ERROR(getLogger(), "Invalid group '%s'", group_name_.c_str());
    return false;
  }
  joint_names_ = jmg->getActiveJointModelNames();
  link_names_ = jmg->getLinkModelNames();

  std::string default_tip;
  if (robot_model_->getSRDF()) {
    for (const auto& ee : robot_model_->getSRDF()->getEndEffectors()) {
      if (ee.parent_group_ == group_name_ && !ee.parent_link_.empty()) {
        default_tip = ee.parent_link_;
        break;
      }
    }
  }
  if (default_tip.empty()) {
    default_tip = "tool0";
  }
  getParam(node, "tip_link", tip_link_, default_tip);
  tip_frames_ = {tip_link_};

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

  getParam(node, "ik_tolerance", ik_tol_, 1e-5);
  getParam(node, "ik_damping", ik_damping_, 1e-6);
  getParam(node, "max_ik_iterations", max_ik_iterations_, 100);
  getParam(node, "constraint_tolerance", constraint_tol_, 1e-6);
  getParam(node, "lm_damping", lm_damping_, 1e-6);
  getParam(node, "max_lm_iterations", max_lm_iterations_, 100);

  if (!initRobotModel(urdf_xml)) {
    return false;
  }

  initialized_ = true;
  return true;
}

bool ClosedLoopKinematicsPlugin::supportsGroup(
  const moveit::core::JointModelGroup* jmg,
  std::string* error_text_out) const
{
  if (!jmg || jmg->getActiveJointModelNames().empty()) {
    if (error_text_out) {
      *error_text_out = "JointModelGroup has no active joints";
    }
    return false;
  }
  if (jmg->isChain()) {
    if (error_text_out) {
      *error_text_out = "This plugin only supports non-chain closed-loop joint groups";
    }
    return false;
  }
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

bool ClosedLoopKinematicsPlugin::solveIK(
  const geometry_msgs::msg::Pose& ik_pose,
  const std::vector<double>& ik_seed_state,
  double /*timeout*/,
  const std::vector<double>& consistency_limits,
  std::vector<double>& solution,
  const IKCallbackFn& solution_callback,
  moveit_msgs::msg::MoveItErrorCodes& error_code,
  const kinematics::KinematicsQueryOptions& /*options*/) const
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
  clk_model_->updateData(q);

  // Express ik_pose (given in base_frame_) in Pinocchio's world frame as 6D [x, y, z, r, p, y].
  const pinocchio::SE3 T_world_tip =
    clk_model_->getData().oMf[base_frame_id_] * poseMsgToSe3(ik_pose);
  Eigen::VectorXd target_pose(6);
  target_pose << T_world_tip.translation(), pinocchio::rpy::matrixToRpy(T_world_tip.rotation());

  // Stage 1: Serial-chain pose IK via robot_model::inverseKinematics.
  auto [q_ee, ee_mask, ik_ok] = robot_model::inverseKinematics(
    *clk_model_, tip_link_, target_pose, &q, ik_tol_, max_ik_iterations_, ik_damping_);
  if (!ik_ok) {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    return false;
  }

  // Stage 2: Hold the solved serial-chain joints fixed (ee_mask) and close all loops via solveConstraints.
  auto [q_closed, closed_ok] = robot_model::solveConstraints(
    *clk_model_, ee_mask, &q_ee, constraint_tol_, max_lm_iterations_, lm_damping_);
  if (!closed_ok || !clk_model_->isStateValid(&q_closed)) {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    return false;
  }

  solution = readMasked(q_closed, F_group_);
  for (size_t i = 0; i < consistency_limits.size(); ++i) {
    if (std::abs(solution[i] - ik_seed_state[i]) > consistency_limits[i]) {
      error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
      return false;
    }
  }

  error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  if (solution_callback) {
    solution_callback(ik_pose, solution, error_code);
    return error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  }
  return true;
}

bool ClosedLoopKinematicsPlugin::getPositionFK(
  const std::vector<std::string>& link_names,
  const std::vector<double>& joint_angles,
  std::vector<geometry_msgs::msg::Pose>& poses) const
{
  if (!initialized_ || joint_angles.size() != joint_names_.size()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(model_mutex_);
  Eigen::VectorXd q = nominal_state_;
  writeMasked(q, F_group_, joint_angles);

  auto [q_closed, ok] = robot_model::solveConstraints(
    *clk_model_, group_mask_, &q, constraint_tol_, max_lm_iterations_, lm_damping_);
  if (!ok) {
    return false;
  }

  clk_model_->updateData(q_closed);
  const auto& pin_model = clk_model_->getModel();
  const pinocchio::SE3& T_world_base = clk_model_->getData().oMf[base_frame_id_];

  poses.clear();
  poses.reserve(link_names.size());
  for (const auto& link_name : link_names) {
    if (!pin_model.existFrame(link_name)) {
      return false;
    }
    const pinocchio::SE3 T = T_world_base.actInv(
      clk_model_->getData().oMf[pin_model.getFrameId(link_name)]);
    poses.push_back(se3ToPoseMsg(T));
  }
  return true;
}

}  // namespace clk

// Export plugin for pluginlib discovery (matches closed_loop_kinematics_plugin_description.xml).
PLUGINLIB_EXPORT_CLASS(clk::ClosedLoopKinematicsPlugin, kinematics::KinematicsBase)
