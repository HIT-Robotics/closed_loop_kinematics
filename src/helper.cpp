#include "closed_loop_kinematics/helper.hpp"

#include <chrono>

#include <rclcpp/wait_for_message.hpp>
#include <robot_model/kinematics/levenberg_marquardt.hpp>
#include <std_msgs/msg/string.hpp>

namespace clk
{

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

void writeMasked(Eigen::VectorXd& q, const Eigen::MatrixXd& F, const std::vector<double>& vals)
{
  const Eigen::Map<const Eigen::VectorXd> v(vals.data(), static_cast<Eigen::Index>(vals.size()));
  q += F.transpose() * (v - F * q);
}

std::vector<double> readMasked(const Eigen::VectorXd& q, const Eigen::MatrixXd& F)
{
  const Eigen::VectorXd v = F * q;
  return std::vector<double>(v.data(), v.data() + v.size());
}

std::string fetchRobotDescriptionFromTopic(const rclcpp::Node::SharedPtr& node)
{
  std_msgs::msg::String msg;
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  if (rclcpp::wait_for_message(msg, node, "/robot_description", std::chrono::seconds(3), qos)) {
    return msg.data;
  }
  return {};
}

std::vector<std::string> getNonPassiveJointNames(
  const moveit::core::JointModelGroup& jmg, const pinocchio::Model& pin_model)
{
  std::vector<std::string> names;
  const auto& active_joint_models = jmg.getActiveJointModels();
  names.reserve(active_joint_models.size());
  for (const auto* jm : active_joint_models) {
    if (!jm->isPassive() && pin_model.existJointName(jm->getName())) {
      const auto jid = pin_model.getJointId(jm->getName());
      if (pin_model.joints[jid].nv() == 1) {
        names.push_back(jm->getName());
      }
    }
  }
  return names;
}

std::unordered_map<std::string, double> getParams(
  const rclcpp::Node::SharedPtr& node, const std::string& prefix)
{
  std::unordered_map<std::string, double> params;
  if (!node) {
    return params;
  }

  const std::string full_prefix = prefix + ".";
  const auto listed = node->list_parameters({prefix}, 2);
  for (const auto& param_name : listed.names) {
    if (param_name.rfind(full_prefix, 0) != 0) {
      continue;
    }
    const std::string key = param_name.substr(full_prefix.size());
    const auto param = node->get_parameter(param_name);
    if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      params[key] = param.as_double();
    } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      params[key] = static_cast<double>(param.as_int());
    }
  }
  return params;
}

Eigen::VectorXd computeInitialClosedLoopState(
  const rclcpp::Node::SharedPtr& node,
  robot_model::RobotModel& clk_model,
  double tol,
  int max_init_iterations,
  double damping)
{
  const auto logger = rclcpp::get_logger("closed_loop_kinematics");
  const auto& pin_model = clk_model.getModel();
  Eigen::VectorXd q0 = clk_model.neutralMotionConfiguration();
  bool used_seed = false;

  for (const auto& [joint_name, value] : getParams(node, "closed_loop_seed")) {
    if (!pin_model.existJointName(joint_name)) {
      RCLCPP_WARN(
        logger, "closed_loop_seed joint '%s' not found in Pinocchio model; skipping.",
        joint_name.c_str());
      continue;
    }
    const auto& joint = pin_model.joints[pin_model.getJointId(joint_name)];
    if (joint.nv() != 1) {
      continue;
    }
    q0(joint.idx_v()) = value;
    used_seed = true;
  }

  RCLCPP_INFO(
    logger, "Computing initial closed-loop state using %s.",
    used_seed ? "closed_loop_seed parameters" : "neutral configuration fallback");

  auto [valid_state, ok] = robot_model::calcValidMotionState(
    clk_model, q0, tol, max_init_iterations, damping);
  if (!ok) {
    RCLCPP_WARN(
      logger,
      "Failed to converge to an initial valid closed-loop state; "
      "using seed configuration as fallback.");
    return q0;
  }
  return valid_state;
}

}  // namespace clk
