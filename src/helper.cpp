#include "closed_loop_kinematics/helper.hpp"

#include <chrono>

#include <rclcpp/wait_for_message.hpp>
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

}  // namespace clk
