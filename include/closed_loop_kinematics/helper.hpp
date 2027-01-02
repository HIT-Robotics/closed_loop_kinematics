#pragma once

#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_model/model/robot_model.hpp>

namespace clk
{

/// Convert a Pinocchio SE3 transform to a geometry_msgs::msg::Pose.
geometry_msgs::msg::Pose se3ToPoseMsg(const pinocchio::SE3& se3);

/// Convert a geometry_msgs::msg::Pose to a Pinocchio SE3 transform.
pinocchio::SE3 poseMsgToSe3(const geometry_msgs::msg::Pose& pose);

/// Write a std::vector into q using its filter matrix F: q += F^T * (v - F * q).
void writeMasked(Eigen::VectorXd& q, const Eigen::MatrixXd& F, const std::vector<double>& vals);

/// Read entries selected by filter matrix F into a std::vector.
std::vector<double> readMasked(const Eigen::VectorXd& q, const Eigen::MatrixXd& F);

/// Fetch /robot_description from topic when the node lacks the parameter.
std::string fetchRobotDescriptionFromTopic(const rclcpp::Node::SharedPtr& node);

/// Return names of non-passive 1-DoF joints in jmg that exist in pin_model.
std::vector<std::string> getNonPassiveJointNames(
  const moveit::core::JointModelGroup& jmg, const pinocchio::Model& pin_model);

/// Read all double/integer node parameters under "<prefix>." into a map keyed by suffix name.
std::unordered_map<std::string, double> getParams(
  const rclcpp::Node::SharedPtr& node, const std::string& prefix);

/// Compute a valid closed-loop initial state from optional closed_loop_seed.* node parameters,
/// falling back to neutralMotionConfiguration() when none are provided.
Eigen::VectorXd computeInitialClosedLoopState(
  const rclcpp::Node::SharedPtr& node,
  robot_model::RobotModel& clk_model,
  double tol,
  int max_init_iterations,
  double damping);

/// Declare (if needed) and read a ROS parameter with a fallback default.
template <typename T>
void getParam(
  const rclcpp::Node::SharedPtr& node, const std::string& name, T& out, const T& fallback)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, fallback);
  }
  node->get_parameter(name, out);
}

}  // namespace clk
