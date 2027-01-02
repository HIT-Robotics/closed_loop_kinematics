#include "closed_loop_kinematics/close_loop_trajectory_adapter.hpp"
#include "closed_loop_kinematics/helper.hpp"

#include <Eigen/Dense>
#include <moveit/robot_state/conversions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <robot_model/kinematics/levenberg_marquardt.hpp>

namespace clk
{

namespace
{
rclcpp::Logger getLogger() { return rclcpp::get_logger("close_loop_trajectory_adapter"); }
}  // namespace

void CloseLoopTrajectoryAdapter::initialize(
  const rclcpp::Node::SharedPtr& node,
  const std::string& parameter_namespace)
{
  const std::string ns = parameter_namespace.empty() ? "" : parameter_namespace + ".";
  getParam(node, ns + "constraint_tolerance", constraint_tol_, 1e-5);
  getParam(node, ns + "lm_damping", lm_damping_, 1e-6);
  getParam(node, ns + "max_lm_iterations", max_lm_iterations_, 100);
  getParam(node, ns + "max_init_iterations", max_init_iterations_, 50);

  display_pub_ = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
    "/display_planned_path", 10);

  std::string urdf_xml;
  node->get_parameter_or("robot_description", urdf_xml, std::string(""));
  if (urdf_xml.empty()) {
    urdf_xml = fetchRobotDescriptionFromTopic(node);
  }
  if (urdf_xml.empty()) {
    RCLCPP_ERROR(
      getLogger(),
      "robot_description is empty (neither parameter nor /robot_description topic); loop closure disabled");
    return;
  }

  try {
    clk_model_ = std::make_unique<robot_model::RobotModel>(urdf_xml, true);
    auto [valid_state, ok] = robot_model::calcValidMotionState(
      *clk_model_, robot_model::RobotConfiguration::LOWER,
      constraint_tol_, max_init_iterations_);
    nominal_state_ = ok ? valid_state : clk_model_->neutralMotionConfiguration();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(getLogger(), "Failed to initialize robot_model: %s", e.what());
    clk_model_.reset();
  }
}

void CloseLoopTrajectoryAdapter::adapt(
  const planning_scene::PlanningSceneConstPtr& /*planning_scene*/,
  const planning_interface::MotionPlanRequest& req,
  planning_interface::MotionPlanResponse& res) const
{
  if (res.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
      !clk_model_ || !res.trajectory || res.trajectory->empty())
  {
    return;
  }

  std::lock_guard<std::mutex> lock(model_mutex_);
  const auto& pin_model = clk_model_->getModel();
  const auto& pin_names = pin_model.names;
  const auto& traj = res.trajectory;

  const auto* jmg = traj->getRobotModel()->getJointModelGroup(req.group_name);
  if (!jmg) {
    return;
  }
  const std::vector<std::string> fixed_joints = getNonPassiveJointNames(*jmg, pin_model);
  const Eigen::VectorXi group_mask = clk_model_->getJoints().getMask(fixed_joints);

  Eigen::VectorXd q = nominal_state_;
  for (std::size_t wp_idx = 0; wp_idx < traj->getWayPointCount(); ++wp_idx) {
    moveit::core::RobotState& wp = *traj->getWayPointPtr(wp_idx);

    if (wp_idx == 0) {
      // Seed all joints (including passive and virtual tool joints) from the
      // start waypoint so LM stays on the current configuration branch.
      for (std::size_t j = 1; j < pin_names.size(); ++j) {
        const std::string& jname = pin_names[j];
        if (pin_model.joints[j].nv() == 1 && wp.getRobotModel()->hasJointModel(jname)) {
          q(pin_model.joints[j].idx_v()) = wp.getVariablePosition(jname);
        }
      }
    }

    for (const auto& jname : fixed_joints) {
      const auto jid = pin_model.getJointId(jname);
      q(pin_model.joints[jid].idx_v()) = wp.getVariablePosition(jname);
    }

    auto [q_closed, closed_ok] = robot_model::solveConstraints(
      *clk_model_, group_mask, &q, constraint_tol_, max_lm_iterations_, lm_damping_);
    if (!closed_ok) {
      RCLCPP_WARN(
        getLogger(),
        "Failed to close loop at waypoint %zu/%zu (h_norm=%.3e, valid=%d)",
        wp_idx + 1, traj->getWayPointCount(),
        clk_model_->h(&q_closed).norm(),
        static_cast<int>(clk_model_->isStateValid(&q_closed)));
      res.error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      return;
    }
    q = q_closed;

    // Write all solved joints (active + passive) back into the MoveIt RobotState.
    for (std::size_t j = 1; j < pin_names.size(); ++j) {
      const std::string& jname = pin_names[j];
      if (pin_model.joints[j].nv() == 1 && wp.getRobotModel()->hasJointModel(jname)) {
        wp.setVariablePosition(jname, q(pin_model.joints[j].idx_v()));
      }
    }
    wp.update();
  }

  // Publish full-mechanism DisplayTrajectory so RViz animates all closed-loop arms
  // (MoveIt's default DisplayMotionPath only serializes req.group_name joints).
  if (display_pub_) {
    moveit_msgs::msg::DisplayTrajectory display_msg;
    display_msg.model_id = traj->getRobotModel()->getName();
    moveit::core::robotStateToRobotStateMsg(
      traj->getFirstWayPoint(), display_msg.trajectory_start);

    moveit_msgs::msg::RobotTrajectory rt_msg;
    for (std::size_t j = 1; j < pin_names.size(); ++j) {
      const std::string& jname = pin_names[j];
      if (pin_model.joints[j].nv() == 1 && traj->getRobotModel()->hasJointModel(jname)) {
        rt_msg.joint_trajectory.joint_names.push_back(jname);
      }
    }
    for (std::size_t wp_idx = 0; wp_idx < traj->getWayPointCount(); ++wp_idx) {
      const moveit::core::RobotState& wp = traj->getWayPoint(wp_idx);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.reserve(rt_msg.joint_trajectory.joint_names.size());
      for (const auto& jname : rt_msg.joint_trajectory.joint_names) {
        pt.positions.push_back(wp.getVariablePosition(jname));
      }
      pt.time_from_start = rclcpp::Duration::from_seconds(
        traj->getWayPointDurationFromStart(wp_idx));
      rt_msg.joint_trajectory.points.push_back(std::move(pt));
    }
    display_msg.trajectory.push_back(std::move(rt_msg));
    display_pub_->publish(display_msg);
  }
}

}  // namespace clk

PLUGINLIB_EXPORT_CLASS(
  clk::CloseLoopTrajectoryAdapter, planning_interface::PlanningResponseAdapter)
