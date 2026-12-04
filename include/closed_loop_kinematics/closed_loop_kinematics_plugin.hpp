#ifndef CLOSED_LOOP_KINEMATICS__CLOSED_LOOP_KINEMATICS_PLUGIN_HPP_
#define CLOSED_LOOP_KINEMATICS__CLOSED_LOOP_KINEMATICS_PLUGIN_HPP_

#include <pinocchio/fwd.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#if __has_include(<moveit/kinematics_base/kinematics_base.hpp>)
#include <moveit/kinematics_base/kinematics_base.hpp>
#else
#include <moveit/kinematics_base/kinematics_base.h>
#endif

#if __has_include(<moveit/robot_model/robot_model.hpp>)
#include <moveit/robot_model/robot_model.hpp>
#else
#include <moveit/robot_model/robot_model.h>
#endif

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <robot_model/model/robot_model.hpp>

namespace clk
{

/**
 * @brief MoveIt 2 KinematicsBase plugin for closed-loop robots.
 *
 * Uses KDLKinematicsPlugin for Stage 1 open-chain EE pose IK and
 * Uses robot_model::inverseKinematics for Stage 1 serial-chain pose IK and
 * robot_model::levenbergMarquardt for Stage 2 loop closure and limit checks.
 */
class ClosedLoopKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  ClosedLoopKinematicsPlugin() = default;
  ~ClosedLoopKinematicsPlugin() override = default;

  /// Initialize KDLKinematicsPlugin, robot_model::RobotModel, and solver parameters.
  /// Initialize robot_model::RobotModel, joint masks, and solver parameters.
  bool initialize(
    const rclcpp::Node::SharedPtr& node,
    const moveit::core::RobotModel& robot_model,
    const std::string& group_name,
    const std::string& base_frame,
    const std::vector<std::string>& tip_frames,
    double search_discretization) override;

  /// Solve IK using the plugin's default timeout.
  bool getPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  /// Solve IK within @p timeout seconds.
  bool searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double timeout,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  /// Solve IK subject to per-joint @p consistency_limits around @p ik_seed_state.
  bool searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double timeout,
    const std::vector<double>& consistency_limits,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  /// Solve IK validated by MoveIt's @p solution_callback (e.g. collision checking).
  bool searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double timeout,
    std::vector<double>& solution,
    const IKCallbackFn& solution_callback,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  /// Solve IK with both @p consistency_limits and @p solution_callback.
  bool searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double timeout,
    const std::vector<double>& consistency_limits,
    std::vector<double>& solution,
    const IKCallbackFn& solution_callback,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  /// Compute FK for @p link_names (directly via KDL for EE groups, or after LM closure).
  /// Compute FK for @p link_names after closing all loop constraints.
  bool getPositionFK(
    const std::vector<std::string>& link_names,
    const std::vector<double>& joint_angles,
    std::vector<geometry_msgs::msg::Pose>& poses) const override;

  const std::vector<std::string>& getJointNames() const override { return joint_names_; }
  const std::vector<std::string>& getLinkNames() const override { return link_names_; }

private:
  /// Load and initialize Stage 1 KDLKinematicsPlugin via pluginlib.
  bool initKdlSolver(
    const rclcpp::Node::SharedPtr& node,
    const moveit::core::RobotModel& robot_model,
    const std::string& ee_group_name,
    const std::string& base_frame,
    const std::vector<std::string>& tip_frames,
    double search_discretization);

  /// Build robot_model::RobotModel, joint filter matrices, and nominal closed-loop seed.
  /// Build robot_model::RobotModel, group filter matrix, and nominal closed-loop seed.
  bool initRobotModel(const std::string& urdf_xml);

  /// Stage 2 callback: close loops with LM, verify limits/consistency, and forward callback.
  void validateClosedLoopIK(
    Eigen::VectorXd& q,
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ee_sol,
    const std::vector<double>& ik_seed_state,
    const std::vector<double>& consistency_limits,
    const IKCallbackFn& solution_callback,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code) const;

  /// Shared two-stage IK implementation for all getPositionIK / searchPositionIK overloads.
  bool solveIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double timeout,
    const std::vector<double>& consistency_limits,
    std::vector<double>& solution,
    const IKCallbackFn& solution_callback,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions& options) const;

  bool initialized_ = false;
  bool same_group_as_ee_ = true;
  std::vector<std::string> joint_names_;
  std::vector<std::string> link_names_;
  Eigen::VectorXi group_mask_;
  Eigen::MatrixXd F_group_;                     ///< Filter matrix selecting MoveIt group joints from q.
  Eigen::MatrixXd F_ee_;                        ///< Filter matrix selecting KDL EE joints from q.
  Eigen::VectorXd nominal_state_;

  pinocchio::FrameIndex base_frame_id_ = 0;

  double ik_tol_ = 1e-5;
  double ik_damping_ = 1e-6;
  int max_ik_iterations_ = 100;
  double constraint_tol_ = 1e-6;
  int max_lm_iterations_ = 100;
  int max_step_line_search_ = 10;

  std::unique_ptr<pluginlib::ClassLoader<kinematics::KinematicsBase>> kdl_loader_;
  std::shared_ptr<kinematics::KinematicsBase> kdl_solver_;

  /// Guards clk_model_ because KinematicsBase methods are const and may run concurrently.
  mutable std::mutex model_mutex_;
  mutable std::unique_ptr<robot_model::RobotModel> clk_model_;
};

}  // namespace clk

#endif  // CLOSED_LOOP_KINEMATICS__CLOSED_LOOP_KINEMATICS_PLUGIN_HPP_
