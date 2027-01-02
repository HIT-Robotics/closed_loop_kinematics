#ifndef CLOSED_LOOP_KINEMATICS__CLOSE_LOOP_TRAJECTORY_ADAPTER_HPP_
#define CLOSED_LOOP_KINEMATICS__CLOSE_LOOP_TRAJECTORY_ADAPTER_HPP_

#include <pinocchio/fwd.hpp>

#include <memory>
#include <mutex>
#include <string>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_model/model/robot_model.hpp>

namespace clk
{

/**
 * @brief MoveIt 2 PlanningResponseAdapter that populates passive/actuated parallel-chain
 * joints on every planned trajectory waypoint using robot_model::solveConstraints.
 *
 * This enables full-body closed-loop collision checking (via ValidateSolution) and
 * closed-loop trajectory previews in RViz (via DisplayMotionPath).
 */
class CloseLoopTrajectoryAdapter : public planning_interface::PlanningResponseAdapter
{
public:
  CloseLoopTrajectoryAdapter() = default;
  ~CloseLoopTrajectoryAdapter() override = default;

  void initialize(
    const rclcpp::Node::SharedPtr& node,
    const std::string& parameter_namespace) override;

  std::string getDescription() const override
  {
    return "Close kinematic loops on planned trajectories using robot_model::solveConstraints";
  }

  void adapt(
    const planning_scene::PlanningSceneConstPtr& planning_scene,
    const planning_interface::MotionPlanRequest& req,
    planning_interface::MotionPlanResponse& res) const override;

private:
  double constraint_tol_ = 1e-5;
  double lm_damping_ = 1e-6;
  int max_lm_iterations_ = 100;
  int max_init_iterations_ = 50;

  mutable std::mutex model_mutex_;
  mutable std::unique_ptr<robot_model::RobotModel> clk_model_;
  Eigen::VectorXd nominal_state_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_pub_;
};

}  // namespace clk

#endif  // CLOSED_LOOP_KINEMATICS__CLOSE_LOOP_TRAJECTORY_ADAPTER_HPP_
