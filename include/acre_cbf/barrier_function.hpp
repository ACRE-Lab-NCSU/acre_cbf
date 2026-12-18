/**
 *  @file barrier_function.hpp
 *  @brief Plugin interface for Control Barrier Functions used by the safety filter.
 *  @author Nicholas Sutton
 *  @date 2026-12-17
 *
 *  Copyright 2026 Nicholas Sutton
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 */

#pragma once

#include <string>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include <acre_core/dynamics/dynamics_model.hpp>

namespace acre_cbf {

/**
 *  @struct BarrierValue
 *  @brief The result of evaluating barrier at the current state.
 */
struct BarrierValue
{
  double h = 0.0;          ///< Barrier value. h >= 0 means safe.
  Eigen::VectorXd grad_x;  ///< Gradient of h with respect to the full state x (size state_dim).
  double alpha = 1.0;      ///< Class-K gain for this barrier.
};

/**
 *  @class BarrierFunction
 *  @brief Abstract barrier loaded by the safety filter through pluginlib.
 */
class BarrierFunction
{
public:
  virtual ~BarrierFunction() = default;

  /**
   * @brief Declares parameters and creates subscriptions.
   * @param node The safety filter node.
   * @param name Parameter namespace for this barrier (parameters are read as "<name>.<param>").
   */
  virtual void configure(rclcpp::Node& node, const std::string& name) = 0;

  /**
   * @brief Evaluates the barrier at state x.
   * @param x Current state
   * @param model The robot's dynamics model
   * @param out Output barrier value
   * @return false if the barrier cannot be evaluated
   */
  virtual bool evaluate(const Eigen::VectorXd& x,
                        const acre_core::DynamicsModel& model,
                        BarrierValue& out) const = 0;

protected:
  BarrierFunction() = default;
};

/**
 * @brief Converts the gradient of a position-based barrier to the full state.
 *
 * For a barrier h(p) defined over the workspace, evaluated at p = model.query_point(x),
 * the chain rule gives grad_x h = J(x)^T grad_p h.
 *
 * @param x Current state.
 * @param model The dynamics model.
 * @param grad_p Gradient of h with respect to the workspace point (world frame).
 * @return Gradient of h with respect to x.
 */
inline Eigen::VectorXd workspace_to_state_gradient(const Eigen::VectorXd& x,
                                                   const acre_core::DynamicsModel& model,
                                                   const Eigen::Vector3d& grad_p)
{
  return model.query_jacobian(x).transpose() * grad_p;
}

}  // namespace acre_cbf
