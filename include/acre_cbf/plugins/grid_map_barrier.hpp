/**
 *  @file grid_map_barrier.hpp
 *  @brief Barrier plugin that reads h and its gradient from layers of a GridMap.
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

#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <rclcpp/rclcpp.hpp>

#include "acre_cbf/barrier_function.hpp"

namespace acre_cbf {

/**
 *  @class GridMapBarrier
 *  @brief Position-based barrier read from a GridMap published by a CBF node.
 *
 *  Parameters ("<name>."):
 *    topic         GridMap topic                      (default "/acre/gauss_sdf_cbf")
 *    h_layer       layer holding h                     (default "h")
 *    grad_x_layer  layer holding dh/dx                 (default "grad_x")
 *    grad_y_layer  layer holding dh/dy                 (default "grad_y")
 *    alpha         class-K gain, > 0                   (default 1.0)
 *    max_age       seconds before the map is stale
 */
class GridMapBarrier : public BarrierFunction
{
public:
  GridMapBarrier() = default;

  void configure(rclcpp::Node& node, const std::string& name) override;

  bool evaluate(const Eigen::VectorXd& x,
                const acre_core::DynamicsModel& model,
                BarrierValue& out) const override;

  /**
   * @brief Replaces the stored map. Called by the subscription; public for testing.
   * @param map The new map.
   * @param stamp Time the map was produced.
   */
  void set_map(const grid_map::GridMap& map, const rclcpp::Time& stamp);

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_ = rclcpp::get_logger("grid_map_barrier");
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr map_sub_;

  std::string h_layer_;
  std::string grad_x_layer_;
  std::string grad_y_layer_;
  double alpha_ = 1.0;
  double max_age_ = 0.5;

  grid_map::GridMap map_;
  rclcpp::Time map_stamp_;
  bool have_map_ = false;
};

}  // namespace acre_cbf
