/**
 *  @file grid_map_barrier.cpp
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

#include "acre_cbf/plugins/grid_map_barrier.hpp"

#include <cmath>
#include <stdexcept>

#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace acre_cbf {

void GridMapBarrier::configure(rclcpp::Node& node, const std::string& name)
{
  clock_  = node.get_clock();
  logger_ = node.get_logger().get_child(name);

  const auto topic = node.declare_parameter<std::string>(name + ".topic", "/acre/gauss_sdf_cbf");
  h_layer_      = node.declare_parameter<std::string>(name + ".h_layer", "h");
  grad_x_layer_ = node.declare_parameter<std::string>(name + ".grad_x_layer", "grad_x");
  grad_y_layer_ = node.declare_parameter<std::string>(name + ".grad_y_layer", "grad_y");
  alpha_        = node.declare_parameter<double>(name + ".alpha", 1.0);
  max_age_      = node.declare_parameter<double>(name + ".max_age", 0.5);

  if (alpha_ <= 0.0) {
    throw std::runtime_error(name + ".alpha must be > 0, got " + std::to_string(alpha_));
  }

  map_sub_ = node.create_subscription<grid_map_msgs::msg::GridMap>(
      topic, 10, [this](grid_map_msgs::msg::GridMap::SharedPtr msg) {
        grid_map::GridMap map;
        if (!grid_map::GridMapRosConverter::fromMessage(*msg, map)) {
          RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Failed to convert GridMap message.");
          return;
        }
        set_map(map, rclcpp::Time(msg->header.stamp, clock_->get_clock_type()));
      });

  RCLCPP_INFO(logger_, "GridMapBarrier on %s (h=%s, grad=%s/%s, alpha=%.3f)",
              topic.c_str(), h_layer_.c_str(), grad_x_layer_.c_str(), grad_y_layer_.c_str(),
              alpha_);
}

void GridMapBarrier::set_map(const grid_map::GridMap& map, const rclcpp::Time& stamp)
{
  for (const auto& layer : {h_layer_, grad_x_layer_, grad_y_layer_}) {
    if (!map.exists(layer)) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "GridMap has no layer '%s'.", layer.c_str());
      return;
    }
  }
  map_ = map;
  map_stamp_ = stamp;
  have_map_ = true;
}

bool GridMapBarrier::evaluate(const Eigen::VectorXd& x,
                              const acre_core::DynamicsModel& model,
                              BarrierValue& out) const
{
  // Check that a queryable map is available
  if (!have_map_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "No map received yet.");
    return false;
  }

  // Ensure that the map is within the max age range
  if (max_age_ > 0.0) {
    const double age = (clock_->now() - map_stamp_).seconds();
    if (age > max_age_) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Map is %.2f s old (max_age %.2f s).",
                           age, max_age_);
      return false;
    }
  }

  // Ensure that the query point is within the bounds of the map
  const Eigen::Vector3d p = model.query_point(x);
  const grid_map::Position pos(p.x(), p.y());
  if (!map_.isInside(pos)) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Query point (%.2f, %.2f) is outside the map.",
                         p.x(), p.y());
    return false;
  }

  // evaluate cbf
  double h, hx, hy;
  try {
    const auto interp = grid_map::InterpolationMethods::INTER_CUBIC;
    h  = map_.atPosition(h_layer_, pos, interp);
    hx = map_.atPosition(grad_x_layer_, pos, interp);
    hy = map_.atPosition(grad_y_layer_, pos, interp);
  } catch (const std::out_of_range&) {
    return false;
  }

  // Unknown cells are NaN
  if (!std::isfinite(h) || !std::isfinite(hx) || !std::isfinite(hy)) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Barrier is NaN at (%.2f, %.2f).",
                         p.x(), p.y());
    return false;
  }

  out.h = h;
  out.grad_x = workspace_to_state_gradient(x, model, Eigen::Vector3d(hx, hy, 0.0));
  out.alpha = alpha_;
  return true;
}

}  // namespace acre_cbf

PLUGINLIB_EXPORT_CLASS(acre_cbf::GridMapBarrier, acre_cbf::BarrierFunction)
