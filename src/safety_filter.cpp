/**
 *  @file safety_filter.cpp
 *  @brief Filters nominal velocity commands through a Control Barrier Function.
 *         The dynamics model and the barrier are pluginlib plugins chosen by parameters.
 *  @author Nicholas Sutton
 *  @date 2026-07-20
 *
 *  Copyright 2026 Nicholas Sutton
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 */

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>

#include <acre_core/dynamics/dynamics_model.hpp>

#include "acre_cbf/barrier_function.hpp"
#include "acre_cbf/closed_form_cbf.hpp"

/**
 *  @class SafetyFilter
 *  @brief Takes nominal commands from a controller and publishes the closest safe command.
 */
class SafetyFilter : public rclcpp::Node {
public:
  SafetyFilter() : Node("safety_filter")
  {
    setup_params();

    // Dynamics model
    const auto model_type = declare_parameter<std::string>("dynamics_model", "acre_core::Unicycle");
    model_ = model_loader_.createSharedInstance(model_type);
    model_->configure(*this, "dynamics");
    if (model_->query_relative_degree() != 1) {
      throw std::runtime_error("Closed-form CBF filter requires degree one dynamics model.");
    }

    const auto barrier_names = declare_parameter<std::vector<std::string>>(
        "barriers", std::vector<std::string>{});
    if (barrier_names.size() != 1) {
      throw std::runtime_error("The safety filter should have one CBF, got " +
                               std::to_string(barrier_names.size()) + ".");
    }
    
    for (const auto& name : barrier_names) {
      const auto type = declare_parameter<std::string>(name + ".plugin", "");
      if (type.empty()) {
        throw std::runtime_error("Barrier '" + name + "' has no " + name + ".plugin parameter.");
      }
      auto barrier = barrier_loader_.createSharedInstance(type);
      barrier->configure(*this, name);
      barriers_.push_back(barrier);
      RCLCPP_INFO(get_logger(), "Loaded barrier '%s' (%s)", name.c_str(), type.c_str());
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) {
          latest_odom_ = *msg;
        });

    nominal_cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        nominal_cmd_topic_, 10,
        std::bind(&SafetyFilter::safety_filter_callback, this, std::placeholders::_1));

    safe_cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(safe_cmd_topic_, 10);

    RCLCPP_INFO(get_logger(), "Safety filter ready: %s -> %s with model %s",
                nominal_cmd_topic_.c_str(), safe_cmd_topic_.c_str(), model_type.c_str());
  }

private:

  /**
   * @brief Filters a nominal command through the CBF and publishes the safe command.
   * @param nominal_cmd_msg The nominal velocity command.
   */
  void safety_filter_callback(const geometry_msgs::msg::TwistStamped& nominal_cmd_msg)
  {
    if (!latest_odom_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No odometry yet, publishing zero.");
      publish_zero(nominal_cmd_msg.header);
      return;
    }

    // Robot-specific pieces all come from the model
    const Eigen::VectorXd state = model_->state_from_odom(*latest_odom_);
    const Eigen::VectorXd u_nom = model_->input_from_twist(state, nominal_cmd_msg.twist);

    // The barrier evaluates itself at the current state
    acre_cbf::BarrierValue barrier;
    if (!barriers_.front()->evaluate(state, *model_, barrier)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Barrier invalid, publishing zero.");
      publish_zero(nominal_cmd_msg.header);
      return;
    }

    const Eigen::VectorXd u_safe = acre_cbf::closed_form_cbf(state, *model_, barrier, u_nom);

    geometry_msgs::msg::TwistStamped out;
    out.header = nominal_cmd_msg.header;
    out.twist = model_->twist_from_input(state, u_safe);
    safe_cmd_pub_->publish(out);
  }

  /**
   * @brief Publishes a zero velocity command.
   * @param header Header to copy onto the command.
   */
  void publish_zero(const std_msgs::msg::Header& header)
  {
    geometry_msgs::msg::TwistStamped out;
    out.header = header;
    safe_cmd_pub_->publish(out);
  }

  /**
   * @brief Registers Node input parameters.
   */
  void setup_params()
  {
    nominal_cmd_topic_ = declare_parameter<std::string>("nominal_cmd_topic", "/acre/nominal_cmd");
    safe_cmd_topic_    = declare_parameter<std::string>("safe_cmd_topic", "/cmd_vel");
    odom_topic_        = declare_parameter<std::string>("odom_topic", "/Odometry");
  }

  std::string nominal_cmd_topic_;
  std::string safe_cmd_topic_;
  std::string odom_topic_;

  // Each loader is declared before the instances it creates, so the instances are
  // destroyed first and the plugin libraries are never unloaded while in use.
  pluginlib::ClassLoader<acre_core::DynamicsModel> model_loader_{
      "acre_core", "acre_core::DynamicsModel"};
  std::shared_ptr<acre_core::DynamicsModel> model_;

  pluginlib::ClassLoader<acre_cbf::BarrierFunction> barrier_loader_{
      "acre_cbf", "acre_cbf::BarrierFunction"};
  std::vector<std::shared_ptr<acre_cbf::BarrierFunction>> barriers_;

  std::optional<nav_msgs::msg::Odometry> latest_odom_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr nominal_cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr safe_cmd_pub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SafetyFilter>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
