/**
 *  @file sdf_cbf.cpp
 *  @brief Creates a local Signed Distance Field GridMap that can be used as a Control Barrier Function.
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

#include "rclcpp/rclcpp.hpp"
#include <tf2/utils.h>
#include <mutex>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_core/Polygon.hpp>
#include <grid_map_core/iterators/PolygonIterator.hpp>
#include <grid_map_cv/grid_map_cv.hpp>
#include <grid_map_core/iterators/LineIterator.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

#include <opencv2/opencv.hpp>

/**
 *  @class sdfCbf
 *  @brief A Signed Distance based Control Barrier Function that publishes a GridMap.
 */
class SdfCbf : public rclcpp::Node {
public:
  SdfCbf() : Node("sdf_cbf")
  {
    setup_params();

    // Setup subscribers and publishers
    point_cloud_sub_.subscribe(this, point_cloud_topic_);
    map_odom_sub_.subscribe(this, odom_topic_);

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10), point_cloud_sub_, map_odom_sub_);

    sync_->registerCallback(&SdfCbf::point_cloud_callback, this);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 10,
        std::bind(&SdfCbf::odom_callback, this, std::placeholders::_1));

    nominal_cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        nominal_cmd_topic_, 10,
        std::bind(&SdfCbf::safety_filter_callback, this, std::placeholders::_1));

    grid_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>("/acre/sdf_cbf", 10);
    safe_cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);

    // create map
    // "obstacle" holds a log-odds occupancy value. 0.0 = neutral/unknown (p=0.5).
    // Cells that have never been observed, or were just reset by map_.move(),
    // are NaN, which naturally falls outside both the occupied/free thresholds below.
    map_.add("elevation"); // This does nothing but we need it so rviz does not crash :(
    map_.add("obstacle", 0.0f);
    map_.add("obstacle_inflated", 0.0f);
    map_.add("sdf");
    map_.add("sdf_gaussian");
    map_.add("sdf_grad_x");
    map_.add("sdf_grad_y");
    map_.setGeometry(
        grid_map::Length(size_x_, size_y_),
        resolution_,
        grid_map::Position(0.0, 0.0));
    map_.setFrameId("camera_init"); // !TODO: Give the sdf its own frame
  }

private:

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_position_ = msg->pose.pose.position;
    latest_odom_orientation_ = msg->pose.pose.orientation;
  }

  /**
   * @brief Registers and Validates Node input parameters.
   * @throw std::runtime_error if a parameter cannot be validated.
   */
  void setup_params() {
    // Register topic names
    this->declare_parameter("point_cloud_topic", "/cloud_registered");
    this->get_parameter("point_cloud_topic", point_cloud_topic_);

    this->declare_parameter("odom_topic", "/Odometry");
    this->get_parameter("odom_topic", odom_topic_);

    this->declare_parameter("nominal_cmd_topic", "/acre/nominal_cmd");
    this->get_parameter("nominal_cmd_topic", nominal_cmd_topic_);

    this->declare_parameter("safe_cmd_topic", "/cmd_vel");
    this->get_parameter("safe_cmd_topic", safe_cmd_topic_);

    // Register and validate obstacle bounds
    this->declare_parameter("min_obstacle_height", 0.05);
    this->get_parameter("min_obstacle_height", min_obstacle_height_);
    if (min_obstacle_height_< 0.0) {
      RCLCPP_ERROR(this->get_logger(), "min_obstacle_height must be >= 0, got %f.", min_obstacle_height_);
      throw std::runtime_error("Invalid min_obstacle_height parameter");
    }
    this->declare_parameter("max_obstacle_height", 0.50);
    this->get_parameter("max_obstacle_height", max_obstacle_height_);
    if (max_obstacle_height_< 0.0) {
      RCLCPP_ERROR(this->get_logger(), "max_obstacle_height must be >= 0, got %f.", max_obstacle_height_);
      throw std::runtime_error("Invalid max_obstacle_height parameter");
    }
    if (max_obstacle_height_ <= min_obstacle_height_) {
      RCLCPP_ERROR(this->get_logger(),
          "max_obstacle_height (%f) must be greater than min_obstacle_height (%f).",
          max_obstacle_height_, min_obstacle_height_);
      throw std::runtime_error("Invalid obstacle height range");
    }

    // Register and validate map params
    this->declare_parameter("resolution", 0.10);
    this->get_parameter("resolution", resolution_);
    if (resolution_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "resolution must be > 0, got %f.", resolution_);
      throw std::runtime_error("Invalid resolution parameter");
    }
    this->declare_parameter("size_x", 8.00);
    this->get_parameter("size_x", size_x_);
    if (size_x_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "size_x must be > 0, got %f.", size_x_);
      throw std::runtime_error("Invalid size_x parameter");
    }
    this->declare_parameter("size_y", 8.0);
    this->get_parameter("size_y", size_y_);
    if (size_y_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "size_y must be > 0, got %f.", size_y_);
      throw std::runtime_error("Invalid size_y parameter");
    }

    this->declare_parameter("min_hits", 2);
    this->get_parameter("min_hits", min_hits_);

    this->declare_parameter("min_hit_ratio", 0.3);
    this->get_parameter("min_hit_ratio", min_hit_ratio_);

    // Register and Validate sdf/cbf params
    this->declare_parameter("sigma", 0.05);
    this->get_parameter("sigma", sigma_);
    if (sigma_ < 0.0) {
      RCLCPP_ERROR(this->get_logger(), "sigma must be > 0.");
      throw std::runtime_error("Invalid sigma parameter");
    }

    this->declare_parameter("obstacle_inflation", 0.02);
    this->get_parameter("obstacle_inflation", obstacle_inflation_);
    if (obstacle_inflation_ < 0.0) {
      RCLCPP_ERROR(this->get_logger(), "obstacle_inflation must be >= 0, got %f.", obstacle_inflation_);
      throw std::runtime_error("Invalid obstacle_inflation parameter");
    }
    if (obstacle_inflation_ == 0.0) {
      RCLCPP_INFO(this->get_logger(), "obstacle_inflation set to 0. This disables obstacle inflation.");
    }

    // Register and validate robot params
    this->declare_parameter("robot_length", 0.7);
    this->get_parameter("robot_length", robot_length_);
    if (robot_length_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "robot_length must be > 0, got %f.", robot_length_);
      throw std::runtime_error("Invalid robot_length parameter");
    }

    this->declare_parameter("robot_width", 0.35);
    this->get_parameter("robot_width", robot_width_);
    if (robot_width_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "robot_width must be > 0, got %f.", robot_width_);
      throw std::runtime_error("Invalid rrobot_width parameter");
    }

    this->declare_parameter("lookahead_dist", 0.15);
    this->get_parameter("lookahead_dist", lookahead_dist_);
    if (lookahead_dist_ < 0.0) {
      RCLCPP_ERROR(this->get_logger(), "lookahead_dist must be > 0, got %f.", lookahead_dist_);
      throw std::runtime_error("Invalid lookahead_dist parameter");
    }

    this->declare_parameter("alpha", 1.0);
    this->get_parameter("alpha", alpha_);
    if (alpha_ <= 0.0) {
      RCLCPP_ERROR(this->get_logger(), "alpha must be > 0, got %f.", alpha_);
      throw std::runtime_error("Invalid alpha parameter");
    }
  }

  /**
   * @brief Clear grid_map cells that intersect with the robots body.
   * @param robot_pos the robots current position.
   * @param orientation the robots current orientation.
   */
  void clear_robot_footprint(const grid_map::Position& robot_pos,
                            const geometry_msgs::msg::Quaternion& orientation)
  {
    double yaw = tf2::getYaw(orientation);
    double cos_yaw = std::cos(yaw);
    double sin_yaw = std::sin(yaw);

    double half_length = robot_length_ / 2.0;
    double half_width = robot_width_ / 2.0;

    std::vector<Eigen::Vector2d> local_corners = {
      {half_length, half_width}, {half_length, -half_width},
      {-half_length, -half_width}, {-half_length, half_width}
    };

    grid_map::Polygon footprint;
    footprint.setFrameId(map_.getFrameId());
    for (const auto& c : local_corners) {
      double wx = robot_pos.x() + c.x() * cos_yaw - c.y() * sin_yaw;
      double wy = robot_pos.y() + c.x() * sin_yaw + c.y() * cos_yaw;
      footprint.addVertex(grid_map::Position(wx, wy));
    }

    // The robot's footprint is free so we make it as L_MIN
    for (grid_map::PolygonIterator it(map_, footprint); !it.isPastEnd(); ++it) {
      map_.at("obstacle", *it) = L_MIN;
    }
  }

  /**
   * @brief Traces a path from the robots current position to each point in the point cloud and marks visited cells as free.
   * @param robot_pos the robots current position.
   * @param pc Point Cloud to raytrace.
   */
  void raytrace_points(grid_map::Position& robot_pos, const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc) {
    grid_map::Index robot_index;
    if (!map_.getIndex(robot_pos, robot_index)) return;

    // Aggregate all points into per-cell counts, once per scan.
    std::map<std::pair<int,int>, CellVote> votes;
    for (const auto& pt : pc->points) {
      grid_map::Index idx;
      if (!map_.getIndex(grid_map::Position(pt.x, pt.y), idx)) continue;

      double h = pt.z - GROUND_PLANE_;
      // Check if the point falls within the height bounds
      bool in_band = (h > min_obstacle_height_ && h < max_obstacle_height_);

      auto& v = votes[{idx(0), idx(1)}]; // Create a vote for this cell
      v.index = idx;
      v.total_count++; // increment the point count for this cell
      if (in_band) v.in_band_count++; // If the point is in bounds
    }

    // Classifey each cell
    for (auto& [key, v] : votes) {
      // A Cell is considered occupied if enough points fall in that cell and if the ratio if
      // points in the height bounds and the total number of points for that cell is higher than the min
      bool occupied = (v.in_band_count >= min_hits_) &&
                (static_cast<double>(v.in_band_count) / v.total_count >= min_hit_ratio_);

      // Trace a ray from the robots position to the cell
      grid_map::LineIterator line(map_, robot_index, v.index);
      for (; !line.isPastEnd(); ++line) {
        grid_map::Index idx(*line);
        bool is_endpoint = (idx(0) == v.index(0) && idx(1) == v.index(1));

        float increment;
        if (is_endpoint) {
          if (!occupied) continue; // Insufficent points for this endpoint.
          increment = L_OCC;
        } else {
          increment = L_FREE;
        }

        // Apply Log odds
        float prior = std::isnan(map_.at("obstacle", idx)) ? 0.0f : map_.at("obstacle", idx);
        map_.at("obstacle", idx) = std::clamp(prior + increment, L_MIN, L_MAX);
      }
    }
  }

  /**
   * @brief Infaltes obstacles in the GridMap using dialation.
   * @param not_free_u8 occupied and unknown space Matrix.
   * @param buffer_start Map start index.
   * @param buffer_size Map size.
   * @param rows Number of rows in the map.
   * @param cols Number of cols in the map.
   * @return A matrix of infalted obstacles
   */
  cv::Mat inflate_obstacles(const cv::Mat& not_free_u8, const grid_map::Index buffer_start, 
                          const grid_map::Size buffer_size, const int rows, const int cols)
  {
    int inflation_px = static_cast<int>(std::round(obstacle_inflation_ / map_.getResolution()));
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                                cv::Size(2 * inflation_px + 1, 2 * inflation_px + 1));
    cv::Mat not_free_inflated;
    cv::dilate(not_free_u8, not_free_inflated, kernel);

    for (int i = 0; i < rows; ++i) {
      for (int j = 0; j < cols; ++j) {
        grid_map::Index unwrapped_index(i, j);
        grid_map::Index buffer_index =
            grid_map::getBufferIndexFromIndex(unwrapped_index, buffer_size, buffer_start);
        map_.at("obstacle_inflated", buffer_index) =
            static_cast<float>(not_free_inflated.at<uint8_t>(i, j));
      }
    }

    return not_free_inflated;
  }

  /**
   * @brief Decays accumulated log-odds confidence toward neutral (0.0) each frame,
   *        so that stale evidence (e.g. from objects that have since moved) fades
   *        out over time rather than persisting until directly overwritten.
   */
  void decay_obstacle_layer()
  {
    grid_map::Matrix& obstacle_layer = map_["obstacle"];
    obstacle_layer *= DECAY_FACTOR;
  }

  /**
   * @brief Applies Guassian Blur to a discrete SDF.
   * @param sdf_meters The raw (unsmoothed) SDF, in meters.
   * @return A smooth sdf matrix
   */
  cv::Mat apply_guassian_blur(const cv::Mat& sdf_meters)
  {
    // Use Gaussian blur to create a smooth sdf from a grid
    double sigma_px = sigma_ / map_.getResolution();
    int ksize = 2 * static_cast<int>(std::ceil(3.0 * sigma_px)) + 1; // kernal size needs to be odd
    cv::Mat sdf_smooth;
    cv::GaussianBlur(sdf_meters, sdf_smooth, cv::Size(ksize, ksize), sigma_px);

    return sdf_smooth;
  }

  /**
   * @brief Computes the gradient of the smoothed SDF in meters.
   * @param sdf_smooth The blurred SDF, in meters.
   * @return {grad_x, grad_y} as a pair of CV_32F matrices, same size as sdf_smooth.
   */
  std::pair<cv::Mat, cv::Mat> compute_sdf_gradient(const cv::Mat& sdf_smooth)
  {
    cv::Mat grad_x, grad_y;
 
    // ksize = 1 gives the un-smoothed central-difference kernel [-1, 0, 1].
    cv::Sobel(sdf_smooth, grad_x, CV_32F, 1, 0, 1);
    cv::Sobel(sdf_smooth, grad_y, CV_32F, 0, 1, 1);
 
    double scale = 1.0 / (2.0 * map_.getResolution());
    grad_x *= scale;
    grad_y *= scale;
 
    return {grad_x, grad_y};
  }

  /**
   * @brief Publishes SDF GridMap by computing a smooth SDF from a point cloud
   * @param cloud_msg The point cloud message
   * @param odom_msg The robots odometry.
   */
  void point_cloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
                            const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg)
  {
    // TODO: We might need to do a coordiante frame transform here
    grid_map::Position robot_pos(odom_msg->pose.pose.position.x,
                                  odom_msg->pose.pose.position.y);
    map_.move(robot_pos);

    decay_obstacle_layer(); 

    // convert and crop point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *pcl_cloud);

    grid_map::Position center = map_.getPosition();
    double half_x = map_.getLength().x() / 2.0;
    double half_y = map_.getLength().y() / 2.0;

    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(pcl_cloud);
    crop.setMin(Eigen::Vector4f(center.x() - half_x, center.y() - half_y, -std::numeric_limits<float>::max(), 1.0f));
    crop.setMax(Eigen::Vector4f(center.x() + half_x, center.y() + half_y,  std::numeric_limits<float>::max(), 1.0f));
    pcl::PointCloud<pcl::PointXYZ>::Ptr cropped_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    crop.filter(*cropped_cloud);

    // Raytrace each PC point
    raytrace_points(robot_pos, cropped_cloud);

    // Clear the area directly around the robot as free
    clear_robot_footprint(robot_pos, odom_msg->pose.pose.orientation);

    // compute SDF
    const int rows = map_.getSize()(0);
    const int cols = map_.getSize()(1);
    const grid_map::Size buffer_size = map_.getSize();
    const grid_map::Index buffer_start = map_.getStartIndex();

    // we need to store the cell info in u8 CV matrices
    cv::Mat not_free_u8(rows, cols, CV_8UC1, cv::Scalar(0));
    cv::Mat free_u8(rows, cols, CV_8UC1, cv::Scalar(0));

    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
      const grid_map::Index buffer_index(*it);
      const grid_map::Index unwrapped_index =
          grid_map::getIndexFromBufferIndex(buffer_index, buffer_size, buffer_start);

      const float log_odds = map_.at("obstacle", buffer_index);
      bool occupied = log_odds > OCCUPIED_THRESHOLD;
      bool free     = log_odds < FREE_THRESHOLD;

      // Unknown cells are left out of both masks (0 in each), so the distance
      // transform below treats them as neither obstacle or free 
      not_free_u8.at<uint8_t>(unwrapped_index(0), unwrapped_index(1)) =
          occupied ? OCCUPIED_VALUE : FREE_VALUE;
      free_u8.at<uint8_t>(unwrapped_index(0), unwrapped_index(1)) =
          free ? OCCUPIED_VALUE : FREE_VALUE;
    }

    // Inflate obstacles using dilation
    cv::Mat not_free_inflated = inflate_obstacles(not_free_u8, buffer_start, buffer_size, rows, cols);

    // Computer the distance transform for free and occupied space (this is a discrete sdf)
    cv::Mat dist_to_obstacle, dist_to_free;
    cv::distanceTransform(OCCUPIED_VALUE - not_free_inflated, dist_to_obstacle, cv::DIST_L2, cv::DIST_MASK_PRECISE); // zero at not_free
    cv::distanceTransform(OCCUPIED_VALUE - free_u8,           dist_to_free,     cv::DIST_L2, cv::DIST_MASK_PRECISE); // zero at free

    // Add sdf layer into the gridmap
    cv::Mat sdf_cells = dist_to_obstacle - dist_to_free;
    cv::Mat sdf_meters = sdf_cells * map_.getResolution();
    for (int i = 0; i < rows; ++i) {
      for (int j = 0; j < cols; ++j) {
        grid_map::Index unwrapped_index(i, j);
        grid_map::Index buffer_index =
            grid_map::getBufferIndexFromIndex(unwrapped_index, buffer_size, buffer_start);
        map_.at("sdf", buffer_index) = sdf_meters.at<float>(i, j);
      }
    }

    // Use Gaussian blur to create a smooth sdf from a grid
    cv::Mat sdf_smooth = apply_guassian_blur(sdf_meters);
    auto [grad_x, grad_y] = compute_sdf_gradient(sdf_smooth); // get gradients from smoothed sdf

    // Add sdf gaussian layer into the gridmap
    for (int i = 0; i < rows; ++i) {
      for (int j = 0; j < cols; ++j) {
        grid_map::Index unwrapped_index(i, j);
        grid_map::Index buffer_index =
            grid_map::getBufferIndexFromIndex(unwrapped_index, buffer_size, buffer_start);
        map_.at("sdf_gaussian", buffer_index) = sdf_smooth.at<float>(i, j);
        map_.at("sdf_grad_x", buffer_index) = grad_x.at<float>(i, j);
        map_.at("sdf_grad_y", buffer_index) = grad_y.at<float>(i, j);
      }
    }

    // Publish a read-only snapshot for safety_filter_callback to query, so the
    // safety filter never reads map_ directly while it's being mutated above.
    {
      std::lock_guard<std::mutex> lock(query_map_mutex_);
      query_map_ = map_;
    }

    // Publish map
    auto out_msg = grid_map::GridMapRosConverter::toMessage(map_);
    grid_map_pub_->publish(std::move(out_msg));
  }

  /**
   * @brief Interpolates the SDF barrier value and its gradient from the query snapshot at a world-frame position.
   *        Reads from query_map_ (not map_) so this can safely run concurrently with point_cloud_callback's
   *        in-progress map updates; all three values come from the same snapshot for consistency.
   * @param pos World-frame position to query.
   * @param h Interpolated sdf_gaussian value at pos (output).
   * @param hx Interpolated sdf_grad_x value at pos (output).
   * @param hy Interpolated sdf_grad_y value at pos (output).
   * @return false if pos is outside the snapshot's bounds (including before the first snapshot exists).
   */
  bool interpolate_barrier(const grid_map::Position& pos, float& h, float& hx, float& hy)
  {
    std::lock_guard<std::mutex> lock(query_map_mutex_);
    if (!query_map_.isInside(pos)) return false;
    try {
      h  = static_cast<float>(query_map_.atPosition("sdf_gaussian", pos, grid_map::InterpolationMethods::INTER_LINEAR));
      hx = static_cast<float>(query_map_.atPosition("sdf_grad_x",   pos, grid_map::InterpolationMethods::INTER_LINEAR));
      hy = static_cast<float>(query_map_.atPosition("sdf_grad_y",   pos, grid_map::InterpolationMethods::INTER_LINEAR));
    } catch (const std::out_of_range&) {
      return false;
    }
    return true;
  }

  /**
   * @brief Closed-form CBF-QP solution for unicycle kinematics with a scalar barrier h(x, y).
   */
  Eigen::Vector2d apply_cbf(const Eigen::Vector2d& nominal_cmd, double h,
                              const Eigen::Vector3d& grad_h, double theta)
  {
    // Take the Lie Derivative of h(x) over the control vector field g(x)
    Eigen::Matrix<double, 3, 2> g_x;
    g_x << std::cos(theta), 0.0,
          std::sin(theta), 0.0,
          0.0,             1.0;

    Eigen::RowVector2d L_g = grad_h.transpose() * g_x;

    // determine value of eta
    double eta = 0.0;
    if (L_g.squaredNorm() > 1e-9) {  // avoid divide-by-near-zero, not just exact zero
      eta = -(L_g.dot(nominal_cmd) + alpha_ * h) / L_g.squaredNorm();
    }

    return nominal_cmd + std::max(0.0, eta) * L_g.transpose();
  }

  /**
   * @brief Publishes SDF GridMap by computing a smooth SDF from a point cloud
   * @param cloud_msg The point cloud message
   * @param odom_msg The robots odometry.
   */
  void safety_filter_callback(const geometry_msgs::msg::TwistStamped& nominal_cmd_msg)
  {
    geometry_msgs::msg::Point pos;
    geometry_msgs::msg::Quaternion orientation;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      pos = latest_odom_position_;
      orientation = latest_odom_orientation_;
    }

    double theta = tf2::getYaw(orientation);
    grid_map::Position robot_pos(pos.x, pos.y);

    grid_map::Position lookahead_pos(
        robot_pos.x() + lookahead_dist_ * std::cos(theta),
        robot_pos.y() + lookahead_dist_ * std::sin(theta));

    float h, hx, hy;
    bool in_bounds = interpolate_barrier(lookahead_pos, h, hx, hy);

    if (!in_bounds) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "Lookahead point outside map bounds, publishing zero velocity.");
      geometry_msgs::msg::TwistStamped out_msg;
      out_msg.header = nominal_cmd_msg.header;
      out_msg.twist.linear.x = 0.0;
      out_msg.twist.angular.z = 0.0;
      safe_cmd_pub_->publish(out_msg);
      return;
    }

    Eigen::Vector3d grad_h;
    grad_h << hx, hy, lookahead_dist_ * (-hx * std::sin(theta) + hy * std::cos(theta));

    Eigen::Vector2d nominal_cmd(nominal_cmd_msg.twist.linear.x, nominal_cmd_msg.twist.angular.z);

    Eigen::Vector2d safe_cmd = apply_cbf(nominal_cmd, static_cast<double>(h), grad_h, theta);

    geometry_msgs::msg::TwistStamped out_msg;
    out_msg.header = nominal_cmd_msg.header;
    out_msg.twist.linear.x = safe_cmd(0);
    out_msg.twist.angular.z = safe_cmd(1);
    safe_cmd_pub_->publish(out_msg);
  }

  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
          sensor_msgs::msg::PointCloud2, 
          nav_msgs::msg::Odometry
  >;

  struct Endpoint {
    grid_map::Index index;
    float elevation;
    bool occupied;
  };

  struct CellVote {
    grid_map::Index index;
    int in_band_count = 0;
    int total_count = 0;
  };

  static constexpr int OCCUPIED_VALUE = 255;
  static constexpr int FREE_VALUE = 0;
  static constexpr double GROUND_PLANE_ = -0.37f;

  // log-odds increments for inverse sensor model
  static constexpr float L_OCC = 0.85f;   // positive: evidence of occupancy per hit
  static constexpr float L_FREE = -0.4f;  // negative: evidence of free space per ray pass-through

  // clamp bounds to prevent runaway confidence
  static constexpr float L_MIN = -2.0f;
  static constexpr float L_MAX = 3.5f;

  // classification thresholds on the accumulated log-odds value.
  static constexpr float OCCUPIED_THRESHOLD = 1.5f;  // ~p=0.82
  static constexpr float FREE_THRESHOLD = -0.7f;     // ~p=0.33

  static constexpr float DECAY_FACTOR = 0.98f;

  std::mutex odom_mutex_;
  geometry_msgs::msg::Point latest_odom_position_;
  geometry_msgs::msg::Quaternion latest_odom_orientation_;
  std::mutex query_map_mutex_;
  grid_map::GridMap query_map_;
  std::string point_cloud_topic_;
  std::string odom_topic_;
  std::string nominal_cmd_topic_;
  std::string safe_cmd_topic_;
  double min_obstacle_height_;
  double max_obstacle_height_;
  double resolution_;
  double size_x_;
  double size_y_;
  int min_hits_;
  double min_hit_ratio_;
  double sigma_;
  double obstacle_inflation_;
  double robot_length_;
  double robot_width_;
  double alpha_;
  double lookahead_dist_;
  grid_map::GridMap map_;

  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr nominal_cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr safe_cmd_pub_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> point_cloud_sub_;
  message_filters::Subscriber<nav_msgs::msg::Odometry> map_odom_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_; 
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SdfCbf>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}