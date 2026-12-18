/**
 *  @file gauss_sdf_cbf.cpp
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
#include <cmath>
#include <memory>
#include <string>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/msg/odometry.hpp>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>

#include <octomap/octomap.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>

#include <opencv2/opencv.hpp>

/**
 *  @class GaussSdfCbf
 *  @brief A Signed Distance based Control Barrier Function that publishes a GridMap.
 */
class GaussSdfCbf : public rclcpp::Node {
public:
  GaussSdfCbf() : Node("gauss_sdf_cbf")
  {
    setup_params();

    // Setup subscribers and publishers
    octomap_sub_.subscribe(this, octomap_topic_);
    map_odom_sub_.subscribe(this, odom_topic_);

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10), octomap_sub_, map_odom_sub_);

    sync_->registerCallback(&GaussSdfCbf::octomap_callback, this);

    grid_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(map_topic_, 10);

    // create map
    map_.add("elevation"); // This does nothing but we need it so rviz does not crash :(
    map_.add(octomap_layer_);
    map_.add("obstacle_inflated");
    map_.add("sdf");
    map_.add("h");
    map_.add("grad_x");
    map_.add("grad_y");
    map_.setGeometry(
        grid_map::Length(size_x_, size_y_),
        resolution_,
        grid_map::Position(0.0, 0.0));
    map_.setFrameId(frame_id_);
  }

private:

  /**
   * @brief Publishes SDF GridMap by computing a smooth SDF from an OctoMap
   * @param octomap_msg The OctoMap message
   * @param odom_msg The robots odometry.
   */
  void octomap_callback(const octomap_msgs::msg::Octomap::ConstSharedPtr& octomap_msg,
                            const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg)
  {
    // TODO: We might need to do a coordiante frame transform here
    grid_map::Position robot_pos(odom_msg->pose.pose.position.x,
                                  odom_msg->pose.pose.position.y);
    map_.move(robot_pos);

    // Add octomap occupancy grid to gridmap as the obstacle layer
    if (!octomap_to_gridmap(octomap_msg)) return;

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

      // Layer holds the max occupancy probability
      const float prob = map_.at(octomap_layer_, buffer_index);
      bool occupied = prob >= occupancy_thres_;
      bool free     = prob <  occupancy_thres_;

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
        map_.at("h", buffer_index) = sdf_smooth.at<float>(i, j);
        map_.at("grad_x", buffer_index) = grad_x.at<float>(i, j);
        map_.at("grad_y", buffer_index) = grad_y.at<float>(i, j);
      }
    }

    // Publish map, stamped with the octomap's time so consumers can check its age
    map_.setTimestamp(rclcpp::Time(octomap_msg->header.stamp).nanoseconds());
    auto out_msg = grid_map::GridMapRosConverter::toMessage(map_);
    grid_map_pub_->publish(std::move(out_msg));
  }

  /**
   * @brief Applies Guassian Blur to a discrete SDF.
   * @param sdf_meters The discrete SDF, in meters.
   * @return The smoothed SDF, in meters.
   */
  cv::Mat apply_guassian_blur(const cv::Mat& sdf_meters)
  {
    // Use Gaussian blur to create a smooth sdf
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
   * @brief Infaltes obstacles in the GridMap using dialation.
   * @param not_free_u8 occupied space Matrix.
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
   * @brief Projects the OctoMap into the obstacle layer. Each cell holds the highest occupancy probability
   *        of the known voxels between min/max_obstacle_height in its column, or NaN if all are unknown.
   *        Use /octomap_full: /octomap_binary only carries occupied/free, so probabilities are clamped values.
   * @param octomap_msg The OctoMap message.
   * @return false if the message could not be converted to an OcTree.
   */
  bool octomap_to_gridmap(const octomap_msgs::msg::Octomap::ConstSharedPtr& octomap_msg)
  {
    std::unique_ptr<octomap::AbstractOcTree> abstract_tree(octomap_msgs::msgToMap(*octomap_msg));
    auto* octree = dynamic_cast<octomap::OcTree*>(abstract_tree.get());
    if (!octree) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "Could not convert OctoMap message to an OcTree.");
      return false;
    }

    const double octree_res = octree->getResolution();
    grid_map::Matrix& layer = map_[octomap_layer_];
    layer.setConstant(NAN);  // unknown by default

    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
      grid_map::Position p;
      map_.getPosition(*it, p);

      float max_prob = NAN;
      for (double z = min_obstacle_height_; z <= max_obstacle_height_; z += octree_res) {
        const octomap::OcTreeNode* node = octree->search(p.x(), p.y(), z);
        if (!node) continue;                    // unknown voxel
        const float prob = static_cast<float>(node->getOccupancy());
        if (std::isnan(max_prob) || prob > max_prob) max_prob = prob;
      }
      layer((*it)(0), (*it)(1)) = max_prob;
    }
    return true;
  }

  /**
   * @brief Registers and Validates Node input parameters.
   * @throw std::runtime_error if a parameter cannot be validated.
   */
  void setup_params() {
    // Register topic names
    octomap_topic_ = this->declare_parameter<std::string>("octomap_topic", "/octomap_full");

    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/Odometry");

    map_topic_ = this->declare_parameter<std::string>("map_topic", "/acre/gauss_sdf_cbf");

    // World frame of the octomap and odometry. The SDF map is published in this frame.
    frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_init");

    // Register and validate obstacle bounds
    min_obstacle_height_ = this->declare_parameter<double>("min_obstacle_height", 0.05);
    if (min_obstacle_height_< 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "min_obstacle_height must be >= 0, got %f.", min_obstacle_height_);
      throw std::runtime_error("Invalid min_obstacle_height parameter");
    }

    max_obstacle_height_ = this->declare_parameter<double>("max_obstacle_height", 0.50);
    if (max_obstacle_height_< 0.0f) {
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
    resolution_ = this->declare_parameter<double>("resolution", 0.10);
    if (resolution_ <= 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "resolution must be > 0.0, got %f.", resolution_);
      throw std::runtime_error("Invalid resolution parameter");
    }

    size_x_ = this->declare_parameter<double>("size_x", 8.00);
    if (size_x_ <= 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "size_x must be > 0.0, got %f.", size_x_);
      throw std::runtime_error("Invalid size_x parameter");
    }

    size_y_ = this->declare_parameter<double>("size_y", 8.0);
    if (size_y_ <= 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "size_y must be > 0.0 got %f.", size_y_);
      throw std::runtime_error("Invalid size_y parameter");
    }

    // Probability at or above which a voxel counts as occupied. octomap_server itself uses a
    // fixed 0.5; a higher value ignores voxels it is less sure about.
    occupancy_thres_ = this->declare_parameter<double>("occupancy_thres", 0.5);
    if (occupancy_thres_ <= 0.0 || occupancy_thres_ >= 1.0) {
      RCLCPP_ERROR(this->get_logger(), "occupancy_thres must be in (0, 1), got %f.", occupancy_thres_);
      throw std::runtime_error("Invalid occupancy_thres parameter");
    }

    // Register and validate SDF params
    sigma_ = this->declare_parameter<double>("sigma", 0.05);
    if (sigma_ < 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "sigma must be > 0.0.");
      throw std::runtime_error("Invalid sigma parameter");
    }

    obstacle_inflation_ = this->declare_parameter<double>("obstacle_inflation", 0.02);
    if (obstacle_inflation_ < 0.0f) {
      RCLCPP_ERROR(this->get_logger(), "obstacle_inflation must be >= 0.0, got %f.", obstacle_inflation_);
      throw std::runtime_error("Invalid obstacle_inflation parameter");
    }
    if (obstacle_inflation_ == 0.0f) {
      RCLCPP_INFO(this->get_logger(), "obstacle_inflation set to 0.0.");
    }
  }

  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
          octomap_msgs::msg::Octomap,
          nav_msgs::msg::Odometry
  >;
  
  static constexpr int OCCUPIED_VALUE = 255;
  static constexpr int FREE_VALUE = 0;

  std::string octomap_topic_;
  std::string odom_topic_;
  std::string map_topic_;
  std::string frame_id_;
  double min_obstacle_height_;
  double max_obstacle_height_;
  double resolution_;
  double size_x_;
  double size_y_;
  double occupancy_thres_;
  double sigma_;
  double obstacle_inflation_;
  grid_map::GridMap map_;
  const std::string octomap_layer_ = "obstacle";

  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
  message_filters::Subscriber<octomap_msgs::msg::Octomap> octomap_sub_;
  message_filters::Subscriber<nav_msgs::msg::Odometry> map_odom_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_; 
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GaussSdfCbf>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}