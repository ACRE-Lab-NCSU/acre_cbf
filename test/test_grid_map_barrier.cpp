/**
 *  @file test_grid_map_barrier.cpp
 *  @brief Checks GridMapBarrier + closed_form_cbf against the original unicycle filter math.
 */

#include <cmath>
#include <limits>
#include <memory>

#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <acre_core/dynamics/unicycle.hpp>

#include "acre_cbf/closed_form_cbf.hpp"
#include "acre_cbf/plugins/grid_map_barrier.hpp"

namespace {

// h(x, y) = A x + B y + C, which linear interpolation reproduces exactly.
constexpr double A = 0.6, B = -0.8, C = 0.05;

grid_map::GridMap make_map()
{
  grid_map::GridMap map({"h", "grad_x", "grad_y"});
  map.setGeometry(grid_map::Length(4.0, 4.0), 0.1, grid_map::Position(0.0, 0.0));
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    map.at("h", *it) = static_cast<float>(A * pos.x() + B * pos.y() + C);
    map.at("grad_x", *it) = static_cast<float>(A);
    map.at("grad_y", *it) = static_cast<float>(B);
  }
  return map;
}

// The filter as it was written in gauss_sdf_cbf / the old safety_filter.cpp.
Eigen::Vector2d original_filter(double x, double y, double theta, double l, double alpha,
                                const Eigen::Vector2d& nominal)
{
  const double px = x + l * std::cos(theta), py = y + l * std::sin(theta);
  const double h = A * px + B * py + C, hx = A, hy = B;
  Eigen::Vector3d grad_h(hx, hy, l * (-hx * std::sin(theta) + hy * std::cos(theta)));
  Eigen::Matrix<double, 3, 2> g;
  g << std::cos(theta), 0.0, std::sin(theta), 0.0, 0.0, 1.0;
  Eigen::RowVector2d L_g = grad_h.transpose() * g;
  double eta = 0.0;
  if (L_g.squaredNorm() > 1e-9) eta = -(L_g.dot(nominal) + alpha * h) / L_g.squaredNorm();
  return nominal + std::max(0.0, eta) * L_g.transpose();
}

class GridMapBarrierTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"obstacles.alpha", 1.5}, {"obstacles.max_age", 0.5}});
    node_ = std::make_shared<rclcpp::Node>("test_node", options);
    barrier_.configure(*node_, "obstacles");
  }

  std::shared_ptr<rclcpp::Node> node_;
  acre_cbf::GridMapBarrier barrier_;
  acre_core::Unicycle model_{0.15};
};

TEST_F(GridMapBarrierTest, MatchesOriginalFilter)
{
  barrier_.set_map(make_map(), node_->now());

  for (double theta : {0.0, 0.7, 2.0, -2.5}) {
    for (const auto& nominal : {Eigen::Vector2d(0.5, 0.0), Eigen::Vector2d(0.8, -0.3),
                                Eigen::Vector2d(-0.2, 0.4)}) {
      const Eigen::Vector3d x(0.3, -0.2, theta);
      acre_cbf::BarrierValue value;
      ASSERT_TRUE(barrier_.evaluate(x, model_, value));
      const Eigen::VectorXd safe = acre_cbf::closed_form_cbf(x, model_, value, nominal);
      const Eigen::Vector2d expected = original_filter(0.3, -0.2, theta, 0.15, 1.5, nominal);
      EXPECT_NEAR(safe(0), expected(0), 1e-5) << "theta=" << theta;
      EXPECT_NEAR(safe(1), expected(1), 1e-5) << "theta=" << theta;
    }
  }
}

TEST_F(GridMapBarrierTest, FilterActuallyIntervenes)
{
  // Driving straight down the gradient into h < 0 must be corrected.
  barrier_.set_map(make_map(), node_->now());
  const double theta = std::atan2(-B, -A);  // facing toward decreasing h
  const Eigen::Vector3d x(0.0, 0.0, theta);
  acre_cbf::BarrierValue value;
  ASSERT_TRUE(barrier_.evaluate(x, model_, value));
  const Eigen::Vector2d nominal(1.0, 0.0);
  const Eigen::VectorXd safe = acre_cbf::closed_form_cbf(x, model_, value, nominal);
  EXPECT_LT(safe(0), nominal(0));
  const Eigen::RowVectorXd Lg_h = value.grad_x.transpose() * model_.g(x);
  EXPECT_GE(Lg_h.dot(safe) + value.alpha * value.h, -1e-9);  // constraint holds
}

TEST_F(GridMapBarrierTest, InvalidWithoutMap)
{
  acre_cbf::BarrierValue value;
  EXPECT_FALSE(barrier_.evaluate(Eigen::Vector3d(0, 0, 0), model_, value));
}

TEST_F(GridMapBarrierTest, InvalidWhenStale)
{
  barrier_.set_map(make_map(), node_->now() - rclcpp::Duration::from_seconds(2.0));
  acre_cbf::BarrierValue value;
  EXPECT_FALSE(barrier_.evaluate(Eigen::Vector3d(0, 0, 0), model_, value));
}

TEST_F(GridMapBarrierTest, InvalidOutsideMap)
{
  barrier_.set_map(make_map(), node_->now());
  acre_cbf::BarrierValue value;
  EXPECT_FALSE(barrier_.evaluate(Eigen::Vector3d(5.0, 0, 0), model_, value));
}

TEST_F(GridMapBarrierTest, InvalidOnNaN)
{
  auto map = make_map();
  map["h"].setConstant(std::numeric_limits<float>::quiet_NaN());
  barrier_.set_map(map, node_->now());
  acre_cbf::BarrierValue value;
  EXPECT_FALSE(barrier_.evaluate(Eigen::Vector3d(0, 0, 0), model_, value));
}

TEST_F(GridMapBarrierTest, RejectsMapMissingLayers)
{
  grid_map::GridMap map({"h"});
  map.setGeometry(grid_map::Length(4.0, 4.0), 0.1);
  barrier_.set_map(map, node_->now());
  acre_cbf::BarrierValue value;
  EXPECT_FALSE(barrier_.evaluate(Eigen::Vector3d(0, 0, 0), model_, value));
}

}  // namespace
