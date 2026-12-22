#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>

#include "armor_detector/pnp_solver.hpp"

namespace
{
using namespace rm_auto_aim;
const std::array<double, 9> k = {1000, 0, 640, 0, 1000, 512, 0, 0, 1};

TEST(ClassicPnp, PreservesExtendedDistortionAndReportsQuality)
{
  PlateGeometry geometry;
  geometry.small_width = 0.145;
  const std::vector<double> d = {0, 0, 0, 0, 0, 0.23, 0, 0};
  const cv::Mat r = (cv::Mat_<double>(3, 3) << 0, -1, 0, 0, 0, -1, 1, 0, 0);
  std::vector<cv::Point2f> points;
  cv::projectPoints(
    geometry.points(), r, cv::Vec3d(1.2, 0.35, 2.5), cv::Mat(k, true).reshape(1, 3), d, points);
  Armor armor{};
  armor.type = ArmorType::SMALL;
  armor.left_light.bottom = points[0];
  armor.left_light.top = points[1];
  armor.right_light.top = points[2];
  armor.right_light.bottom = points[3];
  PnPSolver solver(k, d, geometry);
  const auto result = solver.solve(armor, 1);
  ASSERT_TRUE(result.accepted) << result.reason;
  EXPECT_NEAR(result.translation_vector.at<double>(2), 2.5, 0.001);
  EXPECT_LT(result.reprojection_error_px, 0.01);
  EXPECT_GT(result.quality, 0);
  EXPECT_GT(result.yaw_std_rad, 0);
  EXPECT_GT(result.position_std_m, 0);
  EXPECT_EQ(result.solution_count, 2u);
  // Older classifier labels must not change the physical dimensions.
  armor.type = ArmorType::LARGE;
  armor.number = "guard";
  const auto legacy = solver.solve(armor, 1.1);
  ASSERT_TRUE(legacy.accepted);
  EXPECT_NEAR(legacy.translation_vector.at<double>(2), 2.5, 0.001);
  PnpFilterConfig config;
  config.max_depth_m = 2.0;
  EXPECT_EQ(PnPSolver(k, d, geometry, config).solve(armor, 1).reason, "invalid_depth");
  std::swap(armor.left_light.top, armor.left_light.bottom);
  EXPECT_FALSE(solver.solve(armor, 2).accepted);
  armor.type = ArmorType::INVALID;
  EXPECT_FALSE(solver.solve(armor, 3).accepted);
}

TEST(ClassicPnp, ValidatesCalibrationAndSizeMapping)
{
  for (int n : {4, 5, 8, 12, 14}) EXPECT_NO_THROW(PnPSolver(k, std::vector<double>(n)));
  for (int n : {0, 3, 6, 7, 9, 10, 11, 13, 15})
    EXPECT_THROW(PnPSolver(k, std::vector<double>(n)), std::invalid_argument);
  auto bad = k;
  bad[4] = 0;
  EXPECT_THROW(PnPSolver(bad, std::vector<double>(5)), std::invalid_argument);
  EXPECT_FALSE(validCalibration(k, std::vector<double>(4), "equidistant"));
  PlateGeometry geometry;
  EXPECT_NEAR(geometry.points()[0].y * 2, 0.135, 1e-6);
  geometry.height = 0;
  EXPECT_THROW(geometry.points(), std::invalid_argument);
}
}  // namespace
