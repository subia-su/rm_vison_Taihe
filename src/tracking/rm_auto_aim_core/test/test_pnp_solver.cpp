#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>
#include <vector>

#include "rm_auto_aim_core/pnp_solver.hpp"

namespace
{
using rm_auto_aim_core::ArmorGeometry;
using rm_auto_aim_core::ArmorSize;
using rm_auto_aim_core::CameraCalibration;
using rm_auto_aim_core::PnpObservation;
using rm_auto_aim_core::PnpSolver;
using rm_auto_aim_core::Transform3d;

std::vector<cv::Point3f> objectPoints(const ArmorGeometry & geometry)
{
  const float half_width = geometry.width / 2.0;
  const float half_height = geometry.height / 2.0;
  return {
    {0.0F, half_width, -half_height},
    {0.0F, half_width, half_height},
    {0.0F, -half_width, half_height},
    {0.0F, -half_width, -half_height},
  };
}

Eigen::Matrix3d armorRotation(double yaw, double incline)
{
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const double cp = std::cos(incline);
  const double sp = std::sin(incline);
  Eigen::Matrix3d rotation;
  rotation << cy * cp, -sy, cy * sp, sy * cp, cy, sy * sp, -sp, 0.0, cp;
  return rotation;
}
}  // namespace

TEST(PnpSolver, RecoversWorldPoseAndOptimizesYaw)
{
  CameraCalibration camera;
  camera.camera_matrix =
    (cv::Mat_<double>(3, 3) << 800.0, 0.0, 320.0, 0.0, 800.0, 320.0, 0.0, 0.0, 1.0);
  camera.distortion = cv::Mat::zeros(1, 5, CV_64F);

  ArmorGeometry small;
  small.width = 0.135;
  small.height = 0.055;
  small.incline = 15.0 * CV_PI / 180.0;
  ArmorGeometry large = small;
  large.width = 0.225;

  Transform3d gimbal_from_camera;
  Transform3d world_from_gimbal;
  PnpSolver solver(camera, gimbal_from_camera, world_from_gimbal, small, large);

  const double true_yaw = 0.45;
  const Eigen::Matrix3d world_from_armor = armorRotation(true_yaw, small.incline);
  const Eigen::Vector3d world_point(3.0, 0.8, 0.5);
  const cv::Mat rotation_matrix =
    (cv::Mat_<double>(3, 3) << world_from_armor(0, 0), world_from_armor(0, 1),
     world_from_armor(0, 2), world_from_armor(1, 0), world_from_armor(1, 1), world_from_armor(1, 2),
     world_from_armor(2, 0), world_from_armor(2, 1), world_from_armor(2, 2));
  cv::Mat rotation_vector;
  cv::Rodrigues(rotation_matrix, rotation_vector);
  const cv::Mat translation =
    (cv::Mat_<double>(3, 1) << world_point.x(), world_point.y(), world_point.z());
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(
    objectPoints(small), rotation_vector, translation, camera.camera_matrix, camera.distortion,
    image_points);

  PnpObservation observation;
  observation.key = "three";
  observation.size = ArmorSize::SMALL;
  for (std::size_t index = 0; index < image_points.size(); ++index) {
    observation.image_points[index] = image_points[index];
  }

  const auto result = solver.solve(observation);

  ASSERT_TRUE(result.accepted) << result.reason;
  EXPECT_NEAR(result.world_t_armor.x(), world_point.x(), 0.02);
  EXPECT_NEAR(result.world_t_armor.y(), world_point.y(), 0.02);
  EXPECT_NEAR(result.world_t_armor.z(), world_point.z(), 0.02);
  EXPECT_NEAR(result.world_yaw, true_yaw, 0.03);
  EXPECT_LT(result.reprojection_error_px, 0.5);
}

TEST(PnpSolver, NoncommutingExtrinsicsAndNegativeWorldHeight)
{
  CameraCalibration camera;
  camera.camera_matrix = (cv::Mat_<double>(3, 3) << 1000, 0, 640, 0, 1000, 512, 0, 0, 1);
  Transform3d gc, wg;
  gc.rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  gc.translation << 0.09, 0.02, 0.03;
  wg.rotation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY());
  wg.translation << 0.1, 0.05, 0.02;
  ArmorGeometry small;
  ArmorGeometry large = small;
  large.width = 0.225;
  PnpSolver solver(camera, gc, wg, small, large);
  for (auto size : {ArmorSize::SMALL, ArmorSize::LARGE}) {
    for (double yaw : {-0.35, 0.1, 0.65}) {
      const auto world = armorRotation(yaw, small.incline);
      const Eigen::Matrix3d rotation = (wg.rotation * gc.rotation).transpose() * world;
      cv::Mat r(3, 3, CV_64F);
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.at<double>(i, j) = rotation(i, j);
      std::vector<cv::Point2f> points;
      const Eigen::Vector3d t(0.15, 0.12, 3.0);
      cv::projectPoints(
        objectPoints(size == ArmorSize::SMALL ? small : large), r, cv::Vec3d(t.x(), t.y(), t.z()),
        camera.camera_matrix, camera.distortion, points);
      PnpObservation obs;
      obs.size = size;
      std::copy(points.begin(), points.end(), obs.image_points.begin());
      const auto result = solver.solve(obs);
      ASSERT_TRUE(result.accepted) << result.reason;
      EXPECT_LT(result.world_t_armor.z(), 0);
      EXPECT_LT(
        (result.world_t_armor - (wg.rotation * (gc.rotation * t + gc.translation) + wg.translation))
          .norm(),
        0.001);
      EXPECT_LT((result.camera_from_armor - rotation).norm(), 0.002);
      EXPECT_NEAR(result.world_yaw, yaw, 0.002);
      EXPECT_LT(result.reprojection_error_px, 0.01);
    }
  }
}

TEST(PnpSolver, RejectsUnboundedYawSearch)
{
  rm_auto_aim_core::PnpConfig config;
  for (double step : {0.0, -1.0, 1e-20, std::numeric_limits<double>::quiet_NaN()}) {
    config.yaw_search_step_degrees = step;
    EXPECT_THROW(PnpSolver({}, {}, {}, {}, {}, config), std::invalid_argument);
  }
}
