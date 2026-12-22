// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <vector>

#include "rm_pnp/lights.hpp"
#include "yolo26_dnn_detector/geometry/pnp_filter.hpp"

namespace
{
std::vector<cv::Point3f> objectPoints()
{
  return {
    {0.0F, 0.0675F, -0.0275F},
    {0.0F, 0.0675F, 0.0275F},
    {0.0F, -0.0675F, 0.0275F},
    {0.0F, -0.0675F, -0.0275F},
  };
}

cv::Mat cameraMatrix()
{
  return (cv::Mat_<double>(3, 3) << 500.0, 0.0, 320.0, 0.0, 500.0, 320.0, 0.0, 0.0, 1.0);
}

cv::Mat faceOnRotation()
{
  const cv::Mat axis = (cv::Mat_<double>(3, 1) << 0.0, CV_PI / 2.0, 0.0);
  cv::Mat rotation_vector;
  cv::Rodrigues(axis, rotation_vector);
  return rotation_vector;
}

std::vector<cv::Point2f> project(
  const std::vector<cv::Point3f> & object_points, const cv::Mat & rvec, const cv::Mat & tvec)
{
  std::vector<cv::Point2f> points;
  cv::projectPoints(object_points, rvec, tvec, cameraMatrix(), cv::Mat(), points);
  return points;
}
}  // namespace

TEST(PnpFilter, AcceptsValidProjectionAndReportsQuality)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  const auto image_points = project(objects, rvec, tvec);

  const auto result = filter.evaluate(
    "red_infantry_1", 10.0, 70.0, 28.0, cameraMatrix(), cv::Mat(), objects, image_points);

  EXPECT_TRUE(result.accepted);
  EXPECT_GE(result.solution_count, 1U);
  EXPECT_LT(result.reprojection_error_px, 1e-6);
  EXPECT_GT(result.quality, 0.5);
  EXPECT_GT(result.position_std_m, 0.0);
  EXPECT_TRUE(std::isfinite(result.position_std_m));
}

TEST(PnpFilter, AspectOutlierIsSoftByDefaultAndCanBeStrict)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  const auto image_points = project(objects, rvec, tvec);

  const auto aspect = filter.evaluate(
    "red_infantry_1", 10.0, 20.0, 18.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_TRUE(aspect.accepted);
  EXPECT_TRUE(aspect.aspect_outlier);
  EXPECT_NEAR(aspect.box_aspect, 20.0 / 18.0, 1e-6);
  EXPECT_LT(aspect.quality, 0.45);

  rm_auto_aim::PnpFilterConfig strict_config;
  strict_config.reject_invalid_aspect = true;
  rm_auto_aim::PnpFilter strict_filter(strict_config);
  const auto strict_aspect = strict_filter.evaluate(
    "red_infantry_1", 10.0, 20.0, 18.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(strict_aspect.accepted);
  EXPECT_EQ(strict_aspect.reason, "box_aspect");

  rm_auto_aim::PnpFilterConfig quality_config;
  quality_config.min_quality = 0.95;
  rm_auto_aim::PnpFilter quality_filter(quality_config);
  const auto low_quality = quality_filter.evaluate(
    "low_quality", 10.0, 20.0, 18.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(low_quality.accepted);
  EXPECT_EQ(low_quality.reason, "low_pnp_quality");
}

TEST(PnpFilter, ComputesGeometryAwareDepthUncertainty)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat near_tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  cv::Mat far_tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 8.0);
  const auto near_points = project(objects, rvec, near_tvec);
  const auto far_points = project(objects, rvec, far_tvec);

  const auto near_result =
    filter.evaluate("near", 10.0, 70.0, 28.0, cameraMatrix(), cv::Mat(), objects, near_points);
  const auto far_result =
    filter.evaluate("far", 10.0, 30.0, 12.0, cameraMatrix(), cv::Mat(), objects, far_points);

  ASSERT_TRUE(near_result.accepted);
  ASSERT_TRUE(far_result.accepted);
  EXPECT_GT(far_result.position_std_m, near_result.position_std_m);
  EXPECT_LT(far_result.quality, near_result.quality);
}

TEST(PnpFilter, KeepsLowResidualCandidateWithIppeAmbiguity)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat camera_matrix =
    (cv::Mat_<double>(3, 3) << 1833.299902563523, 0.0, 315.100225225396, 0.0, 1814.611767549202,
     298.5076175310649, 0.0, 0.0, 1.0);
  const cv::Mat distortion =
    (cv::Mat_<double>(1, 5) << -0.1524728656535082, 1.630563174783155, -0.009770385868769093,
     -0.0122793618865378, -11.26817273345944);
  const cv::Mat rvec = faceOnRotation();
  const cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.15, 0.08, 4.0);
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(objects, rvec, tvec, camera_matrix, distortion, image_points);
  const cv::Point2f noise[] = {
    {-1.1695810807534888F, 2.4010670643411474F},
    {-0.8649544144846613F, -0.7250163176324831F},
    {-1.796335732381606F, -1.5248092235529247F},
    {1.0687100758221708F, -0.05252579428738089F},
  };
  for (std::size_t index = 0; index < image_points.size(); ++index) {
    image_points[index] += noise[index];
  }

  const auto result = filter.evaluate(
    "ambiguous", 10.0, 70.0, 28.0, camera_matrix, distortion, objects, image_points);

  EXPECT_TRUE(result.accepted);
  EXPECT_TRUE(result.ambiguous);
  EXPECT_GT(result.quality, 0.05);
  EXPECT_LT(result.reprojection_error_px, 1.2);
  EXPECT_GT(result.ambiguity_rad, 0.9);
  EXPECT_GT(result.position_std_m, 0.1);
}

TEST(PnpFilter, RejectsNonfiniteAndTooSmallObservations)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  auto image_points = project(objects, rvec, tvec);

  const auto tiny =
    filter.evaluate("tiny", 10.0, 1.5, 1.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(tiny.accepted);
  EXPECT_EQ(tiny.reason, "box_too_small");

  image_points[0].x = std::numeric_limits<float>::quiet_NaN();
  const auto nonfinite = filter.evaluate(
    "nonfinite", 10.0, 70.0, 28.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(nonfinite.accepted);
  EXPECT_FALSE(nonfinite.reason.empty());
}

TEST(PnpFilter, SameClassPlatesAreIndependentOfOrder)
{
  for (int sign : {-1, 1}) {
    rm_auto_aim::PnpFilter filter({});
    for (double stamp : {1.0, 1.02, 1.04}) {
      sign *= -1;
      for (int side : {sign, -sign}) {
        const double a = side * 40.0 * CV_PI / 180.0;
        const cv::Mat rotation =
          (cv::Mat_<double>(3, 3) << sin(a), -cos(a), 0, 0, 0, -1, cos(a), sin(a), 0);
        const cv::Mat t = (cv::Mat_<double>(3, 1) << side * 0.25, 0, 3);
        const auto points = project(objectPoints(), rotation, t);
        const auto result =
          filter.evaluate("red_3", stamp, 18, 9, cameraMatrix(), {}, objectPoints(), points);
        ASSERT_TRUE(result.accepted);
        cv::Mat actual;
        cv::Rodrigues(result.rotation_vector, actual);
        EXPECT_LT(cv::norm(actual - rotation), 0.001);
      }
    }
  }
}

TEST(PnpFilter, ExtractsLampCentersAndPreservesBoxOnFailure)
{
  const std::vector<cv::Point2f> box = {{30, 70}, {30, 30}, {130, 30}, {130, 70}};
  for (bool rgb : {true, false}) {
    cv::Mat image = cv::Mat::zeros(100, 160, CV_8UC3);
    const auto color = rgb ? cv::Scalar(255, 20, 10) : cv::Scalar(10, 20, 255);
    auto points = box;
    cv::rectangle(image, {32, 32}, {36, 68}, color, -1);
    EXPECT_FALSE(rm_auto_aim::refineLights(image, rgb, true, points));
    EXPECT_EQ(points, box);
    cv::rectangle(image, {124, 34}, {128, 66}, color, -1);
    EXPECT_FALSE(rm_auto_aim::refineLights(image, rgb, false, points));
    ASSERT_TRUE(rm_auto_aim::refineLights(image, rgb, true, points));
    const std::vector<cv::Point2f> expected = {{34, 68}, {34, 32}, {126, 34}, {126, 66}};
    for (size_t i = 0; i < 4; i++) EXPECT_LT(cv::norm(points[i] - expected[i]), 0.01);
    cv::rectangle(image, {23, 31}, {26, 68}, color, -1);
    points = box;
    EXPECT_FALSE(rm_auto_aim::refineLights(image, rgb, true, points));
    EXPECT_EQ(points, box);
  }
}

TEST(PnpFilter, BoxOnlyPoseCannotClaimPreciseYaw)
{
  rm_auto_aim::PnpFilter filter({});
  const cv::Mat t = (cv::Mat_<double>(3, 1) << 0, 0, 2);
  const auto p = project(objectPoints(), faceOnRotation(), t);
  auto box = filter.evaluate("red", 1, 34, 14, cameraMatrix(), {}, objectPoints(), p, true);
  auto measured = filter.evaluate("red", 2, 34, 14, cameraMatrix(), {}, objectPoints(), p, false);
  ASSERT_TRUE(box.accepted);
  ASSERT_TRUE(measured.accepted);
  EXPECT_TRUE(box.ambiguous);
  EXPECT_LT(box.quality, measured.quality);
  EXPECT_GT(box.yaw_std_rad, measured.yaw_std_rad);
  EXPECT_GT(box.position_std_m, measured.position_std_m);
}

TEST(PnpFilter, AmbiguousRotationIsDownweightedOnlyWithRecentMatch)
{
  rm_auto_aim::PnpFilter filter({});
  const cv::Mat t = (cv::Mat_<double>(3, 1) << 0.05, 0, 3);
  auto observe = [&](double stamp, double angle) {
    const cv::Mat r =
      (cv::Mat_<double>(3, 3) << sin(angle), -cos(angle), 0, 0, 0, -1, cos(angle), sin(angle), 0);
    return filter.evaluate(
      "red", stamp, 22, 9, cameraMatrix(), {}, objectPoints(), project(objectPoints(), r, t), true);
  };
  ASSERT_TRUE(observe(1.0, 0.05).accepted);
  const auto changed = observe(1.02, 0.85);
  const auto expired = observe(2.0, 0.85);
  ASSERT_TRUE(changed.accepted);
  ASSERT_TRUE(expired.accepted);
  EXPECT_LT(changed.quality, expired.quality * 0.5);
  EXPECT_TRUE(changed.ambiguous);
  EXPECT_GE(changed.yaw_std_rad, 0.75);
  filter.reset();
  EXPECT_NEAR(observe(2.02, 0.05).quality, 0.35, 0.001);
}

TEST(PnpFilter, ExactCornersRecoverObliqueYawButFittedBoxIsFlagged)
{
  for (int side : {-1, 1}) {
    rm_auto_aim::PnpFilter filter({});
    const double a = side * 40 * CV_PI / 180;
    const cv::Mat r = (cv::Mat_<double>(3, 3) << sin(a), -cos(a), 0, 0, 0, -1, cos(a), sin(a), 0);
    const cv::Mat t = (cv::Mat_<double>(3, 1) << side * 0.25, 0, 3);
    const cv::Mat k = (cv::Mat_<double>(3, 3) << 1000, 0, 640, 0, 1000, 512, 0, 0, 1);
    std::vector<cv::Point2f> p;
    cv::projectPoints(objectPoints(), r, t, k, cv::Mat(), p);
    auto measured = filter.evaluate("plate", 1, 36, 18, k, {}, objectPoints(), p);
    ASSERT_TRUE(measured.accepted);
    cv::Mat rotation;
    cv::Rodrigues(measured.rotation_vector, rotation);
    EXPECT_NEAR(atan2(rotation.at<double>(0, 0), rotation.at<double>(2, 0)), a, 0.001);
    cv::minAreaRect(p).points(p.data());
    std::sort(p.begin(), p.end(), [](auto l, auto r) { return l.x < r.x; });
    if (p[0].y < p[1].y) std::swap(p[0], p[1]);
    if (p[2].y > p[3].y) std::swap(p[2], p[3]);
    auto fitted = filter.evaluate("plate", 1, 36, 18, k, {}, objectPoints(), p, true);
    ASSERT_TRUE(fitted.accepted);
    EXPECT_TRUE(fitted.ambiguous);
    EXPECT_LE(fitted.quality, 0.35);
    EXPECT_GE(fitted.yaw_std_rad, 0.75);
  }
}

TEST(PnpFilter, RecoversBrightCoresWithoutAcceptingMisalignedLamps)
{
  const std::vector<cv::Point2f> box = {{30, 70}, {30, 30}, {130, 30}, {130, 70}};
  for (bool red : {true, false}) {
    auto corners = box;
    cv::Mat image = cv::Mat::zeros(100, 160, CV_8UC3);
    const auto color = red ? cv::Scalar(255, 40, 10) : cv::Scalar(10, 40, 255);
    for (int x : {30, 130}) {
      cv::rectangle(image, {x - 12, 28}, {x + 12, 72}, color * 0.6, -1);
      cv::rectangle(image, {x - 6, 30}, {x + 6, 70}, color, -1);
    }
    ASSERT_TRUE(rm_auto_aim::refineLights(image, true, red, corners));
    for (size_t i = 0; i < 4; ++i) EXPECT_LT(cv::norm(corners[i] - box[i]), 0.1);
    image.setTo(0);
    cv::line(image, {23, 30}, {37, 70}, color, 4);
    cv::line(image, {130, 30}, {130, 70}, color, 4);
    corners = box;
    EXPECT_FALSE(rm_auto_aim::refineLights(image, true, red, corners));
    EXPECT_EQ(corners, box);
  }
}

// Refined corner windows from camera_intrinsics_compare, in original pixel coordinates.
// These test continuity only. The recordings do not provide absolute pose ground truth.
TEST(PnpFilter, RecordedPlateTransitionsRemainContinuous)
{
  struct Frame
  {
    double time, width, height;
    std::vector<cv::Point2f> corners;
  };
  auto check = [](const cv::Mat & k, const cv::Mat & d, const std::vector<Frame> & frames) {
    rm_auto_aim::PnpFilter filter({});
    double last = 0;
    for (const auto & frame : frames) {
      const auto result = filter.evaluate(
        "red:3", frame.time, frame.width, frame.height, k, d, objectPoints(), frame.corners);
      ASSERT_TRUE(result.accepted) << result.reason;
      cv::Mat r;
      cv::Rodrigues(result.rotation_vector, r);
      const double yaw = std::atan2(r.at<double>(0, 0), r.at<double>(2, 0));
      if (&frame != &frames.front()) {
        EXPECT_LT(std::abs(std::remainder(yaw - last, 2 * CV_PI)), CV_PI / 6);
      }
      last = yaw;
    }
  };
  {
    const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 1807.12121, 0.0, 471.11997, 0.0, 1806.46896, 342.49495, 0.0, 0.0,
       1.0);
    const cv::Mat d = (cv::Mat_<double>(1, 5) << -0.078049, 0.158627, 0.000304, -0.000566, 0.0);
    check(
      k, d,
      {
        {0.00000,
         117.458,
         46.271,
         {{709.132f, 340.024f}, {718.396f, 289.072f}, {830.850f, 292.977f}, {823.023f, 343.850f}}},
        {0.02159,
         117.458,
         49.831,
         {{690.360f, 344.480f}, {698.120f, 290.160f}, {810.400f, 292.800f}, {803.738f, 346.092f}}},
      });
    check(
      k, d,
      {
        {0.00000,
         99.661,
         46.271,
         {{557.257f, 400.150f}, {560.527f, 351.102f}, {651.000f, 361.000f}, {651.000f, 412.000f}}},
        {0.02124,
         90.763,
         42.712,
         {{535.500f, 397.000f}, {535.500f, 352.000f}, {627.000f, 362.000f}, {627.000f, 410.000f}}},
      });
    check(
      k, d,
      {
        {0.00000,
         96.102,
         42.712,
         {{558.500f, 392.000f}, {558.500f, 354.000f}, {651.000f, 343.000f}, {651.000f, 382.000f}}},
        {0.02236,
         99.661,
         46.271,
         {{557.500f, 395.000f}, {557.500f, 349.000f}, {650.500f, 339.000f}, {650.500f, 386.000f}}},
      });
  }
  {
    const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 1739.1304, 0.0, 479.5, 0.0, 1739.1304, 319.5, 0.0, 0.0, 1.0);
    const cv::Mat d = (cv::Mat_<double>(1, 5) << 0.0, 0.0, 0.0, 0.0, 0.0);
    check(
      k, d,
      {
        {0.00000,
         131.695,
         53.390,
         {{583.000f, 374.000f}, {583.000f, 320.000f}, {709.000f, 321.000f}, {709.000f, 374.000f}}},
        {0.02143,
         124.576,
         53.390,
         {{613.500f, 379.000f}, {613.500f, 323.000f}, {736.500f, 317.000f}, {736.500f, 374.000f}}},
      });
  }
}

TEST(PnpFilter, ShortGapUsesVelocityAndModerateDepthErrorKeepsPrior)
{
  const auto k = cameraMatrix();
  auto observe =
    [&](rm_auto_aim::PnpFilter & filter, double stamp, double u, double z, double angle) {
      const cv::Mat r =
        (cv::Mat_<double>(3, 3) << sin(angle), -cos(angle), 0, 0, 0, -1, cos(angle), sin(angle), 0);
      const cv::Mat t = (cv::Mat_<double>(3, 1) << u * z / 500, 0, z);
      auto p = project(objectPoints(), r, t);
      auto result = filter.evaluate(
        "red:3", stamp, cv::norm(p[2] - p[1]), cv::norm(p[1] - p[0]), k, {}, objectPoints(), p);
      EXPECT_TRUE(result.accepted);
      if (!result.accepted) return 0.0;
      cv::Mat rotation;
      cv::Rodrigues(result.rotation_vector, rotation);
      return std::atan2(rotation.at<double>(0, 0), rotation.at<double>(2, 0));
    };
  // Perturb the perspective cue toward the mirror branch. When the plate has
  // moved by more than half its width, only a valid velocity can associate it.
  rm_auto_aim::PnpFilter moving({});
  EXPECT_GT(observe(moving, 1, 0, 3, 0.65), 0);
  EXPECT_GT(observe(moving, 1.02, 6, 3, 0.65), 0);
  EXPECT_GT(observe(moving, 1.06, 18, 3, -0.65), 0);
  EXPECT_LT(observe(moving, 2.0, 18, 3, -0.65), 0);
  rm_auto_aim::PnpFilter depth({});
  EXPECT_GT(observe(depth, 1, 0, 2.46, 0.65), 0);
  EXPECT_GT(observe(depth, 1.02, 0, 2.11, -0.65), 0);
  EXPECT_LT(observe(depth, 1.04, 0, 4, -0.65), 0);

  // Near head-on, the prior must not force the plate to stay on one side.
  rm_auto_aim::PnpFilter crossing({});
  EXPECT_GT(observe(crossing, 1, 0, 2, 0.15), 0);
  EXPECT_LT(observe(crossing, 1.02, 0, 2, -0.12), 0);
}
