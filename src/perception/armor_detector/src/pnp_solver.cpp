// Copyright 2022 Chen Jun
#include "armor_detector/pnp_solver.hpp"

namespace rm_auto_aim
{
PnPSolver::PnPSolver(
  const std::array<double, 9> & k, const std::vector<double> & d, PlateGeometry geometry,
  PnpFilterConfig config)
: geometry_(geometry), filter_(config)
{
  if (!validCalibration(k, d)) throw std::invalid_argument("Invalid camera calibration");
  camera_matrix_ = cv::Mat(k, true).reshape(1, 3);
  dist_coeffs_ = cv::Mat(d, true);
}

PnpFilterResult PnPSolver::solve(const Armor & armor, double stamp, bool from_box)
{
  if (armor.type != ArmorType::SMALL && armor.type != ArmorType::LARGE) {
    PnpFilterResult result;
    result.reason = "invalid_type";
    return result;
  }
  const std::vector<cv::Point2f> points = {
    armor.left_light.bottom, armor.left_light.top, armor.right_light.top, armor.right_light.bottom};
  const double width = (cv::norm(points[0] - points[3]) + cv::norm(points[1] - points[2])) / 2;
  const double height = (cv::norm(points[0] - points[1]) + cv::norm(points[3] - points[2])) / 2;
  return filter_.evaluate(
    armor.number + ":small", stamp, width, height, camera_matrix_, dist_coeffs_, geometry_.points(),
    points, from_box);
}

bool PnPSolver::solvePnP(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec)
{
  const auto result = solve(armor, 0.0);
  if (!result.accepted) return false;
  rvec = result.rotation_vector;
  tvec = result.translation_vector;
  return true;
}

float PnPSolver::calculateDistanceToCenter(const cv::Point2f & point)
{
  return cv::norm(
    point - cv::Point2f(camera_matrix_.at<double>(0, 2), camera_matrix_.at<double>(1, 2)));
}
}  // namespace rm_auto_aim
