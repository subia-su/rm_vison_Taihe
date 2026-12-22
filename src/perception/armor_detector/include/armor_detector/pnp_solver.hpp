// Copyright 2022 Chen Jun
// Licensed under the MIT License.
#pragma once

#include "armor_detector/armor.hpp"
#include "rm_pnp/geometry.hpp"
#include "rm_pnp/pnp_filter.hpp"

namespace rm_auto_aim
{
class PnPSolver
{
public:
  PnPSolver(
    const std::array<double, 9> & camera_matrix, const std::vector<double> & distortion,
    PlateGeometry geometry = {}, PnpFilterConfig config = {});
  PnpFilterResult solve(const Armor & armor, double stamp, bool from_box = false);
  bool solvePnP(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec);
  float calculateDistanceToCenter(const cv::Point2f & image_point);

private:
  cv::Mat camera_matrix_, dist_coeffs_;
  PlateGeometry geometry_;
  PnpFilter filter_;
};
}  // namespace rm_auto_aim
