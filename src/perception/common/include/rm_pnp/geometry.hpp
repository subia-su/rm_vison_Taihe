#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace rm_auto_aim
{
inline bool validDistortionSize(size_t n)
{
  return n == 4 || n == 5 || n == 8 || n == 12 || n == 14;
}

inline bool validCalibration(
  const std::array<double, 9> & k, const std::vector<double> & d, const std::string & model = "")
{
  auto finite = [](double x) { return std::isfinite(x); };
  return (model.empty() || model == "plumb_bob" || model == "rational_polynomial") && k[0] > 0 &&
         k[4] > 0 && k[8] == 1 && k[6] == 0 && k[7] == 0 &&
         std::all_of(k.begin(), k.end(), finite) && validDistortionSize(d.size()) &&
         std::all_of(d.begin(), d.end(), finite);
}

struct PlateGeometry
{
  double small_width = 0.135;
  double height = 0.055;

  std::vector<cv::Point3f> points() const
  {
    const float w = small_width * 0.5;
    const float h = height * 0.5;
    if (!(std::isfinite(w) && std::isfinite(h) && w > 0 && h > 0))
      throw std::invalid_argument("Invalid armor dimensions");
    return {{0, w, -h}, {0, w, h}, {0, -w, h}, {0, -w, -h}};
  }
};
}  // namespace rm_auto_aim
