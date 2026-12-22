#pragma once

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace rm_auto_aim
{
// Input and output order: bottom left, top left, top right, bottom right.
// Leave the input untouched unless each side has exactly one plausible lamp.
inline bool findLightPair(
  const cv::Mat & image, bool rgb, bool red, std::vector<cv::Point2f> & points, bool core)
{
  if (image.empty() || image.type() != CV_8UC3 || points.size() != 4) return false;
  for (auto p : points) {
    if (!(p.x >= 0 && p.x < image.cols && p.y >= 0 && p.y < image.rows)) return false;
  }
  const double h = cv::norm(points[0] - points[1]);
  const double w = cv::norm(points[2] - points[1]);
  if (h < 8 || w < h) return false;
  const int pad = cvCeil(0.35 * h);
  cv::Rect roi = cv::boundingRect(points);
  roi += cv::Size(2 * pad, 2 * pad);
  roi -= cv::Point(pad, pad);
  roi &= cv::Rect(0, 0, image.cols, image.rows);
  cv::Mat channel, opposite, mask;
  cv::extractChannel(image(roi), channel, rgb == red ? 0 : 2);
  cv::extractChannel(image(roi), opposite, rgb == red ? 2 : 0);
  cv::threshold(channel, mask, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  // On the second pass isolate the bright core of a bloomed lamp.
  mask &= channel >= (core ? 180 : 80);
  mask &= (channel - opposite >= 40) | ((channel >= 235) & (opposite >= 215));
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<cv::Point2f> refined(4);
  int matches[2] = {};
  for (const auto & contour : contours) {
    const auto bounds = cv::boundingRect(contour);
    if (bounds.x == 0 || bounds.y == 0 || bounds.br().x >= roi.width || bounds.br().y >= roi.height)
      continue;
    const auto lamp = cv::minAreaRect(contour);
    cv::Point2f corners[4];
    lamp.points(corners);
    auto axis = corners[1] - corners[0];
    auto across = corners[2] - corners[1];
    if (cv::norm(axis) < cv::norm(across)) std::swap(axis, across);
    const double length = cv::norm(axis);
    if (length < 0.55 * h || length > 1.35 * h || cv::norm(across) > (core ? 0.55 : 0.45) * length)
      continue;
    if (axis.y < 0) axis *= -1;
    const auto center = lamp.center + cv::Point2f(roi.tl());
    for (int side : {0, 1}) {
      const int top = 1 + side, bottom = 3 * side;
      const auto expected = points[bottom] - points[top];
      if (
        axis.dot(expected) < 0.90 * length * h ||
        cv::norm(center - (points[top] + points[bottom]) * 0.5f) > std::min(0.22 * w, 0.45 * h))
        continue;
      ++matches[side];
      refined[top] = center - axis * 0.5f;
      refined[bottom] = center + axis * 0.5f;
    }
  }
  if (matches[0] != 1 || matches[1] != 1 || !cv::isContourConvex(refined)) return false;
  // Perspective can tilt the lamps together. Reject an axis corrupted by a merged blob.
  const auto left = refined[0] - refined[1];
  const auto right = refined[3] - refined[2];
  if (left.dot(right) < std::cos(12.0 * CV_PI / 180.0) * cv::norm(left) * cv::norm(right))
    return false;
  points.swap(refined);
  return true;
}
inline bool refineLights(
  const cv::Mat & image, bool rgb, bool red, std::vector<cv::Point2f> & points)
{
  return findLightPair(image, rgb, red, points, false) ||
         findLightPair(image, rgb, red, points, true);
}
}  // namespace rm_auto_aim
