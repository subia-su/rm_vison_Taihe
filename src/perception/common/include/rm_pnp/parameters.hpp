#pragma once
#include <rclcpp/node.hpp>

#include "rm_pnp/geometry.hpp"
#include "rm_pnp/pnp_filter.hpp"

namespace rm_auto_aim
{
inline PlateGeometry plateParameters(rclcpp::Node & node)
{
  PlateGeometry g;
  g.small_width = node.declare_parameter("pnp.small_width_m", g.small_width);
  g.height = node.declare_parameter("pnp.height_m", g.height);
  g.points();
  return g;
}

inline PnpFilterConfig filterParameters(rclcpp::Node & node)
{
  PnpFilterConfig filter_config;
  filter_config.max_reprojection_error_px =
    node.declare_parameter("filter.max_reprojection_error_px", 5.0);
  filter_config.min_box_aspect = node.declare_parameter("filter.min_box_aspect", 1.2);
  filter_config.max_box_aspect = node.declare_parameter("filter.max_box_aspect", 12.0);
  filter_config.min_depth_m = node.declare_parameter("filter.min_depth_m", 0.05);
  filter_config.max_depth_m = node.declare_parameter("filter.max_depth_m", 12.0);
  filter_config.min_projected_short_edge_px =
    node.declare_parameter("filter.min_projected_short_edge_px", 2.0);
  filter_config.min_quality = node.declare_parameter("filter.min_quality", 0.01);
  filter_config.reprojection_sigma_px = node.declare_parameter("filter.reprojection_sigma_px", 1.5);
  filter_config.good_short_edge_px = node.declare_parameter("filter.good_short_edge_px", 12.0);
  filter_config.good_incidence_cos = node.declare_parameter("filter.good_incidence_cos", 0.15);
  filter_config.ambiguous_rotation_rad =
    node.declare_parameter("filter.ambiguous_rotation_rad", 0.35);
  filter_config.ambiguity_quality_floor =
    node.declare_parameter("filter.ambiguity_quality_floor", 0.35);
  filter_config.aspect_outlier_quality_scale =
    node.declare_parameter("filter.aspect_outlier_quality_scale", 0.35);
  filter_config.continuity_window_seconds =
    node.declare_parameter("filter.continuity_window_seconds", 0.25);
  filter_config.reject_invalid_aspect =
    node.declare_parameter("filter.reject_invalid_aspect", false);
  return filter_config;
}
}  // namespace rm_auto_aim
