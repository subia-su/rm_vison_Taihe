#ifndef RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_
#define RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace rm_serial_driver
{
struct DetectionFreshnessConfig
{
  std::uint64_t timeout_ns = 60'000'000ULL;
  std::size_t required_consecutive_frames = 3;
};

inline bool detectionWithinImageRadius(double distance_px, double max_distance_px)
{
  return std::isfinite(distance_px) && distance_px >= 0.0 && std::isfinite(max_distance_px) &&
         max_distance_px > 0.0 && distance_px <= max_distance_px;
}

inline bool detectionQualityAccepted(
  float pnp_quality, float reprojection_error, double minimum_quality)
{
  if (!std::isfinite(minimum_quality) || minimum_quality < 0.0) {
    return false;
  }
  if (std::isfinite(pnp_quality) && pnp_quality > 0.0F) {
    return pnp_quality >= minimum_quality;
  }
  // Legacy detectors predate the quality fields and use reprojection_error=-1.
  return std::isfinite(reprojection_error) && reprojection_error < 0.0F;
}

class DetectionFreshnessGate
{
public:
  explicit DetectionFreshnessGate(const DetectionFreshnessConfig & config = {}) : config_(config) {}

  // Compare ROS times only with ROS times. Charge transport latency against
  // the steady-clock lifetime so a paused ROS clock cannot keep a frame live.
  void observeStamped(
    bool matching, std::int64_t stamp_ns, std::int64_t ros_ns, std::uint64_t steady_ns)
  {
    if (stamp_ns <= 0 || stamp_ns > ros_ns || stamp_ns <= last_stamp_ns_) {
      return;
    }
    const auto age = static_cast<std::uint64_t>(ros_ns - stamp_ns);
    if (age > config_.timeout_ns || age > steady_ns) {
      return;
    }
    last_stamp_ns_ = stamp_ns;
    observe(matching, steady_ns - age);
    if (matching) {
      positive_stamp_ns_ = stamp_ns;
    }
  }

  bool readyStamped(std::uint64_t steady_ns, std::int64_t ros_ns) const
  {
    return ready(steady_ns) && positive_stamp_ns_ > 0 && ros_ns >= positive_stamp_ns_ &&
           static_cast<std::uint64_t>(ros_ns - positive_stamp_ns_) <= config_.timeout_ns;
  }

  void observe(bool matching_detection, std::uint64_t now_ns)
  {
    if (!matching_detection) {
      consecutive_frames_ = 0;
      if (
        seen_ && (now_ns < last_positive_ns_ || now_ns - last_positive_ns_ > config_.timeout_ns)) {
        latched_ready_ = false;
      }
      return;
    }

    if (seen_ && (now_ns < last_positive_ns_ || now_ns - last_positive_ns_ > config_.timeout_ns)) {
      consecutive_frames_ = 0;
      latched_ready_ = false;
    }
    if (consecutive_frames_ < config_.required_consecutive_frames) {
      ++consecutive_frames_;
    }
    latched_ready_ = latched_ready_ || consecutive_frames_ >= config_.required_consecutive_frames;
    last_positive_ns_ = now_ns;
    seen_ = true;
  }

  bool ready(std::uint64_t now_ns) const
  {
    return seen_ && latched_ready_ && now_ns >= last_positive_ns_ &&
           now_ns - last_positive_ns_ <= config_.timeout_ns;
  }

  std::size_t consecutive_frames() const { return consecutive_frames_; }

  std::uint64_t age_ns(std::uint64_t now_ns) const
  {
    if (!seen_ || now_ns < last_positive_ns_) {
      return std::numeric_limits<std::uint64_t>::max();
    }
    return now_ns - last_positive_ns_;
  }

  void reset()
  {
    last_stamp_ns_ = positive_stamp_ns_ = 0;
    seen_ = false;
    latched_ready_ = false;
    last_positive_ns_ = 0;
    consecutive_frames_ = 0;
  }

private:
  DetectionFreshnessConfig config_;
  std::int64_t last_stamp_ns_ = 0, positive_stamp_ns_ = 0;
  bool seen_ = false;
  bool latched_ready_ = false;
  std::uint64_t last_positive_ns_ = 0;
  std::size_t consecutive_frames_ = 0;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_
