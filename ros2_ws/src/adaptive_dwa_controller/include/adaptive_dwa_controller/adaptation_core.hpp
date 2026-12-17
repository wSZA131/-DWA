// Copyright 2026. Course project: rule-based adaptive DWA for Nav2.
//
// ROS-independent core of the adaptation law:
//   * local free-space ratio  F_t  (from the raw LaserScan)
//   * dynamic approach risk   R_t  (range closing rate, ego-motion compensated)
//   * prediction horizon      T_t  = clip(T0 + k1*F_t - k2*R_t, T_min, T_max)
//   * obstacle weight         w_t  = w0 + k3*R_t
//
// Keeping this header free of ROS dependencies makes the mathematical core
// unit-testable and reusable (the offline Python benchmark mirrors it exactly).

#ifndef ADAPTIVE_DWA_CONTROLLER__ADAPTATION_CORE_HPP_
#define ADAPTIVE_DWA_CONTROLLER__ADAPTATION_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace adaptive_dwa
{

inline double clampValue(double value, double lower, double upper)
{
  return std::min(std::max(value, lower), upper);
}

/// Tunable parameters of the adaptation law (mirrors the YAML section).
struct AdaptationConfig
{
  // --- prediction horizon (s) ---
  double horizon_nominal = 1.5;   // T0
  double horizon_min = 1.0;       // T_min (user lower bound)
  double horizon_max = 4.5;       // T_max
  double horizon_free_gain = 2.0; // k1
  double horizon_risk_gain = 1.6; // k2

  // --- obstacle weight ---
  double weight_base = 0.35;      // w0
  double weight_risk_gain = 1.4;  // k3

  // --- risk estimator ---
  double risk_distance_gain = 0.15;   // a
  double risk_closing_gain = 0.80;    // b
  double risk_reference = 0.90;       // R_ref, normalisation scale
  double risk_distance_eps = 0.05;    // epsilon (m)
  // Static proximity is already penalised by the clearance critic, so only the
  // *excess* over a safe distance contributes to the risk. Without this the
  // indicator is permanently high in a narrow corridor and the weight
  // adaptation fights the horizon adaptation.
  double risk_safe_distance = 1.20;   // d_safe (m)
  double closing_filter_alpha = 0.5;  // low-pass factor on the closing rate
  double closing_saturation = 3.0;    // (m/s) guard against scan glitches
  bool ego_motion_compensation = true;

  // --- nearest-neighbour tracking ---
  // Differencing the closest range is only meaningful while that range belongs
  // to the same obstacle. In a cluttered field (pillars, BARN-style layouts)
  // the closest beam jumps between obstacles from one cycle to the next, which
  // injects spurious closing rates and, through w_t, a permanent weight
  // increase. The gate below resets the differencing baseline on such a jump,
  // and the low-percentile range replaces the single closest beam as the
  // tracked distance so that one stray return cannot dominate R_t.
  double risk_bearing_gate = 0.35;   // rad, reset the baseline on a beam switch
  double threat_percentile = 0.10;   // quantile of the frontal beam ranges

  // --- free-space estimator ---
  double free_space_threshold = 1.5;  // d_free (m)
  double scan_range_max = 3.5;        // d_max (m) usable range of the lidar
  double fov_half_angle = 1.5707963267948966;  // +-90 deg frontal sector

  // --- physical lower bound of the horizon: T_min >= v_max / a_max + dt_ctrl ---
  double max_linear_speed = 0.45;  // v_max (m/s)
  double braking_accel = 1.2;      // a_max (m/s^2)
  double control_period = 0.1;     // dt_ctrl (s)
};

/// Compact description of one LaserScan inside the frontal sector.
struct ScanSummary
{
  double free_ratio = 0.0;                              // F_t in [0, 1]
  double min_range = std::numeric_limits<double>::infinity();
  double min_bearing = 0.0;                             // rad, robot frame
  // Low-percentile range of the same sector (see AdaptationConfig::
  // threat_percentile). The risk estimator tracks this instead of the single
  // closest beam, which is far more stable in cluttered layouts.
  double threat_range = std::numeric_limits<double>::infinity();
  double threat_bearing = 0.0;                          // rad, robot frame
  int beams = 0;
  bool valid = false;
};

/// Computes F_t = N_free / N_total over the beams inside the frontal sector.
///
/// A beam is "free" when its range is not shorter than d_free (or when the
/// sensor reports no return at all). Non-finite / zero ranges are dropped.
/// The same beams are sorted so that the requested low percentile can be used
/// as a robust "threat distance": with 10 % of a 240 deg sector the closest
/// handful of beams cannot be dominated by a single stray return.
inline ScanSummary summarizeScan(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double fov_half_angle,
  double d_free,
  double range_max,
  int min_beams = 8,
  double threat_percentile = 0.10)
{
  ScanSummary summary;
  const int n = static_cast<int>(ranges.size());
  if (n <= 0 || std::abs(angle_increment) < 1e-9) {
    return summary;
  }

  int total = 0;
  int free_beams = 0;
  double nearest = std::numeric_limits<double>::infinity();
  double nearest_bearing = 0.0;
  std::vector<std::pair<double, double>> hits;  // (range, bearing)

  for (int i = 0; i < n; ++i) {
    const double bearing = angle_min + static_cast<double>(i) * angle_increment;
    if (std::abs(bearing) > fov_half_angle) {
      continue;
    }
    const double range = static_cast<double>(ranges[i]);
    if (std::isnan(range)) {
      continue;  // dropped measurement, excluded from the statistic
    }
    const bool has_return = std::isfinite(range) && range > 1e-3;
    if (std::isfinite(range) && range <= 1e-3) {
      continue;  // invalid echo
    }

    ++total;
    const double clipped = has_return ? std::min(range, range_max) : range_max;
    if (clipped < nearest) {
      nearest = clipped;
      nearest_bearing = bearing;
    }
    hits.emplace_back(clipped, bearing);
    if (!has_return || clipped >= d_free) {
      ++free_beams;
    }
  }

  summary.beams = total;
  summary.valid = total >= min_beams;
  summary.free_ratio = total > 0 ? static_cast<double>(free_beams) / static_cast<double>(total) : 0.0;
  if (summary.valid) {
    summary.min_range = nearest;
    summary.min_bearing = nearest_bearing;
    if (!hits.empty()) {
      std::sort(hits.begin(), hits.end());
      const double quantile = clampValue(threat_percentile, 0.0, 1.0);
      const std::size_t index = static_cast<std::size_t>(
        quantile * static_cast<double>(hits.size() - 1));
      summary.threat_range = hits[index].first;
      summary.threat_bearing = hits[index].second;
    }
  }
  return summary;
}

/// Range-closing-rate based risk estimator.
///
///   R_t   = a / (d_t + eps) + b * max(0, -d_dot_t)
///   R~_t  = clip(R_t / R_ref, 0, 1)
///
/// With ego-motion compensation the closing rate is corrected by the robot's
/// own contribution v * cos(bearing) along the nearest beam, so that driving
/// towards a static wall is not mistaken for an approaching obstacle.
class RiskEstimator
{
public:
  explicit RiskEstimator(const AdaptationConfig & config = AdaptationConfig())
  : config_(config) {}

  void configure(const AdaptationConfig & config) {config_ = config;}
  void reset()
  {
    has_previous_ = false;
    previous_range_ = 0.0;
    previous_bearing_ = 0.0;
    closing_filtered_ = 0.0;
    normalized_risk_ = 0.0;
    raw_risk_ = 0.0;
    range_ = 0.0;
    range_rate_ = 0.0;
  }

  /// @return normalized risk R~_t in [0, 1]
  double update(const ScanSummary & scan, double linear_speed, double dt)
  {
    // Prefer the low-percentile "threat" range; fall back to the single closest
    // beam for callers that only fill min_range (unit tests, older summaries).
    const bool has_threat = std::isfinite(scan.threat_range);
    const double tracked_range = has_threat ? scan.threat_range : scan.min_range;
    const double tracked_bearing = has_threat ? scan.threat_bearing : scan.min_bearing;

    if (!scan.valid || !std::isfinite(tracked_range)) {
      normalized_risk_ *= 0.85;  // stale scan: decay instead of spiking
      return normalized_risk_;
    }

    const double range = std::max(tracked_range, 1e-3);
    double range_rate = 0.0;
    if (has_previous_ && dt > 1e-3) {
      // A jump of the tracked bearing means the closest obstacle changed: the
      // range difference then measures a switch between two objects, not an
      // approach. Reset the baseline instead of reporting a closing rate.
      const double bearing_jump = std::abs(tracked_bearing - previous_bearing_);
      if (bearing_jump <= config_.risk_bearing_gate) {
        range_rate = (range - previous_range_) / dt;
      }
    }
    has_previous_ = true;
    previous_range_ = range;
    previous_bearing_ = tracked_bearing;
    range_ = range;
    range_rate_ = range_rate;

    double closing = -range_rate;
    if (config_.ego_motion_compensation) {
      // Bearing moves with the scan; compensate the robot's own approach rate.
      closing -= linear_speed * std::cos(tracked_bearing);
    }
    closing = clampValue(closing, 0.0, config_.closing_saturation);
    closing_filtered_ =
      config_.closing_filter_alpha * closing +
      (1.0 - config_.closing_filter_alpha) * closing_filtered_;

    const double eps = config_.risk_distance_eps;
    const double proximity =
      std::max(0.0, 1.0 / (range + eps) - 1.0 / (config_.risk_safe_distance + eps));
    raw_risk_ =
      config_.risk_distance_gain * proximity +
      config_.risk_closing_gain * closing_filtered_;
    normalized_risk_ = clampValue(raw_risk_ / std::max(config_.risk_reference, 1e-3), 0.0, 1.0);
    return normalized_risk_;
  }

  double normalizedRisk() const {return normalized_risk_;}
  /// Normalised *dynamic* part of the risk (closing rate only).
  ///
  /// The full R_t also contains a static proximity term, which is already
  /// handled by the clearance critic. Gating the speed on the full R_t would
  /// dead-lock the robot whenever it legitimately drives close to a wall
  /// (a 1.2 m corridor leaves ~0.2 m), so the safety envelope uses this one.
  double normalizedClosingRisk() const {
    return clampValue(
      config_.risk_closing_gain * closing_filtered_ / std::max(config_.risk_reference, 1e-3),
      0.0, 1.0);
  }
  double rawRisk() const {return raw_risk_;}
  double filteredClosingRate() const {return closing_filtered_;}
  double range() const {return range_;}
  double rangeRate() const {return range_rate_;}

private:
  AdaptationConfig config_;
  bool has_previous_{false};
  double previous_range_{0.0};
  double previous_bearing_{0.0};
  double closing_filtered_{0.0};
  double normalized_risk_{0.0};
  double raw_risk_{0.0};
  double range_{0.0};
  double range_rate_{0.0};
};

/// Result of the joint adaptation step.
struct AdaptationOutput
{
  double horizon{0.0};         // T_t
  double obstacle_weight{0.0}; // w_obs(t)
  double min_horizon{0.0};     // effective T_min
  double free_ratio{0.0};      // F_t
  double risk{0.0};            // R~_t
  double dynamic_risk{0.0};    // closing-rate part of R_t
};

/// Joint update of the prediction horizon and the obstacle weight.
///
///   T_min = max(T_min^param, v_max / a_max + dt_ctrl)
///   T_t   = clip(T0 + k1 F_t - k2 R~_t, T_min, T_max)
///   w_t   = w0 + k3 R~_t
inline AdaptationOutput computeAdaptation(
  const AdaptationConfig & config,
  double free_ratio,
  double risk_normalized,
  double dynamic_risk = 0.0)
{
  AdaptationOutput out;
  out.dynamic_risk = clampValue(dynamic_risk, 0.0, 1.0);
  out.free_ratio = clampValue(free_ratio, 0.0, 1.0);
  out.risk = clampValue(risk_normalized, 0.0, 1.0);
  out.min_horizon = std::max(
    config.horizon_min,
    config.max_linear_speed / std::max(config.braking_accel, 1e-3) + config.control_period);

  const double horizon =
    config.horizon_nominal +
    config.horizon_free_gain * out.free_ratio -
    config.horizon_risk_gain * out.risk;
  out.horizon = clampValue(horizon, out.min_horizon, std::max(config.horizon_max, out.min_horizon));
  out.obstacle_weight = config.weight_base + config.weight_risk_gain * out.risk;
  return out;
}

}  // namespace adaptive_dwa

#endif  // ADAPTIVE_DWA_CONTROLLER__ADAPTATION_CORE_HPP_
