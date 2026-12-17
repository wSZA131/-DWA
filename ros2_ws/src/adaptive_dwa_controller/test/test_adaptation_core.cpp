// Copyright 2026. Course project: rule-based adaptive DWA for Nav2.
//
// Unit tests for the ROS-free adaptation core. The same numbers are reproduced
// by the offline Python benchmark (benchmark/sim_core.py).

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "adaptive_dwa_controller/adaptation_core.hpp"
#include "adaptive_dwa_controller/local_distance_field.hpp"

using adaptive_dwa::AdaptationConfig;
using adaptive_dwa::computeAdaptation;
using adaptive_dwa::LocalDistanceField;
using adaptive_dwa::RiskEstimator;
using adaptive_dwa::ScanSummary;
using adaptive_dwa::summarizeScan;

namespace
{
constexpr double kPi = 3.14159265358979323846;

ScanSummary makeScan(double range, double bearing = 0.0)
{
  ScanSummary summary;
  summary.valid = true;
  summary.min_range = range;
  summary.min_bearing = bearing;
  summary.beams = 100;
  return summary;
}

/// Summary carrying only the robust threat distance (as produced by
/// summarizeScan in production); min_range is left untouched on purpose.
ScanSummary makeThreatScan(double range, double bearing)
{
  ScanSummary summary;
  summary.valid = true;
  summary.min_range = range;
  summary.min_bearing = bearing;
  summary.threat_range = range;
  summary.threat_bearing = bearing;
  summary.beams = 100;
  return summary;
}
}  // namespace

TEST(FreeSpaceRatio, OpenSpaceGivesOne)
{
  const int n = 181;
  std::vector<float> ranges(n, 3.0F);
  const auto summary = summarizeScan(ranges, -kPi / 2.0, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  EXPECT_TRUE(summary.valid);
  EXPECT_NEAR(summary.free_ratio, 1.0, 1e-9);
  EXPECT_NEAR(summary.min_range, 3.0, 1e-6);
}

TEST(FreeSpaceRatio, ClutteredSpaceGivesZero)
{
  const int n = 181;
  std::vector<float> ranges(n, 0.8F);
  const auto summary = summarizeScan(ranges, -kPi / 2.0, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  EXPECT_NEAR(summary.free_ratio, 0.0, 1e-9);
  EXPECT_NEAR(summary.min_range, 0.8, 1e-6);
}

TEST(FreeSpaceRatio, HalfBlockedSector)
{
  const int n = 181;
  std::vector<float> ranges(n, 3.0F);
  for (int i = 0; i < n / 2; ++i) {
    ranges[i] = 0.5F;
  }
  const auto summary = summarizeScan(ranges, -kPi / 2.0, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  const int expected_total = n;
  const int expected_free = n - n / 2;
  EXPECT_NEAR(
    summary.free_ratio,
    static_cast<double>(expected_free) / static_cast<double>(expected_total), 1e-6);
}

TEST(ThreatRange, LowPercentileIgnoresAStrayBeam)
{
  // Five beams out of 181 report 0.5 m; the 10th percentile must stay at the
  // bulk distance, while min_range still records the stray return.
  const int n = 181;
  std::vector<float> ranges(n, 2.0F);
  for (int i = 0; i < 5; ++i) {
    ranges[i] = 0.5F;
  }
  const auto summary = summarizeScan(ranges, -kPi / 2.0, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  EXPECT_NEAR(summary.min_range, 0.5, 1e-6);
  EXPECT_NEAR(summary.threat_range, 2.0, 1e-6);
}

TEST(ThreatRange, NarrowCorridorIsTrackedFaithfully)
{
  // In a corridor most frontal beams hit the walls: the percentile equals the
  // single closest beam, so the estimator sees the real distance.
  const int n = 181;
  std::vector<float> ranges(n, 0.9F);
  const auto summary = summarizeScan(ranges, -kPi / 2.0, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  EXPECT_NEAR(summary.threat_range, 0.9, 1e-6);
  EXPECT_NEAR(summary.min_range, 0.9, 1e-6);
}

TEST(FreeSpaceRatio, BeamsOutsideTheSectorAreIgnored)
{
  const int n = 361;
  std::vector<float> ranges(n, 0.4F);  // everything blocked...
  for (int i = 0; i < n; ++i) {
    const double bearing = -kPi + static_cast<double>(i) * kPi / 180.0;
    if (std::abs(bearing) <= kPi / 2.0) {
      ranges[i] = 3.0F;  // ...except the frontal sector
    }
  }
  const auto summary = summarizeScan(ranges, -kPi, kPi / 180.0, kPi / 2.0, 1.5, 3.5);
  EXPECT_NEAR(summary.free_ratio, 1.0, 1e-9);
}

TEST(FreeSpaceRatio, InvalidScanIsFlagged)
{
  std::vector<float> ranges(20, std::numeric_limits<float>::quiet_NaN());
  const auto summary = summarizeScan(ranges, -0.5, 0.05, kPi / 2.0, 1.5, 3.5);
  EXPECT_FALSE(summary.valid);
}

TEST(RiskEstimator, StaticWallApproachIsLowRisk)
{
  AdaptationConfig config;
  RiskEstimator estimator(config);
  const double speed = 0.45;

  estimator.update(makeScan(2.0), speed, 0.1);
  for (int k = 1; k <= 6; ++k) {
    const double range = 2.0 - speed * 0.1 * k;
    estimator.update(makeScan(range), speed, 0.1);
  }
  // Ego-motion compensation removes the robot's own approach rate.
  EXPECT_LT(estimator.normalizedRisk(), 0.30);
}

TEST(RiskEstimator, ApproachingObstacleIsHighRisk)
{
  AdaptationConfig config;
  RiskEstimator estimator(config);
  const double speed = 0.45;
  const double obstacle_speed = 1.0;

  estimator.update(makeScan(2.0), speed, 0.1);
  for (int k = 1; k <= 6; ++k) {
    const double range = 2.0 - (speed + obstacle_speed) * 0.1 * k;
    estimator.update(makeScan(range), speed, 0.1);
  }
  EXPECT_GT(estimator.normalizedRisk(), 0.55);
  EXPECT_GT(estimator.filteredClosingRate(), 0.3);
}

TEST(RiskEstimator, NearestBeamSwitchIsNotAClosingRate)
{
  // Pillar field: the tracked obstacle jumps from the left to the right beam.
  // Without the bearing gate the range step (-0.30 m in one cycle) would be
  // reported as a 3 m/s closing rate and permanently inflate w_t.
  AdaptationConfig config;
  RiskEstimator estimator(config);
  estimator.update(makeThreatScan(1.50, -0.80), 0.0, 0.1);
  estimator.update(makeThreatScan(1.20, 0.80), 0.0, 0.1);
  EXPECT_LT(estimator.filteredClosingRate(), 0.05);
  EXPECT_LT(estimator.normalizedClosingRisk(), 0.05);
}

TEST(RiskEstimator, SameBeamApproachStillRaisesRisk)
{
  // The gate must not mask a genuine approach along the same bearing.
  AdaptationConfig config;
  RiskEstimator estimator(config);
  estimator.update(makeThreatScan(1.50, 0.10), 0.0, 0.1);
  for (int k = 1; k <= 5; ++k) {
    estimator.update(makeThreatScan(1.50 - 0.10 * k, 0.10), 0.0, 0.1);
  }
  EXPECT_GT(estimator.filteredClosingRate(), 0.5);
}

TEST(RiskEstimator, StaleScanDecays)
{
  AdaptationConfig config;
  RiskEstimator estimator(config);
  estimator.update(makeScan(1.0), 0.4, 0.1);
  const double before = estimator.normalizedRisk();
  ScanSummary invalid;
  invalid.valid = false;
  const double after = estimator.update(invalid, 0.4, 0.1);
  EXPECT_LT(after, before);
}

TEST(AdaptationLaw, OpenSpaceExtendsHorizon)
{
  AdaptationConfig config;
  const auto out = computeAdaptation(config, 1.0, 0.0);
  EXPECT_NEAR(out.horizon, config.horizon_nominal + config.horizon_free_gain, 1e-9);
  EXPECT_NEAR(out.obstacle_weight, config.weight_base, 1e-9);
}

TEST(AdaptationLaw, RiskShortensHorizonAndRaisesWeight)
{
  AdaptationConfig config;
  const auto out = computeAdaptation(config, 0.0, 1.0);
  EXPECT_NEAR(out.horizon, out.min_horizon, 1e-9);
  EXPECT_NEAR(out.obstacle_weight, config.weight_base + config.weight_risk_gain, 1e-9);
  EXPECT_LE(out.horizon, config.horizon_nominal);
}

TEST(AdaptationLaw, HorizonRespectsBrakingLowerBound)
{
  AdaptationConfig config;
  config.max_linear_speed = 2.0;
  config.braking_accel = 1.0;
  config.control_period = 0.1;
  config.horizon_min = 0.5;

  const auto out = computeAdaptation(config, 0.0, 1.0);
  const double expected = 2.0 / 1.0 + 0.1;
  EXPECT_NEAR(out.min_horizon, expected, 1e-9);
  EXPECT_NEAR(out.horizon, expected, 1e-9);
}

TEST(AdaptationLaw, HorizonNeverExceedsMaximum)
{
  AdaptationConfig config;
  config.horizon_max = 3.0;
  const auto out = computeAdaptation(config, 1.0, 0.0);
  EXPECT_LE(out.horizon, 3.0);
}

TEST(AdaptationLaw, MonotonicInFreeSpace)
{
  AdaptationConfig config;
  const auto narrow = computeAdaptation(config, 0.1, 0.0);
  const auto open = computeAdaptation(config, 0.9, 0.0);
  EXPECT_GT(open.horizon, narrow.horizon);
}

TEST(LocalDistanceField, DistanceIsMetric)
{
  const int width = 10;
  const int height = 10;
  std::vector<uint8_t> occupancy(static_cast<size_t>(width * height), 0U);
  occupancy[5 * width + 5] = 1U;

  LocalDistanceField field;
  field.build(occupancy, width, height, 1.0, 0.0, 0.0);

  EXPECT_NEAR(field.clearance(5.5, 5.5), 0.0, 1e-6);
  EXPECT_NEAR(field.clearance(7.5, 5.5), 2.0, 1e-6);
  EXPECT_NEAR(field.clearance(5.5, 8.5), 3.0, 1e-6);
  EXPECT_NEAR(field.clearance(8.5, 8.5), 3.0 * std::sqrt(2.0), 0.05);
  EXPECT_LT(field.clearance(-0.5, 5.5), 0.0);
}
