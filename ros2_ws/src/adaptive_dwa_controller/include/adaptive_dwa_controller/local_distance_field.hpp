// Copyright 2026. Course project: rule-based adaptive DWA for Nav2.

#ifndef ADAPTIVE_DWA_CONTROLLER__LOCAL_DISTANCE_FIELD_HPP_
#define ADAPTIVE_DWA_CONTROLLER__LOCAL_DISTANCE_FIELD_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace adaptive_dwa
{

/// Small Euclidean distance transform (chamfer 3-4, two passes) over a local
/// window of the costmap. It is rebuilt once per control cycle and provides
///   * O(1) clearance queries for trajectory scoring, and
///   * the collision test used to discard infeasible rollouts.
///
/// "Obstacle" cells are the ones the caller flags as non-traversable (in our
/// controller: cost >= INSCRIBED_INFLATED_OBSTACLE, i.e. already accounting
/// for the footprint through the inflation layer).
class LocalDistanceField
{
public:
  void clear()
  {
    distance_.clear();
    width_ = 0;
    height_ = 0;
    resolution_ = 0.0;
    origin_x_ = 0.0;
    origin_y_ = 0.0;
  }

  bool valid() const {return width_ > 0 && height_ > 0;}
  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}

  void build(
    const std::vector<uint8_t> & occupancy,
    int width,
    int height,
    double resolution,
    double origin_x,
    double origin_y)
  {
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_x_ = origin_x;
    origin_y_ = origin_y;

    if (width <= 0 || height <= 0 ||
      occupancy.size() < static_cast<size_t>(width) * static_cast<size_t>(height))
    {
      clear();
      return;
    }

    const float big = std::numeric_limits<float>::max() / 4.0f;
    distance_.assign(static_cast<size_t>(width) * static_cast<size_t>(height), big);
    for (size_t i = 0; i < distance_.size(); ++i) {
      if (occupancy[i] != 0U) {
        distance_[i] = 0.0f;
      }
    }

    const float diag = static_cast<float>(std::sqrt(2.0));
    auto at = [this](int x, int y) -> float & {
        return distance_[static_cast<size_t>(y) * static_cast<size_t>(width_) +
               static_cast<size_t>(x)];
      };

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        float & d = at(x, y);
        if (d == 0.0f) {
          continue;
        }
        if (x > 0) {d = std::min(d, at(x - 1, y) + 1.0f);}
        if (y > 0) {
          d = std::min(d, at(x, y - 1) + 1.0f);
          if (x > 0) {d = std::min(d, at(x - 1, y - 1) + diag);}
          if (x + 1 < width_) {d = std::min(d, at(x + 1, y - 1) + diag);}
        }
      }
    }
    for (int y = height_ - 1; y >= 0; --y) {
      for (int x = width_ - 1; x >= 0; --x) {
        float & d = at(x, y);
        if (d == 0.0f) {
          continue;
        }
        if (x + 1 < width_) {d = std::min(d, at(x + 1, y) + 1.0f);}
        if (y + 1 < height_) {
          d = std::min(d, at(x, y + 1) + 1.0f);
          if (x + 1 < width_) {d = std::min(d, at(x + 1, y + 1) + diag);}
          if (x > 0) {d = std::min(d, at(x - 1, y + 1) + diag);}
        }
      }
    }
  }

  /// Clearance in metres, or -1 when the query is outside the window.
  double clearance(double wx, double wy) const
  {
    if (!valid() || resolution_ <= 0.0) {
      return -1.0;
    }
    const double fx = (wx - origin_x_) / resolution_;
    const double fy = (wy - origin_y_) / resolution_;
    if (fx < 0.0 || fy < 0.0) {
      return -1.0;
    }
    const int cx = static_cast<int>(fx);
    const int cy = static_cast<int>(fy);
    if (cx >= width_ || cy >= height_) {
      return -1.0;
    }
    const float d = distance_[static_cast<size_t>(cy) * static_cast<size_t>(width_) +
                              static_cast<size_t>(cx)];
    return static_cast<double>(d) * resolution_;
  }

private:
  std::vector<float> distance_;
  int width_{0};
  int height_{0};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
};

}  // namespace adaptive_dwa

#endif  // ADAPTIVE_DWA_CONTROLLER__LOCAL_DISTANCE_FIELD_HPP_
