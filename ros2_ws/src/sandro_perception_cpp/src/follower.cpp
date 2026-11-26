#include "sandro_perception_cpp/follower.hpp"

#include <algorithm>
#include <cmath>

// follow.py, line by line: the same sums in the same order, so that the two
// give the same target from the same points.

namespace sandro_perception {

namespace {

// numpy's median: the middle one, or the mean of the two middle ones.
double median(std::vector<double> &values) {
  const std::size_t count = values.size(), half = count / 2;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(half), values.end());
  const double upper = values[half];
  if (count % 2 == 1) {
    return upper;
  }
  const double lower = *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(half));
  return (lower + upper) / 2.0;
}

}  // namespace

void Follower::update(const double t, const std::vector<double> &points, const double floor,
                      const double x, const double y, const double yaw) {
  if (has_place_ && t - seen_ > s_.search_s) {
    has_place_ = false;
  }
  standing_x_.clear();
  standing_y_.clear();
  const std::size_t count = points.size() / 3;
  for (std::size_t k = 0; k < count; ++k) {
    const double z = points[3 * k + 2] - floor;
    if (z > s_.low_m && z < s_.high_m) {
      standing_x_.push_back(points[3 * k]);
      standing_y_.push_back(points[3 * k + 1]);
    }
  }
  const std::size_t standing = standing_x_.size();
  const auto few = static_cast<std::size_t>(s_.min_points / 2);
  const auto enough = static_cast<std::size_t>(s_.min_points);
  if (standing < few) {
    return;
  }
  const double c = std::cos(yaw), sn = std::sin(yaw);
  if (has_place_ && track(t, c, sn)) {
    return;
  }
  if (has_place_ && t - seen_ < s_.regate_s) {
    return;
  }
  ahead_.resize(standing);
  left_.resize(standing);
  std::size_t gated = 0, nearest = 0;
  double nearest_ahead = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < standing; ++k) {
    ahead_[k] = (standing_x_[k] - x) * c + (standing_y_[k] - y) * sn;
    left_[k] = -(standing_x_[k] - x) * sn + (standing_y_[k] - y) * c;
    if (ahead_[k] > s_.gate_near_m && ahead_[k] < s_.gate_far_m && std::fabs(left_[k]) < s_.gate_half_m) {
      ++gated;
      if (ahead_[k] < nearest_ahead) {
        nearest_ahead = ahead_[k];
        nearest = k;
      }
    }
  }
  if (gated < enough) {
    return;
  }
  // The nearest of them and what stands with it.
  const double inf = std::numeric_limits<double>::infinity();
  std::size_t things = 0;
  double thing_low = inf, thing_high = -inf, beside_low = inf, beside_high = -inf;
  for (std::size_t k = 0; k < standing; ++k) {
    if (std::hypot(ahead_[k] - ahead_[nearest], left_[k] - left_[nearest]) < s_.radius_m) {
      ++things;
      thing_low = std::min(thing_low, left_[k]);
      thing_high = std::max(thing_high, left_[k]);
    }
    // Anything standing just beside it makes it wider than it looks in the gate.
    if (std::fabs(ahead_[k] - ahead_[nearest]) < 0.15 &&
        std::fabs(left_[k] - left_[nearest]) < s_.max_width_m) {
      beside_low = std::min(beside_low, left_[k]);
      beside_high = std::max(beside_high, left_[k]);
    }
  }
  if (things < enough || thing_high - thing_low > s_.max_width_m ||
      beside_high - beside_low > s_.max_width_m) {
    return;
  }
  for (int axis = 0; axis < 2; ++axis) {
    const std::vector<double> &source = axis == 0 ? standing_x_ : standing_y_;
    sort_.clear();
    for (std::size_t k = 0; k < standing; ++k) {
      if (std::hypot(ahead_[k] - ahead_[nearest], left_[k] - left_[nearest]) < s_.radius_m) {
        sort_.push_back(source[k]);
      }
    }
    place_[static_cast<std::size_t>(axis)] = median(sort_);
  }
  has_place_ = true;
  velocity_ = {0.0, 0.0};
  seen_ = t;
}

// The target among the standing points, near where it is expected; false when
// it is not there.
bool Follower::track(const double t, const double c, const double sn) {
  const double unseen = t - seen_;
  const double ahead = std::min(std::max(t - seen_, 0.0), s_.predict_s);
  const std::array<double, 2> expected{place_[0] + velocity_[0] * ahead, place_[1] + velocity_[1] * ahead};
  const double reach =
      std::min(s_.radius_m + s_.widen_m_s * std::max(0.0, unseen - 0.1), s_.widen_max_m);
  near_x_.clear();
  near_y_.clear();
  for (std::size_t k = 0; k < standing_x_.size(); ++k) {
    if (std::hypot(standing_x_[k] - expected[0], standing_y_[k] - expected[1]) < reach) {
      near_x_.push_back(standing_x_[k]);
      near_y_.push_back(standing_y_[k]);
    }
  }
  const std::size_t near = near_x_.size();
  const auto few = static_cast<std::size_t>(s_.min_points / 2);
  if (near < few) {
    return false;
  }
  sort_ = near_x_;
  const double middle_x = median(sort_);
  sort_ = near_y_;
  const double middle_y = median(sort_);
  std::size_t core = 0;
  const double inf = std::numeric_limits<double>::infinity();
  double across_low = inf, across_high = -inf;
  for (std::size_t k = 0; k < near; ++k) {
    if (std::hypot(near_x_[k] - middle_x, near_y_[k] - middle_y) < s_.core_m) {
      ++core;
    }
    const double across = -(near_x_[k] - middle_x) * sn + (near_y_[k] - middle_y) * c;
    across_low = std::min(across_low, across);
    across_high = std::max(across_high, across);
  }
  const bool all = core < few;       // too few near the middle: the middle of all of them
  if (all) {
    core = near;
  }
  // Standing against a wall its points merge with the wall's: wider than a
  // target is, across the robot's view. Its place is then kept.
  if (across_high - across_low > s_.max_width_m && near > 4 * core) {
    seen_ = t;
    return true;
  }
  std::array<double, 2> centre{};
  for (int axis = 0; axis < 2; ++axis) {
    const std::vector<double> &source = axis == 0 ? near_x_ : near_y_;
    sort_.clear();
    for (std::size_t k = 0; k < near; ++k) {
      if (all || std::hypot(near_x_[k] - middle_x, near_y_[k] - middle_y) < s_.core_m) {
        sort_.push_back(source[k]);
      }
    }
    centre[static_cast<std::size_t>(axis)] = median(sort_);
  }
  const std::array<double, 2> place{(1.0 - s_.blend) * expected[0] + s_.blend * centre[0],
                                    (1.0 - s_.blend) * expected[1] + s_.blend * centre[1]};
  if (0.0 < unseen && unseen < 1.0) {
    std::array<double, 2> velocity{(place[0] - place_[0]) / unseen, (place[1] - place_[1]) / unseen};
    const double speed = std::hypot(velocity[0], velocity[1]);
    if (speed > s_.max_speed_m_s) {
      const double factor = s_.max_speed_m_s / speed;
      velocity[0] *= factor;
      velocity[1] *= factor;
    }
    velocity_ = {(1.0 - s_.velocity_blend) * velocity_[0] + s_.velocity_blend * velocity[0],
                 (1.0 - s_.velocity_blend) * velocity_[1] + s_.velocity_blend * velocity[1]};
  } else {
    velocity_ = {0.0, 0.0};
  }
  place_ = place;
  seen_ = t;
  return true;
}

Target Follower::target(const double t, const double x, const double y, const double yaw) const {
  Target target;
  if (!has_place_ || t - seen_ > s_.search_s) {
    return target;
  }
  target.valid = true;
  target.age = std::max(0.0, t - seen_);
  const double dx = place_[0] - x, dy = place_[1] - y;
  target.range = std::hypot(dx, dy);
  if (target.range > 1e-6 && target.age < s_.predict_s) {
    target.away = (velocity_[0] * dx + velocity_[1] * dy) / target.range;
  }
  target.bearing = std::remainder(std::atan2(dy, dx) - yaw, 2.0 * M_PI);
  return target;
}

}  // namespace sandro_perception
