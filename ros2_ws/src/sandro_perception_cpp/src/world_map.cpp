#include "sandro_perception_cpp/world_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include <Eigen/Dense>

namespace sandro_perception {

namespace {

constexpr double kTwoPi = 2.0 * M_PI;

inline std::int64_t floor_int(double value) { return static_cast<std::int64_t>(std::floor(value)); }
inline std::int64_t floor_div(std::int64_t a, std::int64_t b) {
  return a >= 0 ? a / b : -((-a + b - 1) / b);
}
inline double clamp(double value, double low, double high) {
  return std::min(std::max(value, low), high);
}

Eigen::Matrix3d as_matrix(const std::array<double, 9> &a) {
  Eigen::Matrix3d m;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      m(i, j) = a[3 * i + j];
    }
  }
  return m;
}

void from_matrix(const Eigen::Matrix3d &m, std::array<double, 9> *a) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      (*a)[3 * i + j] = 0.5 * (m(i, j) + m(j, i));
    }
  }
}

}  // namespace

Pose2 compose(const Pose2 &a, const Pose2 &b) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, std::remainder(a.yaw + b.yaw, kTwoPi)};
}

Pose2 inverse(const Pose2 &a) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), -a.yaw};
}

WorldMap::WorldMap(const WorldSettings &settings) : s_(settings) { clear(); }

void WorldMap::clear() {
  chunks_.clear();
  has_last_ = false;
  correction_ = Pose2();
  covariance_ = {1e-6, 0, 0, 0, 1e-6, 0, 0, 0, 1e-6};
  localized_ = true;
  disagreed_ = 0;
  has_odom_ = false;
  has_used_ = false;
  pending_ = false;
  ++revision_;
}

// The grid ---------------------------------------------------------------

const WorldMap::Chunk *WorldMap::find(const std::int64_t cx, const std::int64_t cy) const {
  const std::int64_t k = key(cx, cy);
  if (has_last_ && k == last_key_) {
    return last_chunk_;
  }
  const auto found = chunks_.find(k);
  last_key_ = k;
  has_last_ = true;
  last_chunk_ = found == chunks_.end() ? nullptr : found->second.get();
  return last_chunk_;
}

WorldMap::Chunk *WorldMap::make(const std::int64_t cx, const std::int64_t cy) {
  auto &slot = chunks_[key(cx, cy)];
  if (!slot) {
    slot = std::make_unique<Chunk>();
    slot->cells.fill(kUnknown);
    has_last_ = false;
  }
  return slot.get();
}

std::int8_t WorldMap::at(const std::int64_t ix, const std::int64_t iy) const {
  const std::int64_t cx = floor_div(ix, kChunk), cy = floor_div(iy, kChunk);
  const Chunk *chunk = find(cx, cy);
  if (chunk == nullptr) {
    return kUnknown;
  }
  return chunk->cells[static_cast<std::size_t>((iy - cy * kChunk) * kChunk + (ix - cx * kChunk))];
}

std::int8_t WorldMap::value(const double x, const double y) const {
  return at(floor_int(x / s_.cell_m), floor_int(y / s_.cell_m));
}

std::size_t WorldMap::occupied_cells() const {
  std::size_t count = 0;
  for (const auto &entry : chunks_) {
    for (const std::int8_t v : entry.second->cells) {
      count += v != kUnknown && v >= s_.occupied;
    }
  }
  return count;
}

void WorldMap::occupancy(Occupancy *out) const {
  out->cell_m = s_.cell_m;
  out->cells.clear();
  out->width = out->height = 0;
  if (chunks_.empty()) {
    return;
  }
  std::int64_t x0 = std::numeric_limits<std::int64_t>::max(), y0 = x0;
  std::int64_t x1 = std::numeric_limits<std::int64_t>::min(), y1 = x1;
  std::vector<std::pair<std::array<std::int64_t, 2>, const Chunk *>> all;
  for (const auto &entry : chunks_) {
    const std::int64_t cx = key_x(entry.first), cy = key_y(entry.first);
    all.push_back({{cx, cy}, entry.second.get()});
    x0 = std::min(x0, cx);
    x1 = std::max(x1, cx);
    y0 = std::min(y0, cy);
    y1 = std::max(y1, cy);
  }
  out->width = static_cast<int>((x1 - x0 + 1) * kChunk);
  out->height = static_cast<int>((y1 - y0 + 1) * kChunk);
  out->origin_x = static_cast<double>(x0 * kChunk) * s_.cell_m;
  out->origin_y = static_cast<double>(y0 * kChunk) * s_.cell_m;
  out->cells.assign(static_cast<std::size_t>(out->width) * out->height, -1);
  for (const auto &entry : all) {
    const std::size_t left = static_cast<std::size_t>((entry.first[0] - x0) * kChunk);
    const std::size_t bottom = static_cast<std::size_t>((entry.first[1] - y0) * kChunk);
    for (int j = 0; j < kChunk; ++j) {
      std::int8_t *row = &out->cells[(bottom + j) * out->width + left];
      const std::int8_t *from = &entry.second->cells[static_cast<std::size_t>(j) * kChunk];
      for (int i = 0; i < kChunk; ++i) {
        const std::int8_t v = from[i];
        row[i] = v == kUnknown ? -1 : v >= s_.occupied ? 100 : v <= s_.free ? 0 : -1;
      }
    }
  }
}

// The pose ---------------------------------------------------------------

void WorldMap::relocalize(const Pose2 &pose, const Pose2 &in_odom, const double sigma_m,
                          const double sigma_rad) {
  correction_ = compose(pose, inverse(in_odom));
  covariance_ = {sigma_m * sigma_m, 0, 0, 0, sigma_m * sigma_m, 0, 0, 0, sigma_rad * sigma_rad};
  localized_ = chunks_.empty();
  disagreed_ = 0;
  has_used_ = false;
  pending_ = false;
  odom_ = in_odom;
  last_pose_ = pose;
}

void WorldMap::predict(const Pose2 &odom, const double t) {
  if (has_odom_) {
    const double dx = odom.x - odom_.x, dy = odom.y - odom_.y;
    const double turn = std::fabs(std::remainder(odom.yaw - odom_.yaw, kTwoPi));
    const double distance = std::hypot(dx, dy);
    const double dt = clamp(t - odom_t_, 0.0, 5.0);
    // The step in the map, about which a yaw error swings the pose.
    const double c = std::cos(correction_.yaw), s = std::sin(correction_.yaw);
    Eigen::Matrix3d f = Eigen::Matrix3d::Identity();
    f(0, 2) = -(s * dx + c * dy);
    f(1, 2) = c * dx - s * dy;
    Eigen::Matrix3d p = f * as_matrix(covariance_) * f.transpose();
    p(0, 0) += s_.drift_m2_per_m * distance;
    p(1, 1) += s_.drift_m2_per_m * distance;
    p(2, 2) += s_.drift_rad2_per_m * distance + s_.drift_rad2_per_rad * turn + s_.drift_rad2_per_s * dt;
    from_matrix(p, &covariance_);
  }
  has_odom_ = true;
  odom_ = odom;
  odom_t_ = t;
}

MatchReport WorldMap::add_scan(const Scan &scan) {
  MatchReport report;
  if (!scan.valid) {
    return report;
  }
  const Pose2 odom{scan.x, scan.y, scan.yaw};
  if (pending_) {
    relocalize(last_pose_, odom, pending_sigma_m_, pending_sigma_rad_);
    has_odom_ = false;
  }
  predict(odom, scan.t);
  if (has_used_ && localized_) {
    const double moved = std::hypot(odom.x - used_.x, odom.y - used_.y);
    const double turned = std::fabs(std::remainder(odom.yaw - used_.yaw, kTwoPi));
    if (moved < s_.every_m && turned < s_.every_rad && scan.t - used_t_ < s_.every_s &&
        scan.t >= used_t_) {
      return report;
    }
  }
  has_used_ = true;
  used_ = odom;
  used_t_ = scan.t;

  const Pose2 prior = compose(correction_, odom);
  Pose2 pose = prior;

  const bool matched = match(scan, prior, &pose, &report);
  if (matched) {
    report.result = MatchReport::Result::kMatched;
    report.shift = {pose.x - prior.x, pose.y - prior.y, std::remainder(pose.yaw - prior.yaw, kTwoPi)};
    correction_ = compose(pose, inverse(odom));
    disagreed_ = 0;
    if (!localized_) {
      // Back in a map it did not draw from here: one wall agreeing leaves the
      // place along it open. Nothing is drawn until the pose is held all round.
      const double trace = covariance_[0] + covariance_[4];
      const double det = covariance_[0] * covariance_[4] - covariance_[1] * covariance_[3];
      const double largest = 0.5 * trace + std::sqrt(std::max(0.25 * trace * trace - det, 0.0));
      localized_ = 3.0 * std::sqrt(largest) <= s_.wide_m && 3.0 * std::sqrt(covariance_[8]) <= 0.2;
      if (!localized_) {
        last_pose_ = pose;
        return report;
      }
    }
  } else if (report.known >= s_.min_points || !localized_) {
    // Ground the map knows, and the scan does not fit it: someone standing
    // there, or the pose is further off than was searched. Look wider next time.
    report.result = MatchReport::Result::kDisagreed;
    ++disagreed_;
    covariance_[0] += 4e-4;
    covariance_[4] += 4e-4;
    covariance_[8] += 1e-4;
    last_pose_ = prior;
    return report;
  } else {
    report.result = MatchReport::Result::kNew;
  }
  integrate(scan, correction_);
  last_pose_ = compose(correction_, odom);
  return report;
}

// Matching ---------------------------------------------------------------

bool WorldMap::match(const Scan &scan, const Pose2 &prior, Pose2 *pose, MatchReport *report) {
  // The hits in the body's frame.
  body_x_.clear();
  body_y_.clear();
  weight_.clear();
  const double co = std::cos(scan.yaw), so = std::sin(scan.yaw);
  double reach_body = 0.0, mean_range = 0.0;
  for (const Scan::Ray &ray : scan.rays) {
    if (!ray.hit) {
      continue;
    }
    const double dx = ray.x - scan.x, dy = ray.y - scan.y;
    const double bx = co * dx + so * dy, by = -so * dx + co * dy;
    body_x_.push_back(static_cast<float>(bx));
    body_y_.push_back(static_cast<float>(by));
    const double noise = s_.depth_noise * ray.range * ray.range;
    weight_.push_back(static_cast<float>(s_.sigma_m * s_.sigma_m / (s_.sigma_m * s_.sigma_m + noise * noise)));
    const double radius = std::hypot(bx, by);
    reach_body = std::max(reach_body, radius);
    mean_range += radius;
  }
  const int hits = static_cast<int>(body_x_.size());
  report->hits = hits;
  if (hits < s_.min_points || chunks_.empty()) {
    return false;
  }
  // Each hit's normal, from its neighbours along the scan: a hit on a wall
  // tells the pose across the wall only. (A wall the map has shorter than the
  // scan sees it would otherwise pull the pose back along itself.) A hit
  // with no neighbours, a table's leg, tells both ways: no normal.
  normal_x_.assign(static_cast<std::size_t>(hits), 0.0F);
  normal_y_.assign(static_cast<std::size_t>(hits), 0.0F);
  for (int k = 0; k < hits; ++k) {
    const double range = std::hypot(body_x_[k], body_y_[k]);
    // Far hits are noisy along the view: a longer chord for the same angle.
    const double chord = std::max(0.25, 12.0 * s_.depth_noise * range * range);
    const double gap = 0.10 + 0.10 * range;         // between neighbours on one surface
    int a = k, b = k;
    double length = 0.0;
    for (int reach = 1; reach <= 40 && length < chord; ++reach) {
      const int low = std::max(k - reach, 0), high = std::min(k + reach, hits - 1);
      if (low < a) {
        if (std::hypot(body_x_[low] - body_x_[a], body_y_[low] - body_y_[a]) > gap) {
          break;
        }
        a = low;
      }
      if (high > b) {
        if (std::hypot(body_x_[high] - body_x_[b], body_y_[high] - body_y_[b]) > gap) {
          break;
        }
        b = high;
      }
      length = std::hypot(body_x_[b] - body_x_[a], body_y_[b] - body_y_[a]);
    }
    if (length >= chord && b - a >= 6) {
      // From the middle of three hits at each end: their noise is along the view.
      const double tx = (body_x_[b] + body_x_[b - 1] + body_x_[b - 2]) -
                        (body_x_[a] + body_x_[a + 1] + body_x_[a + 2]);
      const double ty = (body_y_[b] + body_y_[b - 1] + body_y_[b - 2]) -
                        (body_y_[a] + body_y_[a + 1] + body_y_[a + 2]);
      const double norm = std::max(std::hypot(tx, ty), 1e-9);
      normal_x_[k] = static_cast<float>(-ty / norm);
      normal_y_[k] = static_cast<float>(tx / norm);
    } else if (range > 2.0) {
      weight_[k] = 0.0F;                             // neither a wall nor near: noise
    }
  }
  mean_range /= hits;

  // How far to look: three sigma of the pose.
  const Eigen::Matrix3d p = as_matrix(covariance_);
  const double trace = p(0, 0) + p(1, 1), det = p(0, 0) * p(1, 1) - p(0, 1) * p(1, 0);
  const double largest = 0.5 * trace + std::sqrt(std::max(0.25 * trace * trace - det, 0.0));
  const double window = clamp(3.0 * std::sqrt(std::max(largest, 0.0)), s_.window_min_m, s_.window_max_m);
  const double window_yaw =
      clamp(3.0 * std::sqrt(std::max(p(2, 2), 0.0)), s_.window_min_rad, s_.window_max_rad);
  report->window_m = window;
  report->window_rad = window_yaw;
  const bool wide = window > s_.wide_m;

  // The map around, and each cell's distance to the nearest occupied one.
  const double cell = s_.cell_m;
  const double half = reach_body + window + s_.reach_m + 2.0 * cell;
  const std::int64_t x0 = floor_int((prior.x - half) / cell), y0 = floor_int((prior.y - half) / cell);
  const int n = static_cast<int>(std::ceil(2.0 * half / cell)) + 1;
  const std::size_t size = static_cast<std::size_t>(n) * n;
  window_.resize(size);
  distance_.resize(size);
  const float big = static_cast<float>(s_.reach_m);
  int occupied = 0;
  for (int j = 0; j < n; ++j) {
    for (int i = 0; i < n; ++i) {
      const std::int8_t v = at(x0 + i, y0 + j);
      const std::size_t k = static_cast<std::size_t>(j) * n + i;
      window_[k] = v;
      const bool wall = v != kUnknown && v >= s_.occupied;
      occupied += wall;
      distance_[k] = wall ? 0.0F : big;
    }
  }
  if (occupied < s_.min_map_cells) {
    return false;
  }
  const float straight = static_cast<float>(cell), diagonal = static_cast<float>(cell * M_SQRT2);
  for (int j = 0; j < n; ++j) {
    float *row = &distance_[static_cast<std::size_t>(j) * n];
    for (int i = 0; i < n; ++i) {
      float d = row[i];
      if (i > 0) d = std::min(d, row[i - 1] + straight);
      if (j > 0) {
        d = std::min(d, row[i - n] + straight);
        if (i > 0) d = std::min(d, row[i - n - 1] + diagonal);
        if (i < n - 1) d = std::min(d, row[i - n + 1] + diagonal);
      }
      row[i] = d;
    }
  }
  for (int j = n - 1; j >= 0; --j) {
    float *row = &distance_[static_cast<std::size_t>(j) * n];
    for (int i = n - 1; i >= 0; --i) {
      float d = row[i];
      if (i < n - 1) d = std::min(d, row[i + 1] + straight);
      if (j < n - 1) {
        d = std::min(d, row[i + n] + straight);
        if (i < n - 1) d = std::min(d, row[i + n + 1] + diagonal);
        if (i > 0) d = std::min(d, row[i + n - 1] + diagonal);
      }
      row[i] = std::min(d, big);
    }
  }
  // A hit on ground never seen is a wall not yet drawn, not a contradiction:
  // priced flat, it pulls nowhere (else the wall ahead, longer than the map
  // has it, drags the pose back along itself).
  const float flat = static_cast<float>(s_.unknown_m);
  for (std::size_t k = 0; k < size; ++k) {
    if (window_[k] == kUnknown) {
      distance_[k] = std::min(distance_[k], flat);
    }
  }

  // The walls' evidence, blurred: its ridge runs along the middle of a wall
  // however many cells thick it was drawn, so the fine match holds the pose
  // to less than a cell (the distance map is flat on the wall's own cells,
  // and what is flat lets the pose creep, and the map after it).
  const double blur_cells = std::max(s_.sigma_m / cell, 0.5);
  const int radius = static_cast<int>(std::ceil(2.5 * blur_cells));
  std::vector<float> kernel(static_cast<std::size_t>(2 * radius + 1));
  float total = 0.0F;
  for (int k = -radius; k <= radius; ++k) {
    kernel[static_cast<std::size_t>(k + radius)] =
        static_cast<float>(std::exp(-0.5 * k * k / (blur_cells * blur_cells)));
    total += kernel[static_cast<std::size_t>(k + radius)];
  }
  const float peak = total / kernel[static_cast<std::size_t>(radius)];   // a straight wall reads 1
  for (float &k : kernel) {
    k /= total;
  }
  field_.assign(size, 0.0F);
  blur_.assign(size, 0.0F);
  const float full = static_cast<float>(s_.high);
  for (int j = 0; j < n; ++j) {
    for (int i = radius; i < n - radius; ++i) {
      float sum = 0.0F;
      for (int k = -radius; k <= radius; ++k) {
        const std::int8_t v = window_[static_cast<std::size_t>(j) * n + i + k];
        if (v > 0) {
          sum += kernel[static_cast<std::size_t>(k + radius)] * static_cast<float>(v);
        }
      }
      blur_[static_cast<std::size_t>(j) * n + i] = sum / full;
    }
  }
  for (int j = radius; j < n - radius; ++j) {
    for (int i = 0; i < n; ++i) {
      float sum = 0.0F;
      for (int k = -radius; k <= radius; ++k) {
        sum += kernel[static_cast<std::size_t>(k + radius)] *
               blur_[static_cast<std::size_t>(j + k) * n + i];
      }
      field_[static_cast<std::size_t>(j) * n + i] = sum * peak;
    }
  }

  Eigen::Matrix3d prior_information = p.inverse();
  if (!prior_information.allFinite()) {
    prior_information = Eigen::Matrix3d::Identity() * 1e6;
  }
  const double gain = s_.information / (s_.sigma_m * s_.sigma_m);

  // Coarse: every pose of a grid over the window, the hits read off the
  // distance map at their cells.
  double step = wide ? 2.0 * cell : cell;
  double step_yaw = step / std::max(mean_range, 1.0);
  int nxy = static_cast<int>(std::ceil(window / step));
  int nyaw = static_cast<int>(std::ceil(window_yaw / step_yaw));
  while ((2 * nxy + 1) * (2 * nxy + 1) * (2 * nyaw + 1) > s_.max_poses) {
    step_yaw *= 1.3;
    step += 0.5 * cell;
    nxy = static_cast<int>(std::ceil(window / step));
    nyaw = static_cast<int>(std::ceil(window_yaw / step_yaw));
  }
  report->poses = (2 * nxy + 1) * (2 * nxy + 1) * (2 * nyaw + 1);
  const int stride = std::max(1, (hits + s_.coarse_points - 1) / s_.coarse_points);
  const int shift_cells = std::max(1, static_cast<int>(std::lround(step / cell)));
  step = shift_cells * cell;
  const double scale = 0.5 * gain * stride;
  double best = std::numeric_limits<double>::infinity();
  Pose2 found = prior;
  const float reach2 = big * big;
  for (int a = -nyaw; a <= nyaw; ++a) {
    const double dyaw = a * step_yaw;
    const double c = std::cos(prior.yaw + dyaw), s = std::sin(prior.yaw + dyaw);
    cell_x_.clear();
    cell_y_.clear();
    coarse_weight_.clear();
    for (int k = 0; k < hits; k += stride) {
      coarse_weight_.push_back(weight_[k]);
      const double px = prior.x + c * body_x_[k] - s * body_y_[k];
      const double py = prior.y + s * body_x_[k] + c * body_y_[k];
      cell_x_.push_back(static_cast<std::int32_t>(floor_int(px / cell) - x0));
      cell_y_.push_back(static_cast<std::int32_t>(floor_int(py / cell) - y0));
    }
    const std::size_t used = cell_x_.size();
    for (int v = -nxy; v <= nxy; ++v) {
      const int dj = v * shift_cells;
      for (int u = -nxy; u <= nxy; ++u) {
        const int di = u * shift_cells;
        float sum = 0.0F;
        for (std::size_t k = 0; k < used; ++k) {
          const int i = cell_x_[k] + di, j = cell_y_[k] + dj;
          if (i < 0 || j < 0 || i >= n || j >= n) {
            sum += coarse_weight_[k] * reach2;
            continue;
          }
          const float d = distance_[static_cast<std::size_t>(j) * n + i];
          sum += coarse_weight_[k] * d * d;
        }
        const Eigen::Vector3d delta(u * step, v * step, dyaw);
        const double cost = scale * sum + 0.5 * delta.dot(prior_information * delta);
        if (cost < best) {
          best = cost;
          found = {prior.x + delta[0], prior.y + delta[1], prior.yaw + dyaw};
        }
      }
    }
  }

  // Fine: Gauss-Newton on the distances, read between the cells, with the
  // odometry's pose as a prior: it holds what the scan cannot tell.
  const auto read_in = [&](const std::vector<float> &distance_, const double beyond, const double px,
                           const double py, double *d, double *gx, double *gy) {
    const double u = (px / cell - static_cast<double>(x0)) - 0.5;
    const double v = (py / cell - static_cast<double>(y0)) - 0.5;
    const int i = static_cast<int>(std::floor(u)), j = static_cast<int>(std::floor(v));
    if (i < 0 || j < 0 || i >= n - 1 || j >= n - 1) {
      *d = beyond;
      *gx = *gy = 0.0;
      return;
    }
    const double a = u - i, b = v - j;
    const std::size_t k = static_cast<std::size_t>(j) * n + i;
    const double d00 = distance_[k], d10 = distance_[k + 1], d01 = distance_[k + n],
                 d11 = distance_[k + n + 1];
    *d = (1 - a) * (1 - b) * d00 + a * (1 - b) * d10 + (1 - a) * b * d01 + a * b * d11;
    *gx = ((1 - b) * (d10 - d00) + b * (d11 - d01)) / cell;
    *gy = ((1 - a) * (d01 - d00) + a * (d11 - d10)) / cell;
  };
  const auto unknown = [&](const double px, const double py) {
    const std::int64_t i = floor_int(px / cell) - x0, j = floor_int(py / cell) - y0;
    return i < 0 || j < 0 || i >= n || j >= n ||
           window_[static_cast<std::size_t>(j) * n + static_cast<std::size_t>(i)] == kUnknown;
  };
  const auto read = [&](const double px, const double py, double *d, double *gx, double *gy) {
    read_in(distance_, s_.reach_m, px, py, d, gx, gy);
  };
  // The distance's slope, kept only across the hit's wall.
  const auto across = [&](const int k, const double c, const double s, double *gx, double *gy) {
    if (normal_x_[k] == 0.0F && normal_y_[k] == 0.0F) {
      return;
    }
    const double nx = c * normal_x_[k] - s * normal_y_[k], ny = s * normal_x_[k] + c * normal_y_[k];
    const double along = *gx * nx + *gy * ny;
    *gx = along * nx;
    *gy = along * ny;
  };
  // What a hit on its wall tells of the pose: a distance whose slope is one
  // across the wall. (Not the distance map's own slope, which is flat on the
  // wall's cells: the hits that fit best would tell nothing.)
  const auto curvature = [&](const int k, const double c, const double s, const double rx,
                             const double ry, Eigen::Matrix3d *h) {
    if (normal_x_[k] == 0.0F && normal_y_[k] == 0.0F) {
      return;       // it pulls the pose, but is not counted on: it may lie on a wall after all
    }
    const double nx = c * normal_x_[k] - s * normal_y_[k], ny = s * normal_x_[k] + c * normal_y_[k];
    const Eigen::Vector3d j(nx, ny, -nx * ry + ny * rx);
    *h += weight_[k] * j * j.transpose();
  };
  Eigen::Matrix3d scan_information = Eigen::Matrix3d::Zero();
  const double outlier = 0.95 * s_.reach_m, neutral = 0.9 * s_.unknown_m;
  for (int iteration = 0; iteration < 12; ++iteration) {
    const double c = std::cos(found.yaw), s = std::sin(found.yaw);
    Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (int k = 0; k < hits; ++k) {
      const double rx = c * body_x_[k] - s * body_y_[k], ry = s * body_x_[k] + c * body_y_[k];
      double d, gx, gy;
      read(found.x + rx, found.y + ry, &d, &gx, &gy);
      if (d >= outlier || (d >= neutral && unknown(found.x + rx, found.y + ry))) {
        continue;
      }
      // Up the ridge: about its top the evidence falls as the square of the
      // distance over the blur, so its slope times the blur squared stands
      // for distance times the distance's slope.
      double f;
      read_in(field_, 0.0, found.x + rx, found.y + ry, &f, &gx, &gy);
      across(k, c, s, &gx, &gy);
      const Eigen::Vector3d j(gx, gy, -gx * ry + gy * rx);
      g -= weight_[k] * (s_.sigma_m * s_.sigma_m) * j;
      curvature(k, c, s, rx, ry, &h);
    }
    scan_information = gain * h;
    const Eigen::Vector3d off(found.x - prior.x, found.y - prior.y,
                              std::remainder(found.yaw - prior.yaw, kTwoPi));
    const Eigen::Matrix3d total =
        scan_information + prior_information + 1e-3 * gain * Eigen::Matrix3d::Identity();
    Eigen::Vector3d move = -total.ldlt().solve(gain * g + prior_information * off);
    const double length = std::hypot(move[0], move[1]);
    if (length > 0.05) {
      move.head<2>() *= 0.05 / length;
    }
    move[2] = clamp(move[2], -0.03, 0.03);
    found.x += move[0];
    found.y += move[1];
    found.yaw += move[2];
    if (length < 5e-4 && std::fabs(move[2]) < 2e-4) {
      break;
    }
  }

  // Does it agree? Of the hits on ground the map knows, how many lie on a wall.
  const double c = std::cos(found.yaw), s = std::sin(found.yaw);
  int inliers = 0, known = 0;
  Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
  for (int k = 0; k < hits; ++k) {
    const double rx = c * body_x_[k] - s * body_y_[k], ry = s * body_x_[k] + c * body_y_[k];
    const double px = found.x + rx, py = found.y + ry;
    double d, gx, gy;
    read(px, py, &d, &gx, &gy);
    // Ground the map holds free: a cell with some evidence of a wall, not yet
    // enough to count as one, is no contradiction.
    const std::int64_t wi = floor_int(px / cell) - x0, wj = floor_int(py / cell) - y0;
    const bool seen = !unknown(px, py) &&
                      window_[static_cast<std::size_t>(wj) * n + static_cast<std::size_t>(wi)] <= 0;
    if (d < s_.inlier_m) {
      ++inliers;
      ++known;
      curvature(k, c, s, rx, ry, &h);
    } else if (seen) {
      ++known;
    }
  }
  report->inliers = inliers;
  report->known = known;
  const double agree = static_cast<double>(inliers) / std::max(known, 1);
  const bool strict = wide || !localized_;
  if (inliers < (strict ? s_.wide_points : s_.min_points) ||
      agree < (strict ? s_.wide_agree : s_.min_agree)) {
    return false;
  }
  const Eigen::Matrix3d posterior = (prior_information + gain * h).inverse();
  if (!posterior.allFinite()) {
    return false;
  }
  from_matrix(posterior, &covariance_);
  found.yaw = std::remainder(found.yaw, kTwoPi);
  *pose = found;
  return true;
}

// Adding a scan ------------------------------------------------------------

void WorldMap::integrate(const Scan &scan, const Pose2 &correction) {
  const double cell = s_.cell_m;
  const double c = std::cos(correction.yaw), s = std::sin(correction.yaw);
  const auto to_map = [&](const double x, const double y, double *mx, double *my) {
    *mx = correction.x + c * x - s * y;
    *my = correction.y + s * x + c * y;
  };
  double ex, ey;
  to_map(scan.eye_x, scan.eye_y, &ex, &ey);
  double low_x = ex, high_x = ex, low_y = ey, high_y = ey;
  for (const Scan::Ray &ray : scan.rays) {
    double mx, my;
    to_map(ray.x, ray.y, &mx, &my);
    low_x = std::min(low_x, mx);
    high_x = std::max(high_x, mx);
    low_y = std::min(low_y, my);
    high_y = std::max(high_y, my);
  }
  const std::int64_t x0 = floor_int(low_x / cell) - 1, y0 = floor_int(low_y / cell) - 1;
  const int width = static_cast<int>(floor_int(high_x / cell) - x0) + 2;
  const int height = static_cast<int>(floor_int(high_y / cell) - y0) + 2;
  mark_.assign(static_cast<std::size_t>(width) * height, 0);
  const double eu = ex / cell - static_cast<double>(x0), ev = ey / cell - static_cast<double>(y0);
  for (const Scan::Ray &ray : scan.rays) {
    double mx, my;
    to_map(ray.x, ray.y, &mx, &my);
    const double u = mx / cell - static_cast<double>(x0), v = my / cell - static_cast<double>(y0);
    // The view is clear up to the hit less its own uncertainty.
    double part = 1.0;
    if (ray.hit) {
      const double length = std::max(static_cast<double>(ray.range), 1e-3);
      const double noise = 3.0 * s_.depth_noise * length * length;
      part = std::max(0.0, 1.0 - std::max(1.5 * cell, noise) / length);
    }
    const double du = (u - eu) * part, dv = (v - ev) * part;
    const int steps = static_cast<int>(std::ceil(2.0 * std::max(std::fabs(du), std::fabs(dv))));
    for (int k = 0; k <= steps; ++k) {
      const double w = steps == 0 ? 0.0 : static_cast<double>(k) / steps;
      const int i = static_cast<int>(eu + w * du), j = static_cast<int>(ev + w * dv);
      std::uint8_t &m = mark_[static_cast<std::size_t>(j) * width + i];
      if (m == 0) {
        m = 1;
      }
    }
    if (ray.hit && ray.range <= s_.far_m) {
      mark_[static_cast<std::size_t>(static_cast<int>(v)) * width + static_cast<int>(u)] = 2;
    }
  }
  for (int j = 0; j < height; ++j) {
    for (int i = 0; i < width; ++i) {
      const std::uint8_t m = mark_[static_cast<std::size_t>(j) * width + i];
      if (m == 0) {
        continue;
      }
      const std::int64_t ix = x0 + i, iy = y0 + j;
      if (m == 2 && s_.firm < s_.high) {
        // A hit beside a wall that stands firm is that wall, seen a few
        // centimetres off: drawn beside it, the wall would thicken, shift
        // with every small error of the pose, and take the pose with it.
        const std::int8_t own = at(ix, iy);
        if (own == kUnknown || own < s_.occupied) {
          bool beside = false;
          for (int dj = -1; dj <= 1 && !beside; ++dj) {
            for (int di = -1; di <= 1; ++di) {
              const std::int8_t v = at(ix + di, iy + dj);
              if (v != kUnknown && v >= s_.firm) {
                beside = true;
                break;
              }
            }
          }
          if (beside) {
            continue;
          }
        }
      }
      const std::int64_t cx = floor_div(ix, kChunk), cy = floor_div(iy, kChunk);
      Chunk *chunk = make(cx, cy);
      std::int8_t &v = chunk->cells[static_cast<std::size_t>((iy - cy * kChunk) * kChunk + (ix - cx * kChunk))];
      const int before = v == kUnknown ? 0 : v;
      const int change = m == 1 ? s_.miss : s_.hit;
      v = static_cast<std::int8_t>(std::min(std::max(before + change, s_.low), s_.high));
    }
  }
  has_last_ = false;
  ++revision_;
}

// The file -----------------------------------------------------------------

void WorldMap::serialize(std::string *out) const {
  out->clear();
  out->reserve(48 + chunks_.size() * (16 + kChunk * kChunk));
  const double numbers[4] = {s_.cell_m, last_pose_.x, last_pose_.y, last_pose_.yaw};
  const std::int64_t counts[2] = {kChunk, static_cast<std::int64_t>(chunks_.size())};
  out->append("SWMAP01\n", 8);
  out->append(reinterpret_cast<const char *>(numbers), sizeof(numbers));
  out->append(reinterpret_cast<const char *>(counts), sizeof(counts));
  for (const auto &entry : chunks_) {
    const std::int64_t at[2] = {key_x(entry.first), key_y(entry.first)};
    out->append(reinterpret_cast<const char *>(at), sizeof(at));
    out->append(reinterpret_cast<const char *>(entry.second->cells.data()), kChunk * kChunk);
  }
}

bool WorldMap::write(const std::string &path, const std::string &bytes) {
  const std::string partial = path + ".part";
  std::FILE *file = std::fopen(partial.c_str(), "wb");
  if (file == nullptr) {
    return false;
  }
  bool good = std::fwrite(bytes.data(), 1, bytes.size(), file) == bytes.size();
  good = std::fclose(file) == 0 && good;
  if (!good) {
    std::remove(partial.c_str());
    return false;
  }
  return std::rename(partial.c_str(), path.c_str()) == 0;
}

bool WorldMap::save(const std::string &path) const {
  std::string bytes;
  serialize(&bytes);
  return write(path, bytes);
}

bool WorldMap::load(const std::string &path, const double sigma_m, const double sigma_rad) {
  std::FILE *file = std::fopen(path.c_str(), "rb");
  if (file == nullptr) {
    return false;
  }
  char magic[8];
  double numbers[4];
  std::int64_t counts[2];
  bool good = std::fread(magic, 1, 8, file) == 8 && std::memcmp(magic, "SWMAP01\n", 8) == 0 &&
              std::fread(numbers, 8, 4, file) == 4 && std::fread(counts, 8, 2, file) == 2 &&
              counts[0] == kChunk && std::fabs(numbers[0] - s_.cell_m) < 1e-9 && counts[1] >= 0 &&
              counts[1] < 100000;
  std::unordered_map<std::int64_t, std::unique_ptr<Chunk>> chunks;
  for (std::int64_t k = 0; good && k < counts[1]; ++k) {
    std::int64_t at[2];
    auto chunk = std::make_unique<Chunk>();
    good = std::fread(at, 8, 2, file) == 2 &&
           std::fread(chunk->cells.data(), 1, kChunk * kChunk, file) ==
               static_cast<std::size_t>(kChunk * kChunk);
    if (good) {
      chunks[key(at[0], at[1])] = std::move(chunk);
    }
  }
  std::fclose(file);
  if (!good) {
    return false;
  }
  clear();
  chunks_ = std::move(chunks);
  last_pose_ = {numbers[1], numbers[2], numbers[3]};
  pending_ = true;
  pending_sigma_m_ = sigma_m;
  pending_sigma_rad_ = sigma_rad;
  localized_ = chunks_.empty();
  return true;
}

}  // namespace sandro_perception
