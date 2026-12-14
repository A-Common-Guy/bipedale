#include "sandro_perception_cpp/height_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <Eigen/Dense>

// Every expression here keeps the order and the precision of its line in
// height_profile.py (named in the comments): the sums are not rearranged and
// the file is compiled without contraction into fused multiply-adds, so that
// both give the same bits where the same libm and BLAS-free arithmetic run.

namespace sandro_perception {

namespace {

constexpr double kNever = -1e9;
constexpr double kTwoPi = 2.0 * M_PI;

// Python's floor division and modulo for a positive divisor.
inline std::int64_t modulo(std::int64_t value, std::int64_t n) {
  const std::int64_t m = value % n;
  return m < 0 ? m + n : m;
}

inline std::int64_t floor_int(double value) { return static_cast<std::int64_t>(std::floor(value)); }

}  // namespace

bool leg_forward_kinematics(const double theta_inner, const double theta_outer, const Body &body,
                            double *x, double *y) {
  const double p = body.upper_m * (std::cos(theta_outer) - std::cos(theta_inner));
  const double q = body.base_m + body.upper_m * (std::sin(theta_inner) + std::sin(theta_outer));
  const double radius = std::hypot(p, q);
  if (radius > 2.0 * body.lower_m) {
    return false;
  }
  const double b1 = std::acos(std::min(1.0, radius / (2.0 * body.lower_m))) + std::atan2(p, q);
  *x = -body.upper_m * std::sin(theta_inner) + body.lower_m * std::cos(b1);
  *y = body.upper_m * std::cos(theta_inner) + body.lower_m * std::sin(b1);
  return true;
}

std::array<double, 3> euler(const std::array<double, 4> &q) {
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  return {std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
          std::asin(std::max(-1.0, std::min(1.0, 2 * (w * y - z * x)))),
          std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
}

std::array<double, 9> rotation(const double roll, const double pitch, const double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch),
               cy = std::cos(yaw), sy = std::sin(yaw);
  return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
          sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
          -sp, cp * sr, cp * cr};
}

namespace {

// _axle_points(): the two wheel centres in the body frame, right then left.
std::array<std::array<double, 3>, 2> axle_points(const std::array<double, 4> &joints,
                                                 const Body &body) {
  double rx, ry, lx, ly;
  if (!leg_forward_kinematics(joints[0], joints[1], body, &rx, &ry)) {
    rx = 0.5 * body.base_m;
    ry = 0.17;
  }
  if (!leg_forward_kinematics(joints[2], joints[3], body, &lx, &ly)) {
    lx = 0.5 * body.base_m;
    ly = 0.17;
  }
  return {{{body.rear_pivot_x_m + 1.0 * rx, -body.half_track_m, body.pivot_z_m - ry},
           {body.front_pivot_x_m + -1.0 * lx, body.half_track_m, body.pivot_z_m - ly}}};
}

}  // namespace

HeightProfile::HeightProfile(const Settings &settings) : s_(settings), n_(settings.cells) {
  const std::size_t slots = static_cast<std::size_t>(n_) * n_;
  height_.assign(slots, 0.0F);
  seen_.assign(slots, kNever);
  candidate_.assign(slots, 0.0F);
  candidate_seen_.assign(slots, kNever);
  key_i_.assign(slots, std::numeric_limits<std::int64_t>::min());
  key_j_.assign(slots, std::numeric_limits<std::int64_t>::min());
  axles_ = axle_points({0.41, 0.22, 0.22, 0.41}, s_.body);
  count_.assign(slots, 0);
  total_.assign(slots, 0.0);
  squares_.assign(slots, 0.0);
  top_.assign(slots, 0.0);
  known_.assign(slots, 0);
  obstacle_.assign(slots, 0);
  drop_.assign(slots, 0);
  window_.assign(slots, 0.0F);
}

// Poses ------------------------------------------------------------------

HeightProfile::Frame HeightProfile::frame(const Point &right, const Point &left) const {
  Frame f;
  f.r = rotation(roll_, pitch_, yaw_);
  const auto &r = f.r;
  const double ax = right[0], ay = right[1], az = right[2];
  const double bx = left[0], by = left[1], bz = left[2];
  const double mx = 0.5 * (ax + bx), my = 0.5 * (ay + by), mz = 0.5 * (az + bz);
  f.right = {r[0] * ax + r[1] * ay + r[2] * az, r[3] * ax + r[4] * ay + r[5] * az,
             r[6] * ax + r[7] * ay + r[8] * az};
  f.left = {r[0] * bx + r[1] * by + r[2] * bz, r[3] * bx + r[4] * by + r[5] * bz,
            r[6] * bx + r[7] * by + r[8] * bz};
  f.x = x_ - (r[0] * mx + r[1] * my + r[2] * mz);
  f.y = y_ - (r[3] * mx + r[4] * my + r[5] * mz);
  return f;
}

HeightProfile::Origin HeightProfile::origin() const {
  const Frame f = frame(axles_[0], axles_[1]);
  const double radius = s_.body.wheel_radius_m;
  return {f.x, f.y,
          ((floor_[0] + radius - f.right[2]) + (floor_[1] + radius - f.left[2])) / 2, f.r};
}

void HeightProfile::update_state(const double t, const std::array<double, 4> &joints,
                                 const std::array<double, 2> &wheel_velocity,
                                 const std::array<double, 4> &quaternion_xyzw,
                                 const double pitch_rate, const double yaw_rate) {
  const auto angles = euler(quaternion_xyzw);
  const double roll = angles[0], pitch = angles[1], yaw = angles[2];
  yaw_rate_ = yaw_rate;
  double dt = 0.0;
  if (has_time_ && 0.0 < t - time_ && t - time_ < 0.5) {
    dt = t - time_;
    // The wheels turn relative to the body: add its pitch rate.
    const double speed =
        s_.body.wheel_radius_m * (0.5 * (wheel_velocity[0] + wheel_velocity[1]) + pitch_rate);
    speed_ = speed;
    const double heading = yaw_ + 0.5 * std::remainder(yaw - yaw_, kTwoPi);
    x_ += speed * std::cos(heading) * dt;
    y_ += speed * std::sin(heading) * dt;
  }
  has_time_ = true;
  time_ = t;
  roll_ = roll;
  pitch_ = pitch;
  yaw_ = yaw;
  axles_ = axle_points(joints, s_.body);
  const Frame f = frame(axles_[0], axles_[1]);
  // The floor under each wheel: the map there when it is known, else unchanged.
  std::array<double, 2> height;
  std::array<bool, 2> known;
  floor_under({{{f.right[0] + f.x, f.right[1] + f.y}, {f.left[0] + f.x, f.left[1] + f.y}}}, t,
              &height, &known);
  const double step = s_.floor_rate_m_s * dt;
  for (int k = 0; k < 2; ++k) {
    if (known[k]) {
      floor_[k] = floor_[k] + std::min(std::max(height[k] - floor_[k], -step), step);
    }
  }
  const double radius = s_.body.wheel_radius_m;
  const double z = ((floor_[0] + radius - f.right[2]) + (floor_[1] + radius - f.left[2])) / 2;
  history_.push_back({t, f.x, f.y, z, roll, pitch, yaw});
  const double oldest = t - s_.history_s;
  while (!history_.empty() && history_.front().t < oldest) {
    history_.pop_front();
  }
}

bool HeightProfile::pose_at(const double t, Origin *out) const {
  if (history_.empty()) {
    return false;
  }
  const Sample *a, *b;
  if (t <= history_.front().t) {
    a = b = &history_.front();
  } else if (t >= history_.back().t) {
    a = b = &history_.back();
  } else {
    std::size_t k = 1;
    while (history_[k].t < t) {
      ++k;
    }
    a = &history_[k - 1];
    b = &history_[k];
  }
  const double w = b->t == a->t ? 0.0 : (t - a->t) / (b->t - a->t);
  const double yaw = a->yaw + w * std::remainder(b->yaw - a->yaw, kTwoPi);
  out->x = a->x + w * (b->x - a->x);
  out->y = a->y + w * (b->y - a->y);
  out->z = a->z + w * (b->z - a->z);
  out->r = rotation(a->roll + w * (b->roll - a->roll), a->pitch + w * (b->pitch - a->pitch), yaw);
  return true;
}

Pose HeightProfile::pose(const std::array<double, 3> &offset_m) const {
  const Origin o = origin();
  const auto &r = o.r;
  const double a = offset_m[0], b = offset_m[1], c = offset_m[2];
  Pose pose;
  pose.position = {o.x + (r[0] * a + r[1] * b + r[2] * c), o.y + (r[3] * a + r[4] * b + r[5] * c),
                   o.z + (r[6] * a + r[7] * b + r[8] * c)};
  pose.roll = roll_;
  pose.pitch = pitch_;
  pose.yaw = yaw_;
  return pose;
}

// Map --------------------------------------------------------------------

void HeightProfile::floor_under(const std::array<std::array<double, 2>, 2> &wheels, const double t,
                                std::array<double, 2> *height, std::array<bool, 2> *known) const {
  const double cell = s_.cell_m;
  const double ahead_x = std::cos(yaw_), ahead_y = std::sin(yaw_);
  const double offsets[3] = {-s_.footprint_m, 0.0, s_.footprint_m};
  for (int k = 0; k < 2; ++k) {
    double lowest = std::numeric_limits<double>::infinity();
    bool any_known = false;
    for (const double offset : offsets) {
      const std::int64_t i = floor_int((wheels[k][0] + offset * ahead_x) / cell);
      const std::int64_t j = floor_int((wheels[k][1] + offset * ahead_y) / cell);
      const std::size_t slot = static_cast<std::size_t>(modulo(i, n_) * n_ + modulo(j, n_));
      if (key_i_[slot] == i && key_j_[slot] == j && t - seen_[slot] <= s_.max_age_s) {
        any_known = true;
        lowest = std::min(lowest, static_cast<double>(height_[slot]));
      }
    }
    (*height)[k] = lowest;
    (*known)[k] = any_known;
  }
}

void HeightProfile::prepare_rays(const int rows, const int columns, const double fx,
                                 const double fy, const double cx, const double cy) {
  const RayKey key{rows, columns, fx, fy, cx, cy};
  if (!ray_x_.empty() && key == ray_key_) {
    return;
  }
  ray_key_ = key;
  // optical_to_body(): the mount's rotation times the level camera's axes
  // (optical z along the view, x right, y down).
  const auto r = rotation(s_.mount.roll_rad, s_.mount.pitch_rad, s_.mount.yaw_rad);
  double m[9];
  for (int i = 0; i < 3; ++i) {
    m[3 * i + 0] = 0.0 - r[3 * i + 1];
    m[3 * i + 1] = 0.0 - r[3 * i + 2];
    m[3 * i + 2] = r[3 * i + 0];
  }
  const std::size_t pixels = static_cast<std::size_t>(rows) * columns;
  ray_x_.resize(pixels);
  ray_y_.resize(pixels);
  ray_z_.resize(pixels);
  depth_.resize(pixels);
  std::size_t p = 0;
  for (int row = 0; row < rows; ++row) {
    const double y = (row * s_.stride - cy) / fy;
    for (int column = 0; column < columns; ++column, ++p) {
      const double x = (column * s_.stride - cx) / fx;
      ray_x_[p] = static_cast<float>(x * m[0] + y * m[1] + 1.0 * m[2]);
      ray_y_[p] = static_cast<float>(x * m[3] + y * m[4] + 1.0 * m[5]);
      ray_z_[p] = static_cast<float>(x * m[6] + y * m[7] + 1.0 * m[8]);
    }
  }
}

int HeightProfile::add_depth(const double t, const DepthImage &image, const double fx,
                             const double fy, const double cx, const double cy,
                             const double scale) {
  Origin pose;
  if (!pose_at(t, &pose) || image.data == nullptr || image.width <= 0 || image.height <= 0) {
    return 0;
  }
  const auto &r = pose.r;
  const double x = pose.x, y = pose.y, z = pose.z;
  const int stride = std::max(1, s_.stride);
  const int rows = (image.height + stride - 1) / stride;
  const int columns = (image.width + stride - 1) / stride;
  prepare_rays(rows, columns, fx, fy, cx, cy);
  const std::size_t pixels = static_cast<std::size_t>(rows) * columns;

  // The pixels used, as single-precision metres.
  const float min_range = static_cast<float>(s_.min_range_m);
  const float max_range = static_cast<float>(s_.max_range_m);
  const float scale_f = static_cast<float>(scale);
  const bool scaled = scale != 1.0;
  bool any = false;
  {
    std::size_t p = 0;
    for (int row = 0; row < rows; ++row) {
      const std::uint8_t *line = image.data + static_cast<std::size_t>(row) * stride * image.row_bytes;
      for (int column = 0; column < columns; ++column, ++p) {
        float d;
        if (image.type == DepthImage::Type::kUint16) {
          std::uint16_t raw;
          std::memcpy(&raw, line + 2 * static_cast<std::size_t>(column) * stride, 2);
          if (image.swap_bytes) {
            raw = static_cast<std::uint16_t>((raw >> 8) | (raw << 8));
          }
          d = static_cast<float>(raw);
        } else {
          std::memcpy(&d, line + 4 * static_cast<std::size_t>(column) * stride, 4);
          if (image.zero_non_finite && !std::isfinite(d)) {
            d = 0.0F;
          }
        }
        if (scaled) {
          d *= scale_f;
        }
        depth_[p] = d;
        // Beyond max_range_m a point is too noisy for the map, but still shows a void.
        any = any || (d > min_range && (s_.void_floor || d < max_range));
      }
    }
  }
  if (!any) {
    scan_ready_ = false;
    return 0;
  }

  const double reference = (floor_[0] + floor_[1]) / 2;
  scan_ready_ = true;
  scan_t_ = t;
  scan_reference_ = reference;
  scan_pose_ = pose;
  scan_rows_ = rows;
  scan_columns_ = columns;
  const double cell = s_.cell_m;
  const int n = n_;
  const double half = 0.5 * n * cell - cell;
  const double centre_x = x + s_.window_ahead_m * r[0], centre_y = y + s_.window_ahead_m * r[3];
  const double low_x = (centre_x - half) / cell, low_y = (centre_y - half) / cell;
  const std::int64_t first_i = floor_int(low_x), first_j = floor_int(low_y);
  const Mount &mount = s_.mount;
  const double eye_x = r[0] * mount.x_m + r[1] * mount.y_m + r[2] * mount.z_m + x;
  const double eye_y = r[3] * mount.x_m + r[4] * mount.y_m + r[5] * mount.z_m + y;
  const double eye_z = r[6] * mount.x_m + r[7] * mount.y_m + r[8] * mount.z_m + z;
  // The pixel's place along x and y in cells, counted from the first cell the
  // window reaches, and its height about the floor under the wheels.
  const double t00 = r[0] / cell, t01 = r[1] / cell, t02 = r[2] / cell;
  const double t03 = eye_x / cell - static_cast<double>(first_i);
  const double t10 = r[3] / cell, t11 = r[4] / cell, t12 = r[5] / cell;
  const double t13 = eye_y / cell - static_cast<double>(first_j);
  const double t20 = r[6], t21 = r[7], t22 = r[8], t23 = eye_z - reference;
  const bool voids = s_.void_floor && eye_z > reference;
  const double band_low = s_.band_m[0], band_high = s_.band_m[1];
  const double void_up = (reference + band_low + 0.01) - reference;
  // The window: n - 2 cells wide, so the cells of the points kept count 0 to
  // n - 2 here and no two of them share a slot of the map.
  const double width = 2.0 * half / cell;
  const double x_low = low_x - static_cast<double>(first_i), x_high = x_low + width;
  const double y_low = low_y - static_cast<double>(first_j), y_high = y_low + width;

  std::fill(count_.begin(), count_.end(), 0);
  std::fill(total_.begin(), total_.end(), 0.0);
  std::fill(squares_.begin(), squares_.end(), 0.0);
  std::fill(top_.begin(), top_.end(), -std::numeric_limits<double>::infinity());
  Kept &work = scratch_;
  work.cell_x.clear();
  work.cell_y.clear();
  work.up.clear();
  for (std::size_t p = 0; p < pixels; ++p) {
    const float d = depth_[p];
    bool good = d > min_range;
    // The depth times the ray in single precision, as the rays are; from there double.
    const double px = static_cast<double>(ray_x_[p] * d);
    const double py = static_cast<double>(ray_y_[p] * d);
    const double pz = static_cast<double>(ray_z_[p] * d);
    double cell_x = ((t00 * px + t01 * py) + t02 * pz) + t03;
    double cell_y = ((t10 * px + t11 * py) + t12 * pz) + t13;
    double up = ((t20 * px + t21 * py) + t22 * pz) + t23;
    if (s_.void_floor) {
      const bool is_void = voids && good && up < band_low;
      good = good && d < max_range;
      if (is_void) {
        // Where the ray would have met the floor, at the band's lower end.
        const double part = t23 / (t23 - up);
        cell_x = t03 + (cell_x - t03) * part;
        cell_y = t13 + (cell_y - t13) * part;
        up = void_up;
        good = true;
      }
    } else {
      good = good && d < max_range;
    }
    if (!(good && up > band_low && up < band_high && cell_x > x_low && cell_x < x_high &&
          cell_y > y_low && cell_y < y_high)) {
      continue;
    }
    work.cell_x.push_back(cell_x);
    work.cell_y.push_back(cell_y);
    work.up.push_back(up);
    const std::size_t bin = static_cast<std::size_t>(static_cast<std::int64_t>(cell_x) * n +
                                                     static_cast<std::int64_t>(cell_y));
    ++count_[bin];
    total_[bin] += up;
    squares_[bin] += up * up;
    top_[bin] = std::max(top_[bin], up);
  }
  if (work.up.empty()) {
    return 0;
  }

  // From the window's cells to the map's slots: slot a holds the cell
  // first_i + (a - first_i) % n.
  const float confirm = static_cast<float>(s_.confirm_m);
  const float keep = static_cast<float>(1 - s_.blend), take = static_cast<float>(s_.blend);
  int hits = 0, accepted = 0;
  for (int a = 0; a < n; ++a) {
    const std::int64_t window_i = modulo(a - first_i, n);
    for (int b = 0; b < n; ++b) {
      const std::int64_t window_j = modulo(b - first_j, n);
      const std::size_t bin = static_cast<std::size_t>(window_i * n + window_j);
      if (count_[bin] < s_.min_points) {
        continue;
      }
      ++hits;
      const double number = static_cast<double>(count_[bin]);
      const double average = total_[bin] / number;
      const double deviation = std::sqrt(std::max(squares_[bin] / number - average * average, 0.0));
      // Never above the cell's highest point: half floor and half plank would overshoot.
      const float mean =
          static_cast<float>(reference + std::min(average + s_.spread * deviation, top_[bin]));
      // The floor cell this slot now stands for.
      const std::int64_t ci = first_i + window_i, cj = first_j + window_j;
      const std::size_t slot = static_cast<std::size_t>(a) * n + b;
      const bool held = key_i_[slot] == ci && key_j_[slot] == cj;
      const double seen_before = seen_[slot];
      const bool same = held && t - seen_before <= s_.max_age_s;
      // A cell that is new, or that this image moves by more than confirm_m,
      // waits for the next image to say the same.
      const bool agrees = held && t - candidate_seen_[slot] <= s_.confirm_s &&
                          std::fabs(candidate_[slot] - mean) <= confirm;
      const bool small = same && std::fabs(height_[slot] - mean) <= confirm;
      candidate_[slot] = mean;
      candidate_seen_[slot] = t;
      // A slot that now stands for another floor cell forgets what it held.
      seen_[slot] = held ? seen_before : kNever;
      key_i_[slot] = ci;
      key_j_[slot] = cj;
      if (small || agrees) {
        height_[slot] = same ? keep * height_[slot] + take * mean : mean;
        seen_[slot] = t;
        ++accepted;
      }
    }
  }
  if (hits == 0) {
    return 0;
  }
  ++images_;
  work.valid = true;
  work.cell = cell;
  work.first_i = first_i;
  work.first_j = first_j;
  work.reference = reference;
  work.origin = {x, y, z};
  work.r = r;
  std::swap(kept_, scratch_);
  points_ready_ = false;
  fit_ready_ = false;
  return accepted;
}

const std::vector<double> &HeightProfile::last_points() {
  if (!points_ready_ && kept_.valid) {
    const std::size_t count = kept_.up.size();
    points_.resize(3 * count);
    const double first_i = static_cast<double>(kept_.first_i);
    const double first_j = static_cast<double>(kept_.first_j);
    for (std::size_t k = 0; k < count; ++k) {
      points_[3 * k + 0] = (kept_.cell_x[k] + first_i) * kept_.cell;
      points_[3 * k + 1] = (kept_.cell_y[k] + first_j) * kept_.cell;
      points_[3 * k + 2] = kept_.up[k] + kept_.reference;
    }
    points_ready_ = true;
  }
  return points_;
}

FloorFit HeightProfile::last_fit() {
  if (fit_ready_) {
    return fit_;
  }
  fit_ready_ = true;
  fit_ = FloorFit();
  const std::vector<double> &points = last_points();
  const double forward_x = kept_.r[0], forward_y = kept_.r[3];
  const double norm = std::max(std::hypot(forward_x, forward_y), 1e-9);
  const double ahead_x = forward_x / norm, ahead_y = forward_y / norm;
  const double floor = floor_mean();
  // The plane's least squares through the normal equations, about the points'
  // middle (numpy's lstsq takes the singular values: the same to 1e-12).
  Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
  Eigen::Vector3d b = Eigen::Vector3d::Zero();
  int used = 0;
  const std::size_t count = points.size() / 3;
  for (std::size_t k = 0; k < count; ++k) {
    const double rel_x = points[3 * k] - kept_.origin[0], rel_y = points[3 * k + 1] - kept_.origin[1];
    const double along = rel_x * ahead_x + rel_y * ahead_y;
    const double across = rel_y * ahead_x - rel_x * ahead_y;
    const double z = points[3 * k + 2] - floor;
    if (along > 0.6 && along < 1.6 && std::fabs(across) < 0.4 && std::fabs(z) < 0.08) {
      const Eigen::Vector3d row(along - 1.1, across, 1.0);
      a += row * row.transpose();
      b += row * z;
      ++used;
    }
  }
  if (used < 200) {
    return fit_;
  }
  const Eigen::Vector3d solution = a.ldlt().solve(b);
  fit_.valid = true;
  // A camera that really looks further down than the mount says sees the floor rise ahead.
  fit_.pitch = std::atan(solution[0]);
  fit_.roll = std::atan(solution[1]);
  fit_.offset = solution[2] - 1.1 * solution[0];
  fit_.points = used;
  return fit_;
}

// The scan ------------------------------------------------------------------

bool HeightProfile::last_scan(const ScanSettings &c, Scan *out) {
  out->valid = false;
  out->rays.clear();
  if (!scan_ready_ || c.bin_m <= 0.0 || c.max_range_m <= c.bin_m) {
    return false;
  }
  const auto &r = scan_pose_.r;
  const Mount &mount = s_.mount;
  const double eye_x = r[0] * mount.x_m + r[1] * mount.y_m + r[2] * mount.z_m + scan_pose_.x;
  const double eye_y = r[3] * mount.x_m + r[4] * mount.y_m + r[5] * mount.z_m + scan_pose_.y;
  const double eye_up =
      r[6] * mount.x_m + r[7] * mount.y_m + r[8] * mount.z_m + scan_pose_.z - scan_reference_;
  const int bins = static_cast<int>(std::ceil(c.max_range_m / c.bin_m));
  const int columns = scan_columns_, rows = scan_rows_;
  const std::size_t slots = static_cast<std::size_t>(columns) * bins;
  scan_count_.assign(slots, 0);
  scan_floor_.assign(slots, 0);
  scan_sum_x_.assign(slots, 0.0F);
  scan_sum_y_.assign(slots, 0.0F);
  const float min_range = static_cast<float>(s_.min_range_m);
  const float r0 = static_cast<float>(r[0]), r1 = static_cast<float>(r[1]),
              r2 = static_cast<float>(r[2]), r3 = static_cast<float>(r[3]),
              r4 = static_cast<float>(r[4]), r5 = static_cast<float>(r[5]),
              r6 = static_cast<float>(r[6]), r7 = static_cast<float>(r[7]),
              r8 = static_cast<float>(r[8]);
  const float up0 = static_cast<float>(eye_up);
  const float low = static_cast<float>(c.low_m), high = static_cast<float>(c.high_m),
              rise = static_cast<float>(c.rise), flat = static_cast<float>(c.floor_m);
  const float per_bin = static_cast<float>(1.0 / c.bin_m);
  const float limit = static_cast<float>(c.max_range_m * c.max_range_m);
  std::size_t p = 0;
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column, ++p) {
      const float d = depth_[p];
      if (!(d > min_range)) {
        continue;
      }
      const float px = ray_x_[p] * d, py = ray_y_[p] * d, pz = ray_z_[p] * d;
      const float wx = r0 * px + r1 * py + r2 * pz, wy = r3 * px + r4 * py + r5 * pz;
      const float square = wx * wx + wy * wy;
      if (!(square < limit)) {
        continue;
      }
      const float range = std::sqrt(square);
      const float up = r6 * px + r7 * py + r8 * pz + up0;
      const float slack = rise * range;
      const std::size_t slot =
          static_cast<std::size_t>(column) * bins + static_cast<std::size_t>(range * per_bin);
      if (up > low + slack && up < high) {
        ++scan_count_[slot];
        scan_sum_x_[slot] += wx;
        scan_sum_y_[slot] += wy;
      } else if (std::fabs(up) <= flat + slack) {
        ++scan_floor_[slot];
      }
    }
  }
  out->rays.reserve(static_cast<std::size_t>(columns));
  for (int column = 0; column < columns; ++column) {
    const std::size_t first = static_cast<std::size_t>(column) * bins;
    int hit = -1, floor = -1;
    for (int bin = 0; bin < bins; ++bin) {
      if (scan_count_[first + bin] >= c.min_points) {
        hit = bin;
        break;
      }
      if (scan_floor_[first + bin] >= 2) {
        floor = bin;
      }
    }
    Scan::Ray ray;
    if (hit >= 0) {
      const float number = static_cast<float>(scan_count_[first + hit]);
      const float wx = scan_sum_x_[first + hit] / number, wy = scan_sum_y_[first + hit] / number;
      ray.x = static_cast<float>(eye_x + wx);
      ray.y = static_cast<float>(eye_y + wy);
      ray.range = std::hypot(wx, wy);
      ray.hit = true;
    } else if (floor >= 0) {
      // The view along this column is clear to the far side of that bin: the
      // direction is the column's own (its middle row's ray, laid flat).
      const std::size_t middle =
          static_cast<std::size_t>(rows / 2) * columns + static_cast<std::size_t>(column);
      const float bx = ray_x_[middle], by = ray_y_[middle], bz = ray_z_[middle];
      const float wx = r0 * bx + r1 * by + r2 * bz, wy = r3 * bx + r4 * by + r5 * bz;
      const float norm = std::max(std::hypot(wx, wy), 1e-6F);
      ray.range = static_cast<float>((floor + 1) * c.bin_m);
      ray.x = static_cast<float>(eye_x + wx / norm * ray.range);
      ray.y = static_cast<float>(eye_y + wy / norm * ray.range);
      ray.hit = false;
    } else {
      continue;
    }
    out->rays.push_back(ray);
  }
  out->t = scan_t_;
  out->x = scan_pose_.x;
  out->y = scan_pose_.y;
  out->yaw = std::atan2(r[3], r[0]);
  out->eye_x = eye_x;
  out->eye_y = eye_y;
  out->valid = !out->rays.empty();
  return out->valid;
}

// The local map ------------------------------------------------------------

void HeightProfile::local_map(LocalMap *out) const { local_map(time_, out); }

void HeightProfile::local_map(const double t, LocalMap *out) const {
  const int n = n_;
  const std::array<double, 5> key{static_cast<double>(n), s_.gap_m, s_.cell_m, s_.step_m, s_.slope};
  if (step_.empty() || key != step_key_) {
    step_key_ = key;
    // The change of height that makes an obstacle of two cells, by how far
    // apart they are; none beyond gap_m.
    const auto reach = static_cast<std::int64_t>(std::nearbyint(s_.gap_m / s_.cell_m));
    step_.assign(2 * static_cast<std::size_t>(n), std::numeric_limits<double>::infinity());
    for (std::int64_t gap = 1; gap < n && gap <= reach; ++gap) {
      step_[static_cast<std::size_t>(gap)] =
          s_.step_m + s_.slope * s_.cell_m * static_cast<double>(gap - 1);
    }
  }
  const Origin o = origin();
  const std::int64_t first_i = floor_int((o.x + s_.window_ahead_m * o.r[0]) / s_.cell_m) - n / 2;
  const std::int64_t first_j = floor_int((o.y + s_.window_ahead_m * o.r[3]) / s_.cell_m) - n / 2;
  // The slots in the window's order.
  for (int i = 0; i < n; ++i) {
    const std::int64_t ci = first_i + i;
    const std::size_t a = static_cast<std::size_t>(modulo(ci, n));
    for (int j = 0; j < n; ++j) {
      const std::int64_t cj = first_j + j;
      const std::size_t slot = a * n + static_cast<std::size_t>(modulo(cj, n));
      const std::size_t at = static_cast<std::size_t>(i) * n + j;
      known_[at] = key_i_[slot] == ci && key_j_[slot] == cj && t - seen_[slot] <= s_.max_age_s;
      window_[at] = height_[slot];
      obstacle_[at] = 0;
      drop_[at] = 0;
    }
  }
  const float deep = static_cast<float>((floor_[0] + floor_[1]) / 2 - s_.drop_m);
  // Each known cell against the known cell before it along x, then along y,
  // when no more than gap_m lies between them.
  for (int axis = 0; axis < 2; ++axis) {
    const std::size_t along = axis == 0 ? static_cast<std::size_t>(n) : 1U;
    const std::size_t across = axis == 0 ? 1U : static_cast<std::size_t>(n);
    for (int line = 0; line < n; ++line) {
      int before = -1;
      for (int k = 0; k < n; ++k) {
        const std::size_t at = k * along + line * across;
        if (!known_[at]) {
          continue;
        }
        if (before >= 0) {
          const std::size_t other = before * along + line * across;
          const float change = std::fabs(window_[at] - window_[other]);
          if (static_cast<double>(change) > step_[static_cast<std::size_t>(k - before)]) {
            obstacle_[at] = obstacle_[other] = 1;
            if (std::min(window_[at], window_[other]) < deep) {
              drop_[at] = drop_[other] = 1;
            }
          }
        }
        before = k;
      }
    }
  }
  out->n = n;
  out->cells.resize(static_cast<std::size_t>(n) * n);
  for (std::size_t at = 0; at < out->cells.size(); ++at) {
    out->cells[at] = drop_[at] ? 90 : obstacle_[at] ? 100 : known_[at] ? 0 : -1;
  }
  out->corner_x = static_cast<double>(first_i) * s_.cell_m;
  out->corner_y = static_cast<double>(first_j) * s_.cell_m;
}

void HeightProfile::clear_fan(const std::vector<double> &angles_rad, const LocalMap &local,
                              const double max_m, const bool drops_only,
                              std::vector<double> *out) {
  const int n = n_;
  const double cell = s_.cell_m;
  const double half = s_.body.half_track_m + s_.corridor_margin_m;
  const std::array<double, 4> key{max_m, half, cell, static_cast<double>(n)};
  if (along_.empty() || key != fan_key_) {
    fan_key_ = key;
    // numpy's arange(0.5 * cell, max_m, 0.5 * cell) and linspace(-half, half, count).
    const double start = 0.5 * cell;
    const double delta = (start + start) - start;
    const auto steps = static_cast<std::int64_t>(std::ceil((max_m - start) / start));
    along_.resize(static_cast<std::size_t>(std::max<std::int64_t>(steps, 0)));
    for (std::size_t k = 0; k < along_.size(); ++k) {
      along_[k] = start + static_cast<double>(k) * delta;
    }
    const auto count = static_cast<std::size_t>(2 * static_cast<std::int64_t>(std::ceil(2 * half / cell)) + 1);
    const double spacing = (half - -half) / static_cast<double>(count - 1);
    across_.resize(count);
    for (std::size_t k = 0; k < count; ++k) {
      across_[k] = static_cast<double>(k) * spacing + -half;
    }
    across_[count - 1] = half;
  }
  out->resize(angles_rad.size());
  const double top = n + 0.5;
  for (std::size_t a = 0; a < angles_rad.size(); ++a) {
    const double yaw = yaw_ + angles_rad[a];
    const double ahead_x = std::cos(yaw), ahead_y = std::sin(yaw);
    const double left_x = -ahead_y, left_y = ahead_x;
    double free = max_m;
    bool blocked = false;
    // The corridor's points, each to its cell from the map's corner. (The sums
    // stay in this order: standing square to the map, the points lie on the
    // cells' edges, and the rounding decides the side.)
    for (std::size_t k = 0; k < along_.size() && !blocked; ++k) {
      const double base_x = x_ + along_[k] * ahead_x, base_y = y_ + along_[k] * ahead_y;
      for (const double side : across_) {
        double px = (base_x + side * left_x - local.corner_x) / cell;
        double py = (base_y + side * left_y - local.corner_y) / cell;
        px = std::floor(std::min(std::max(px, -1.0), top));
        py = std::floor(std::min(std::max(py, -1.0), top));
        if (px < 0.0 || py < 0.0 || px >= n || py >= n) {
          continue;       // the rim of free cells, where every point off the map lands
        }
        const std::int8_t value =
            local.cells[static_cast<std::size_t>(px) * n + static_cast<std::size_t>(py)];
        if (drops_only ? value == 90 : value >= 90) {
          free = along_[k];
          blocked = true;
          break;
        }
      }
    }
    (*out)[a] = free;
  }
}

}  // namespace sandro_perception
