#include "sandro_controllers/rl_policy_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#ifndef SANDRO_CONTROLLERS_NO_FILES
#include <fstream>
#endif

namespace sandro_controllers {
namespace {

constexpr std::array<std::size_t, 4> kLegs{0U, 1U, 3U, 4U};
constexpr std::array<std::size_t, 2> kWheels{2U, 5U};
// gravity, gyro, leg position, leg velocity, wheel velocity, last action
constexpr int kFrameWithoutCommand = 3 + 3 + 4 + 4 + 2 + 6;

// A cursor over a policy image; every field of the format is 4 bytes wide.
struct Image {
  const std::uint8_t *data;
  std::size_t left;

  template <typename T> bool read(T &value) {
    if (left < sizeof(T)) {
      return false;
    }
    std::memcpy(&value, data, sizeof(T));
    data += sizeof(T);
    left -= sizeof(T);
    return true;
  }
  // `count` floats in place, or null when the image ends before them.
  const float *floats(const std::size_t count) {
    if (left / sizeof(float) < count) {
      return nullptr;
    }
    const auto *values = reinterpret_cast<const float *>(data);
    data += count * sizeof(float);
    left -= count * sizeof(float);
    return values;
  }
};

bool finite(const RlPolicyState &state) {
  for (std::size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(state.position[i]) || !std::isfinite(state.velocity[i])) {
      return false;
    }
  }
  return true;
}

bool imu_fresh(const RlPolicyState &state) {
  return std::all_of(state.orientation.begin(), state.orientation.end(),
                     [](double v) { return std::isfinite(v); }) &&
         std::all_of(state.angular_velocity.begin(), state.angular_velocity.end(),
                     [](double v) { return std::isfinite(v); }) &&
         (state.orientation[0] != 0.0 || state.orientation[1] != 0.0 ||
          state.orientation[2] != 0.0 || state.orientation[3] != 0.0);
}

} // namespace

void affine_by_columns(const float *weight, const float *bias, const float *x, float *y,
                       const std::size_t rows, const std::size_t columns) {
  const float *__restrict w = weight;
  float *__restrict out = y;
  for (std::size_t i = 0; i < rows; ++i) {
    out[i] = bias[i];
  }
  // Every output is its bias plus the products in column order. Four columns
  // and eight rows at a time: eight independent sums in flight, which is what
  // an in-order FPU (Cortex-M7) needs to hide the latency of its multiply-add.
  std::size_t j = 0;
  for (; j + 4U <= columns; j += 4U, w += 4U * rows) {
    const float x0 = x[j], x1 = x[j + 1U], x2 = x[j + 2U], x3 = x[j + 3U];
    const float *__restrict c0 = w;
    const float *__restrict c1 = w + rows;
    const float *__restrict c2 = w + 2U * rows;
    const float *__restrict c3 = w + 3U * rows;
    std::size_t i = 0;
    for (; i + 8U <= rows; i += 8U) {
      float a0 = out[i], a1 = out[i + 1U], a2 = out[i + 2U], a3 = out[i + 3U];
      float a4 = out[i + 4U], a5 = out[i + 5U], a6 = out[i + 6U], a7 = out[i + 7U];
      a0 += c0[i] * x0, a1 += c0[i + 1U] * x0, a2 += c0[i + 2U] * x0, a3 += c0[i + 3U] * x0;
      a4 += c0[i + 4U] * x0, a5 += c0[i + 5U] * x0, a6 += c0[i + 6U] * x0, a7 += c0[i + 7U] * x0;
      a0 += c1[i] * x1, a1 += c1[i + 1U] * x1, a2 += c1[i + 2U] * x1, a3 += c1[i + 3U] * x1;
      a4 += c1[i + 4U] * x1, a5 += c1[i + 5U] * x1, a6 += c1[i + 6U] * x1, a7 += c1[i + 7U] * x1;
      a0 += c2[i] * x2, a1 += c2[i + 1U] * x2, a2 += c2[i + 2U] * x2, a3 += c2[i + 3U] * x2;
      a4 += c2[i + 4U] * x2, a5 += c2[i + 5U] * x2, a6 += c2[i + 6U] * x2, a7 += c2[i + 7U] * x2;
      a0 += c3[i] * x3, a1 += c3[i + 1U] * x3, a2 += c3[i + 2U] * x3, a3 += c3[i + 3U] * x3;
      a4 += c3[i + 4U] * x3, a5 += c3[i + 5U] * x3, a6 += c3[i + 6U] * x3, a7 += c3[i + 7U] * x3;
      out[i] = a0, out[i + 1U] = a1, out[i + 2U] = a2, out[i + 3U] = a3;
      out[i + 4U] = a4, out[i + 5U] = a5, out[i + 6U] = a6, out[i + 7U] = a7;
    }
    for (; i < rows; ++i) {
      float a = out[i];
      a += c0[i] * x0;
      a += c1[i] * x1;
      a += c2[i] * x2;
      a += c3[i] * x3;
      out[i] = a;
    }
  }
  for (; j < columns; ++j, w += rows) {
    const float xj = x[j];
    for (std::size_t i = 0; i < rows; ++i) {
      out[i] += w[i] * xj;
    }
  }
}

bool MlpPolicy::load(const std::string &path, std::string *error) {
#ifdef SANDRO_CONTROLLERS_NO_FILES
  *error = "cannot open policy file '" + path + "': built without file access";
  return false;
#else
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) {
    *error = "cannot open policy file '" + path + "'";
    return false;
  }
  const auto size = static_cast<std::size_t>(in.tellg());
  // Whole floats, so the weights are aligned; a stray tail is kept in the
  // size and rejected below as trailing bytes.
  std::vector<float> storage((size + sizeof(float) - 1) / sizeof(float));
  in.seekg(0);
  if (!in.read(reinterpret_cast<char *>(storage.data()), static_cast<std::streamsize>(size))) {
    *error = "cannot read policy file '" + path + "'";
    return false;
  }
  if (!load(reinterpret_cast<const std::uint8_t *>(storage.data()), size, path, error)) {
    return false;
  }
  storage_ = std::move(storage);  // the heap block, and so the views, stay put
  return true;
#endif
}

bool MlpPolicy::load(const std::uint8_t *data, const std::size_t size, const std::string &name,
                     std::string *error) {
  weights_.clear();
  biases_.clear();
  activations_.clear();
  storage_.clear();
  quantized_.clear();
  activation_levels_ = 0;
  activation_ranges_.clear();
  if (data == nullptr || reinterpret_cast<std::uintptr_t>(data) % alignof(float) != 0U) {
    *error = "'" + name + "': the policy image is missing or misaligned";
    return false;
  }
  Image in{data, size};
  if (size < 8U || std::memcmp(data, "SNDRMLP1", 8U) != 0) {
    *error = "'" + name + "' is not a SNDRMLP1 policy file";
    return false;
  }
  in.data += 8U;
  in.left -= 8U;
  std::uint32_t layers{};
  std::uint32_t inputs{};
  if (!in.read(activation_) || !in.read(layers) || !in.read(inputs) ||
      !in.read(observation_clip_) || !in.read(action_clip_) || activation_ > 2U ||
      layers == 0U || layers > 16U || inputs == 0U || inputs > 4096U) {
    *error = "'" + name + "': invalid header";
    return false;
  }
  const float *mean = in.floats(inputs);
  const float *std = in.floats(inputs);
  if (mean == nullptr || std == nullptr ||
      (Eigen::Map<const Eigen::ArrayXf>(std, inputs) <= 0.0F).any()) {
    *error = "'" + name + "': invalid normaliser";
    return false;
  }
  mean_ = Eigen::Map<const Eigen::VectorXf>(mean, inputs);
  inverse_std_ = Eigen::Map<const Eigen::VectorXf>(std, inputs).cwiseInverse();
  std::uint32_t previous = inputs;
  for (std::uint32_t i = 0; i < layers; ++i) {
    std::uint32_t in_size{};
    std::uint32_t out_size{};
    if (!in.read(in_size) || !in.read(out_size) || in_size != previous || out_size == 0U ||
        out_size > 4096U) {
      *error = "'" + name + "': layer " + std::to_string(i) + " has the wrong shape";
      weights_.clear();
      biases_.clear();
      return false;
    }
    // The file holds W row-major as (in x out); the same bytes read
    // column-major are W transposed, (out x in).
    const float *weight = in.floats(static_cast<std::size_t>(in_size) * out_size);
    const float *bias = in.floats(out_size);
    if (weight == nullptr || bias == nullptr) {
      *error = "'" + name + "': truncated at layer " + std::to_string(i);
      weights_.clear();
      biases_.clear();
      return false;
    }
    weights_.emplace_back(weight, out_size, in_size);
    biases_.emplace_back(bias, out_size);
    activations_.emplace_back(out_size);
    previous = out_size;
  }
  activations_.emplace_back(inputs);
  if (in.left != 0U) {
    *error = "'" + name + "': trailing bytes";
    weights_.clear();
    biases_.clear();
    return false;
  }
  return true;
}

bool MlpPolicy::quantize(const MlpQuantization &q, std::string *error) {
  const std::size_t layers = weights_.size();
  if (layers == 0U) {
    *error = "no policy is loaded";
    return false;
  }
  if ((q.weight_bits != 0 && (q.weight_bits < 2 || q.weight_bits > 16)) ||
      (q.activation_bits != 0 && (q.activation_bits < 2 || q.activation_bits > 16))) {
    *error = "quantisation bits must be 0 (off) or 2 to 16";
    return false;
  }
  if (q.activation_bits != 0) {
    if (q.activation_ranges.size() != 2U * layers) {
      *error = "quantisation needs " + std::to_string(2U * layers) +
               " activation range values (low and high per layer), got " +
               std::to_string(q.activation_ranges.size());
      return false;
    }
    for (std::size_t i = 0; i < layers; ++i) {
      const double low = q.activation_ranges[2U * i], high = q.activation_ranges[2U * i + 1U];
      if (!std::isfinite(low) || !std::isfinite(high) || !(high > low)) {
        *error = "quantisation: activation range " + std::to_string(i) + " is empty";
        return false;
      }
    }
  }
  if (q.weight_bits != 0) {
    std::size_t total = 0U;
    for (const auto &w : weights_) {
      total += static_cast<std::size_t>(w.size());
    }
    std::vector<float> rounded(total);
    const double levels = static_cast<double>((1 << (q.weight_bits - 1)) - 1);
    float *out = rounded.data();
    for (std::size_t i = 0; i < layers; ++i) {
      const auto &w = weights_[i];
      Eigen::Map<Eigen::MatrixXf> target(out, w.rows(), w.cols());
      const double layer_peak = w.cwiseAbs().maxCoeff();
      for (Eigen::Index r = 0; r < w.rows(); ++r) {
        const double peak = q.per_row ? static_cast<double>(w.row(r).cwiseAbs().maxCoeff())
                                      : layer_peak;
        const double scale = (peak > 0.0 ? peak : 1.0) / levels;
        for (Eigen::Index col = 0; col < w.cols(); ++col) {
          target(r, col) = static_cast<float>(std::nearbyint(w(r, col) / scale) * scale);
        }
      }
      new (&weights_[i]) Eigen::Map<const Eigen::MatrixXf>(out, w.rows(), w.cols());
      out += target.size();
    }
    quantized_ = std::move(rounded);  // the heap block, and so the views, stay put
  }
  activation_levels_ = q.activation_bits != 0 ? (1 << q.activation_bits) - 1 : 0;
  activation_ranges_.assign(q.activation_ranges.begin(), q.activation_ranges.end());
  return true;
}

const Eigen::VectorXf &MlpPolicy::run(const Eigen::VectorXf &observation) {
  Eigen::VectorXf &input = activations_.back();
  input = ((observation - mean_).cwiseProduct(inverse_std_))
              .cwiseMax(-observation_clip_)
              .cwiseMin(observation_clip_);
  const Eigen::VectorXf *x = &input;
  // The layer about to be read, put on its grid (quantize()).
  const auto on_grid = [this](Eigen::VectorXf &values, const std::size_t layer) {
    const float low = activation_ranges_[2U * layer], high = activation_ranges_[2U * layer + 1U];
    const float step = (high - low) / static_cast<float>(activation_levels_);
    for (Eigen::Index k = 0; k < values.size(); ++k) {
      const float v = std::min(std::max(values[k], low), high);
      values[k] = low + std::nearbyint((v - low) / step) * step;
    }
  };
  if (activation_levels_ != 0) {
    on_grid(input, 0U);
  }
  for (std::size_t i = 0; i < weights_.size(); ++i) {
    Eigen::VectorXf &y = activations_[i];
#ifdef SANDRO_CONTROLLERS_COLUMN_KERNEL
    affine_by_columns(weights_[i].data(), biases_[i].data(), x->data(), y.data(),
                      static_cast<std::size_t>(y.size()), static_cast<std::size_t>(x->size()));
#else
    y.noalias() = weights_[i] * *x;
    y += biases_[i];
#endif
    if (i + 1 < weights_.size()) {
      switch (activation_) {
      case 0U:
#ifdef SANDRO_CONTROLLERS_COLUMN_KERNEL
        // The exponential only where it is used: select() evaluates it everywhere.
        for (Eigen::Index k = 0; k < y.size(); ++k) {
          if (!(y[k] > 0.0F)) {
            y[k] = std::exp(y[k]) - 1.0F;
          }
        }
#else
        y = (y.array() > 0.0F).select(y, y.array().exp() - 1.0F);
#endif
        break;
      case 1U:
        y = y.array().tanh();
        break;
      default:
        y = y.cwiseMax(0.0F);
        break;
      }
      if (activation_levels_ != 0) {
        on_grid(y, i + 1U);
      }
    }
    x = &y;
  }
  Eigen::VectorXf &out = activations_[weights_.size() - 1];
  out = out.cwiseMax(-action_clip_).cwiseMin(action_clip_);
  return out;
}

void RlPolicyCore::set_wheel_differential_filter_hz(const double hz) {
  if (!std::isfinite(hz) || hz < 0.0 || hz > kDifferentialFilterMaxHz ||
      hz == settings_.wheel_differential_filter_hz) {
    return;
  }
  if (settings_.wheel_differential_filter_hz <= 0.0) {
    applied_differential_ = 0.5F * (applied_action_[kWheels[0]] - applied_action_[kWheels[1]]);
  }
  settings_.wheel_differential_filter_hz = hz;
}

bool RlPolicyCore::configure(const RlPolicySettings &settings, const int update_rate_hz,
                             std::string *error) {
  const auto &s = settings;
  if (s.history < 1 || s.history_stride < 1 || (s.command_size != 3 && s.command_size != 4) ||
      (s.profile_size != 0 && s.profile_size != kProfileSize) ||
      (s.jump_size != 0 && s.jump_size != 2) || !(s.jump_window_s > 0.0) ||
      !(s.jump_height_max_m > 0.0) ||
      !(s.profile_clip_max_m > s.profile_clip_min_m) || !(s.profile_timeout_s > 0.0) ||
      !(s.policy_rate_hz > 0.0) || update_rate_hz <= 0 || !(s.forward_m_s > 0.0) ||
      !(s.yaw_rad_s > 0.0) || !(s.height_max_m > s.height_min_m) ||
      (s.command_size == 4 && !(s.roll_rad > 0.0)) || !(s.leg_kp_nm_rad > 0.0) ||
      !(s.wheel_kd_nm_s_rad > 0.0) || !(s.stand_s > 0.0) || !(s.wheel_filter_hz >= 0.0) ||
      !(s.wheel_differential_filter_hz >= 0.0) ||
      !(s.oscillation_leg_rad_s >= 0.0) || !(s.oscillation_wheel_rad_s >= 0.0) ||
      !(s.oscillation_window_s > 0.0) || !(s.oscillation_hold_s >= 0.0) || !(s.hand_over_tilt_rad > 0.0) ||
      !(s.upright_tilt_rad > 0.0)) {
    *error = "inconsistent policy settings";
    return false;
  }
  const double ratio = static_cast<double>(update_rate_hz) / s.policy_rate_hz;
  cycles_per_action_ = static_cast<int>(std::lround(ratio));
  if (cycles_per_action_ < 1 || std::abs(ratio - cycles_per_action_) > 1e-6) {
    *error = "the update rate (" + std::to_string(update_rate_hz) +
             " Hz) must be a whole multiple of the policy rate";
    return false;
  }
  if (s.policy_data != nullptr
          ? !policy_.load(s.policy_data, s.policy_size, "policy image", error)
          : !policy_.load(s.policy_file, error)) {
    return false;
  }
  if (s.quantization.active() && !policy_.quantize(s.quantization, error)) {
    return false;
  }
  frame_size_ = kFrameWithoutCommand + s.command_size + s.jump_size + s.profile_size;
  if (policy_.input_size() != static_cast<std::size_t>(frame_size_ * s.history) ||
      policy_.output_size() != 6U) {
    *error = "the policy takes " + std::to_string(policy_.input_size()) + " inputs and " +
             std::to_string(policy_.output_size()) + " outputs; the settings describe " +
             std::to_string(frame_size_ * s.history) + " and 6";
    return false;
  }
  settings_ = s;
  policy_dt_s_ = cycles_per_action_ / static_cast<double>(update_rate_hz);
  const double c = std::cos(-s.imu_offset_rad);
  const double n = std::sin(-s.imu_offset_rad);
  body_from_imu_ << 1.0, 0.0, 0.0, 0.0, c, -n, 0.0, n, c;
  frames_ = Eigen::VectorXf::Zero(frame_size_ * ((s.history - 1) * s.history_stride + 1));
  observation_ = Eigen::VectorXf::Zero(frame_size_ * s.history);
  frame_ = Eigen::VectorXf::Zero(frame_size_);
  return true;
}

void RlPolicyCore::fill_history() {
  for (Eigen::Index k = 0; k < frames_.size() / frame_size_; ++k) {
    frames_.segment(k * frame_size_, frame_size_) = frame_;
  }
  for (int k = 0; k < settings_.history; ++k) {
    observation_.segment(k * frame_size_, frame_size_) = frame_;
  }
}

void RlPolicyCore::push_frame() {
  for (Eigen::Index k = frames_.size() - frame_size_ - 1; k >= 0; --k) {
    frames_[k + frame_size_] = frames_[k];
  }
  frames_.head(frame_size_) = frame_;
  const int stride = frame_size_ * settings_.history_stride;
  for (int k = 0; k < settings_.history; ++k) {
    observation_.segment(k * frame_size_, frame_size_) = frames_.segment(k * stride, frame_size_);
  }
}

Eigen::Matrix3d RlPolicyCore::body_rotation(const RlPolicyState &state) const {
  const Eigen::Quaterniond q(state.orientation[3], state.orientation[0],
                             state.orientation[1], state.orientation[2]);
  return q.normalized().toRotationMatrix() * body_from_imu_;
}

std::array<double, 2> RlPolicyCore::leg_heights(const RlPolicyState &state) const {
  std::array<double, 2> heights{};
  for (std::size_t side = 0; side < 2; ++side) {
    const auto axle = forward_kinematics(state.position[kLegs[2 * side]],
                                         state.position[kLegs[2 * side + 1]],
                                         settings_.leg_geometry);
    heights[side] = axle ? axle->y : 0.5 * (settings_.height_min_m + settings_.height_max_m);
  }
  return heights;
}

void RlPolicyCore::build_frame(const RlPolicyState &state,
                               Eigen::Ref<Eigen::VectorXf> frame) const {
  const auto &s = settings_;
  const Eigen::Matrix3d r = body_rotation(state);
  const Eigen::Vector3d gravity = r.transpose() * Eigen::Vector3d(0.0, 0.0, -1.0);
  int k = 0;
  for (int i = 0; i < 3; ++i) {
    frame[k++] = static_cast<float>(gravity[i]);
  }
  for (int i = 0; i < 3; ++i) {
    frame[k++] = static_cast<float>(state.angular_velocity[i] * s.gyro_scale);
  }
  for (const auto j : kLegs) {
    frame[k++] = static_cast<float>(state.position[j] - s.stand_q[j]);
  }
  for (const auto j : kLegs) {
    frame[k++] = static_cast<float>(state.velocity[j] * s.leg_velocity_scale);
  }
  for (const auto j : kWheels) {
    frame[k++] = static_cast<float>(state.velocity[j] * s.wheel_velocity_scale);
  }
  for (const float a : last_action_) {
    frame[k++] = a;
  }
  frame[k++] = static_cast<float>(reference_[0] / s.forward_m_s);
  frame[k++] = static_cast<float>(reference_[1] / s.yaw_rad_s);
  frame[k++] = static_cast<float>((reference_[2] - 0.5 * (s.height_min_m + s.height_max_m)) /
                                  (0.5 * (s.height_max_m - s.height_min_m)));
  if (s.command_size == 4) {
    frame[k++] = static_cast<float>(reference_[3] / s.roll_rad);
  }
  if (s.jump_size == 2) {
    const bool active = jump_timer_s_ > 0.0;
    frame[k++] = active ? static_cast<float>(jump_height_m_ / s.jump_height_max_m) : 0.0F;
    frame[k++] = active ? static_cast<float>(jump_timer_s_ / s.jump_window_s) : 0.0F;
  }
  if (s.profile_size > 0) {
    // Heights clipped and scaled, zero where unknown; then the known flags.
    // A stale or missing profile is all unknown: the policy then drives blind.
    const int n = kProfileSize / 2;
    const bool fresh = state.profile_age_s <= s.profile_timeout_s;
    for (int i = 0; i < n; ++i) {
      const float height = state.profile[static_cast<std::size_t>(i)];
      const bool known =
          fresh && state.profile[static_cast<std::size_t>(n + i)] > 0.5F && std::isfinite(height);
      const double clipped =
          std::min(std::max(static_cast<double>(height), s.profile_clip_min_m), s.profile_clip_max_m);
      frame[k + i] = known ? static_cast<float>(clipped * s.profile_height_scale) : 0.0F;
      frame[k + n + i] = known ? 1.0F : 0.0F;
    }
    k += kProfileSize;
  }
}

double RlPolicyCore::feasible_roll(const double roll, const double height) const {
  const double room = std::max(std::min(height - settings_.leg_height_min_m,
                                        settings_.leg_height_max_m - height),
                               0.0);
  const double limit = std::atan(2.0 * room / settings_.track_width_m);
  return std::clamp(roll, -limit, limit);
}

void RlPolicyCore::shape(const RlPolicyCommand &command) {
  const auto &s = settings_;
  const double dt = policy_dt_s_;
  height_command_m_ = std::clamp(
      height_command_m_ + std::clamp(command.height_rate_m_s, -s.height_rate_m_s, s.height_rate_m_s) * dt,
      s.height_min_m, s.height_max_m);
  const double forward = std::clamp(command.forward_m_s, -s.forward_m_s, s.forward_m_s);
  const double yaw = std::clamp(command.yaw_rate_rad_s, -s.yaw_rad_s, s.yaw_rad_s);
  auto &ref = reference_;
  const double step = s.forward_accel_m_s2 * dt;
  ref[0] += std::clamp(forward - ref[0], -step, step);
  ref[1] += (yaw - ref[1]) * (1.0 - std::exp(-dt / s.yaw_time_constant_s));
  const double height_step = s.height_rate_m_s * dt;
  ref[2] += std::clamp(height_command_m_ - ref[2], -height_step, height_step);
  if (s.command_size == 4) {
    const double target = feasible_roll(std::clamp(command.roll_rad, -s.roll_rad, s.roll_rad), ref[2]);
    const double roll_step = s.roll_rate_rad_s * dt;
    ref[3] += std::clamp(target - ref[3], -roll_step, roll_step);
  } else {
    ref[3] = 0.0;
  }
}

RlPolicyFrame RlPolicyCore::frames_from_action(const std::array<float, 6> &action) const {
  const auto &s = settings_;
  RlPolicyFrame f;
  for (const auto j : kLegs) {
    f.position[j] = std::clamp(s.stand_q[j] + s.leg_scale_rad * action[j], s.joint_min_rad,
                               s.joint_max_rad);
    f.kp[j] = s.leg_kp_nm_rad;
    f.kd[j] = s.leg_kd_nm_s_rad;
  }
  for (const auto j : kWheels) {
    if (s.wheel_velocity_mode) {
      f.velocity[j] = s.wheel_scale_rad_s * action[j];
      f.kd[j] = s.wheel_kd_nm_s_rad;
    } else {
      f.effort[j] = s.wheel_scale_nm * action[j];
    }
  }
  return f;
}

void RlPolicyCore::reset(const RlPolicyState &state) {
  imu_stale_s_ = 0.0;
  oscillation_tripped_ = false;
  stand_elapsed_s_ = 0.0;
  still_s_ = 0.0;
  stand_start_ = state.position;
  last_action_.fill(0.0F);
  bool near_stand = true;
  for (const auto j : kLegs) {
    near_stand = near_stand &&
                 std::abs(state.position[j] - settings_.stand_q[j]) <= settings_.stand_tolerance_rad;
  }
  phase_ = RlPhase::kStand;
  if (near_stand) {
    stand_elapsed_s_ = settings_.stand_s;
  }
}

void RlPolicyCore::engage(const RlPolicyState &state) {
  const auto heights = leg_heights(state);
  const double height = std::clamp(0.5 * (heights[0] + heights[1]), settings_.height_min_m,
                                   settings_.height_max_m);
  reference_ = {0.0, 0.0, height, 0.0};
  jump_timer_s_ = -10.0;
  jump_height_m_ = 0.0;
  jump_request_m_ = 0.0;
  height_command_m_ = std::clamp(settings_.initial_height_m, settings_.height_min_m,
                                 settings_.height_max_m);
  last_action_.fill(0.0F);
  applied_action_.fill(0.0F);
  applied_differential_ = 0.0F;
  build_frame(state, frame_);
  fill_history();
  reset_oscillation(state);
  oscillation_tripped_ = false;
  armed_ = !settings_.start_lying;
  armed_s_ = 0.0;
  cycle_ = 0;
  phase_ = RlPhase::kPolicy;
}

void RlPolicyCore::reset_oscillation(const RlPolicyState &state) {
  // The first high-pass starts at the measured velocity, so arming while a
  // joint moves is not a step into the band.
  oscillation_high_pass_[0] = state.velocity;
  oscillation_high_pass_[1].fill(0.0);
  for (auto &stage : oscillation_low_pass_) {
    stage.fill(0.0);
  }
  oscillation_mean_square_.fill(0.0);
  oscillation_over_s_ = 0.0;
}

std::array<double, 2> RlPolicyCore::watch_oscillation(const RlPolicyState &state,
                                                      const double period_s) {
  constexpr double kLowHz = 5.0;
  constexpr double kHighHz = 15.0;
  const double a_low = 1.0 - std::exp(-2.0 * M_PI * kLowHz * period_s);
  const double a_high = 1.0 - std::exp(-2.0 * M_PI * kHighHz * period_s);
  const double a_mean = 1.0 - std::exp(-period_s / settings_.oscillation_window_s);
  std::array<double, 2> rms{};
  for (std::size_t j = 0; j < 6; ++j) {
    double x = state.velocity[j];
    for (auto &stage : oscillation_high_pass_) {
      stage[j] += a_low * (x - stage[j]);
      x -= stage[j];
    }
    for (auto &stage : oscillation_low_pass_) {
      stage[j] += a_high * (x - stage[j]);
      x = stage[j];
    }
    oscillation_mean_square_[j] += a_mean * (x * x - oscillation_mean_square_[j]);
    const bool wheel = j == kWheels[0] || j == kWheels[1];
    rms[wheel ? 1 : 0] = std::max(rms[wheel ? 1 : 0], std::sqrt(oscillation_mean_square_[j]));
  }
  return rms;
}

bool RlPolicyCore::hand_over(const RlPolicyState &state) {
  if (!imu_fresh(state) || !finite(state)) {
    return false;
  }
  const Eigen::Matrix3d r = body_rotation(state);
  if (std::acos(std::clamp(r(2, 2), -1.0, 1.0)) > settings_.hand_over_tilt_rad) {
    return false;
  }
  engage(state);
  // The previous balancer's references are close to the measured joint
  // state, so that is the last action the history starts from.
  for (const auto j : kLegs) {
    last_action_[j] =
        static_cast<float>((state.position[j] - settings_.stand_q[j]) / settings_.leg_scale_rad);
  }
  for (const auto j : kWheels) {
    last_action_[j] = settings_.wheel_velocity_mode
                          ? static_cast<float>(state.velocity[j] / settings_.wheel_scale_rad_s)
                          : 0.0F;
  }
  build_frame(state, frame_);
  fill_history();
  applied_action_ = last_action_;
  applied_differential_ = 0.5F * (applied_action_[kWheels[0]] - applied_action_[kWheels[1]]);
  policy_frame_ = frames_from_action(applied_action_);
  return true;
}

RlPolicyOutput RlPolicyCore::update(const RlPolicyState &state, const RlPolicyCommand &raw,
                                    const double period_s) {
  const auto &s = settings_;
  RlPolicyOutput out;
  RlPolicyCommand command = raw;
  if (!(command.age_s <= s.command_timeout_s)) {
    command = RlPolicyCommand{};
    out.status |= RL_COMMAND_TIMEOUT;
  }
  const bool fresh = imu_fresh(state);
  imu_stale_s_ = fresh ? 0.0 : imu_stale_s_ + period_s;
  if (!fresh) {
    out.status |= RL_IMU_STALE;
  }
  if (fresh) {
    const Eigen::Matrix3d r = body_rotation(state);
    out.tilt_rad = std::acos(std::clamp(r(2, 2), -1.0, 1.0));
    out.pitch_rad = std::atan2(-r(2, 0), r(2, 2));
    out.roll_rad = std::atan2(r(2, 1), r(2, 2));
    out.rate_rad_s = std::hypot(state.angular_velocity[0], state.angular_velocity[1],
                                state.angular_velocity[2]);
    // Before engaging the body is held, or still settling from a reset; the
    // stand phase only waits for it to be upright. A stand-up policy arms
    // the cut-off once it has got the body upright.
    if (phase_ == RlPhase::kPolicy && !armed_ && out.tilt_rad < s.upright_tilt_rad) {
      armed_ = true;
      armed_s_ = 0.0;
    }
    if (phase_ == RlPhase::kPolicy && armed_ && out.tilt_rad > s.fall_angle_rad) {
      phase_ = RlPhase::kFallen;
    }
  }
  if (imu_stale_s_ > s.imu_timeout_s || !finite(state)) {
    phase_ = RlPhase::kFallen;
  }
  out.leg_height_m = leg_heights(state);
  const bool watching = armed_ && armed_s_ >= s.oscillation_arm_delay_s - 1e-9;
  if (phase_ == RlPhase::kPolicy && !watching) {
    out.status |= RL_DISARMED;
  }
  if (phase_ == RlPhase::kPolicy && armed_) {
    if (!watching && armed_s_ + period_s >= s.oscillation_arm_delay_s - 1e-9) {
      reset_oscillation(state);  // the watchdog starts on the next cycle
    }
    armed_s_ += period_s;
  }
  if (phase_ == RlPhase::kPolicy && watching) {
    out.oscillation_rad_s = watch_oscillation(state, period_s);
    const auto &osc = out.oscillation_rad_s;
    if ((s.oscillation_leg_rad_s > 0.0 && osc[0] > s.oscillation_leg_rad_s) ||
        (s.oscillation_wheel_rad_s > 0.0 && osc[1] > s.oscillation_wheel_rad_s)) {
      oscillation_over_s_ += period_s;
      if (oscillation_over_s_ > s.oscillation_hold_s) {
        oscillation_tripped_ = true;
        phase_ = RlPhase::kFallen;
      }
    } else {
      oscillation_over_s_ = 0.0;
    }
  }

  if (phase_ == RlPhase::kFallen) {
    // Latched until re-activation: limp with damping, as the WBC on a fall.
    out.frame = RlPolicyFrame{};
    out.frame.kd.fill(s.fallen_kd_nm_s_rad);
    out.phase = phase_;
    out.status |= RL_FALLEN | (oscillation_tripped_ ? RL_OSCILLATION : 0U);
    out.reference = reference_;
    return out;
  }

  if (phase_ == RlPhase::kStand && s.start_lying) {
    // Limp where it lies, as the policy's training episodes start.
    policy_frame_ = RlPolicyFrame{};
    policy_frame_.kd.fill(s.fallen_kd_nm_s_rad);
    bool joints_still = true;
    for (const double v : state.velocity) {
      joints_still = joints_still && std::abs(v) <= s.engage_joint_velocity_rad_s;
    }
    const bool still = fresh && joints_still && out.rate_rad_s <= s.engage_rate_rad_s;
    still_s_ = still ? still_s_ + period_s : 0.0;
    if (still && still_s_ >= s.engage_hold_s - 1e-9) {
      engage(state);
    } else {
      out.status |= RL_WAITING_STILL;
    }
  } else if (phase_ == RlPhase::kStand) {
    bool near_stand = true;
    for (const auto j : kLegs) {
      near_stand = near_stand && std::abs(state.position[j] - s.stand_q[j]) <= s.stand_tolerance_rad;
    }
    // Legs already at the stand pose hold it: the start pose may be a stale
    // sample from before a sim reset, and interpolating from it collapses them.
    stand_elapsed_s_ = near_stand ? s.stand_s : std::min(stand_elapsed_s_ + period_s, s.stand_s);
    const double alpha = stand_elapsed_s_ / s.stand_s;
    RlPolicyFrame f;
    for (const auto j : kLegs) {
      f.position[j] = stand_start_[j] + alpha * (s.stand_q[j] - stand_start_[j]);
      f.kp[j] = s.leg_kp_nm_rad;
      f.kd[j] = s.leg_kd_nm_s_rad;
    }
    for (const auto j : kWheels) {
      f.kd[j] = s.wheel_kd_nm_s_rad;
    }
    policy_frame_ = f;
    if (alpha >= 1.0) {
      bool joints_still = true;
      for (const double v : state.velocity) {
        joints_still = joints_still && std::abs(v) <= s.engage_joint_velocity_rad_s;
      }
      const bool still = fresh && joints_still && out.tilt_rad <= s.engage_tilt_rad &&
                         out.rate_rad_s <= s.engage_rate_rad_s;
      still_s_ = still ? still_s_ + period_s : 0.0;
      if (still && still_s_ >= s.engage_hold_s - 1e-9) {
        engage(state);
      } else {
        out.status |= RL_WAITING_UPRIGHT;
      }
    } else {
      still_s_ = 0.0;
    }
  }

  if (phase_ == RlPhase::kPolicy && fresh && cycle_ % cycles_per_action_ == 0) {
    shape(command);
    if (s.jump_size == 2) {
      // As sandro_rl's evaluator: a rising edge of the request opens a window
      // unless one is running.
      jump_timer_s_ -= 1.0 / s.policy_rate_hz;
      if (command.jump_m > 0.0 && !(jump_request_m_ > 0.0) && jump_timer_s_ <= 0.0 &&
          std::isfinite(command.jump_m)) {
        jump_timer_s_ = s.jump_window_s;
        jump_height_m_ = std::clamp(command.jump_m, s.jump_height_min_m, s.jump_height_max_m);
      }
      jump_request_m_ = command.jump_m;
    }
    build_frame(state, frame_);
    push_frame();
    const auto start = std::chrono::steady_clock::now();
    const Eigen::VectorXf &action = policy_.run(observation_);
    out.inference_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    out.inferred = true;
    if (!action.allFinite()) {
      phase_ = RlPhase::kFallen;
      out.status |= RL_NON_FINITE_ACTION | RL_FALLEN;
      out.frame = RlPolicyFrame{};
      out.frame.kd.fill(s.fallen_kd_nm_s_rad);
      out.phase = phase_;
      return out;
    }
    for (std::size_t j = 0; j < 6; ++j) {
      last_action_[j] = action[static_cast<Eigen::Index>(j)];
    }
    const float blend =
        s.wheel_filter_hz > 0.0
            ? static_cast<float>(1.0 - std::exp(-2.0 * M_PI * s.wheel_filter_hz * policy_dt_s_))
            : 1.0F;
    for (const auto j : kLegs) {
      applied_action_[j] = last_action_[j];
    }
    for (const auto j : kWheels) {
      applied_action_[j] += blend * (last_action_[j] - applied_action_[j]);
    }
    if (s.wheel_differential_filter_hz > 0.0) {
      const auto right = kWheels[0], left = kWheels[1];
      const float common = 0.5F * (applied_action_[right] + applied_action_[left]);
      const float opposed = 0.5F * (applied_action_[right] - applied_action_[left]);
      applied_differential_ += static_cast<float>(
          1.0 - std::exp(-2.0 * M_PI * s.wheel_differential_filter_hz * policy_dt_s_)) *
          (opposed - applied_differential_);
      applied_action_[right] = common + applied_differential_;
      applied_action_[left] = common - applied_differential_;
    }
    policy_frame_ = frames_from_action(applied_action_);
  }
  if (phase_ == RlPhase::kPolicy) {
    ++cycle_;
  }

  // Not bounded to the torque the policy trained with: that clip acted on the
  // live joint state inside the drive, and pulling the references toward the
  // delayed measured state instead weakens a saturated wheel enough to fall.
  // The drive's own torque limit is the ceiling.
  out.frame = policy_frame_;
  out.phase = phase_;
  out.reference = reference_;
  out.action = last_action_;
  return out;
}

} // namespace sandro_controllers
