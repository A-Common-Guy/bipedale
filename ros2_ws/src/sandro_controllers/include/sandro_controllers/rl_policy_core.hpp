#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "sandro_controllers/kinematics.hpp"

namespace sandro_controllers {

// y = W x + b for W (rows x columns) stored column-major: every output is its
// bias plus the products in column order, with W read once from front to
// back. Written for a microcontroller (see the definition); MlpPolicy uses it,
// and an exponential evaluated only for the negative ELU inputs, when built
// with SANDRO_CONTROLLERS_COLUMN_KERNEL. Eigen takes the sums in another
// order, so the actions agree to rounding, not bit for bit. x and y must not
// overlap.
void affine_by_columns(const float *weight, const float *bias, const float *x, float *y,
                       std::size_t rows, std::size_t columns);

// Emulation of the integer inference a microcontroller would run, to try on
// the robot what sandro_rl/scripts/quantization_study.py measures in
// simulation. The arithmetic stays float; the values are put on the grids.
struct MlpQuantization {
  // Weights rounded to this many bits (2 to 16), symmetric about zero; 0: as
  // exported.
  int weight_bits{0};
  // One scale per output row instead of one per layer.
  bool per_row{false};
  // Every layer's input rounded to this many bits (2 to 16) over its range
  // below, saturating outside it; 0: float.
  int activation_bits{0};
  // {low, high} of each layer's input in order (the normalised observation,
  // then each hidden layer's output), as seen in a calibration run.
  std::vector<double> activation_ranges;

  bool active() const { return weight_bits != 0 || activation_bits != 0; }
};

// The actor exported by sandro_rl/sandro_rl/export_ros.py: observation
// normaliser, dense layers with one hidden activation, action clip. Loading
// allocates; run() does not.
class MlpPolicy {
public:
  MlpPolicy() = default;
  // The layers are views into the loaded image: movable, not copyable.
  MlpPolicy(const MlpPolicy &) = delete;
  MlpPolicy &operator=(const MlpPolicy &) = delete;
  MlpPolicy(MlpPolicy &&) = default;
  MlpPolicy &operator=(MlpPolicy &&) = default;
  bool load(const std::string &path, std::string *error);
  // The same file as an image in memory, used in place: the weights are read
  // where they lie (a microcontroller's flash), so `data` must be aligned for
  // float and outlive the policy. `name` is for the error text.
  bool load(const std::uint8_t *data, std::size_t size, const std::string &name,
            std::string *error);
  // Puts the loaded policy on the grids of `quantization`; false, with the
  // policy as loaded, when it does not fit the policy. Load again to undo.
  bool quantize(const MlpQuantization &quantization, std::string *error);
  std::size_t input_size() const { return static_cast<std::size_t>(mean_.size()); }
  std::size_t output_size() const {
    return weights_.empty() ? 0U : static_cast<std::size_t>(weights_.back().rows());
  }
  const Eigen::VectorXf &run(const Eigen::VectorXf &observation);

private:
  std::uint32_t activation_{};
  float observation_clip_{};
  float action_clip_{};
  Eigen::VectorXf mean_;
  Eigen::VectorXf inverse_std_;
  // The file's contents when loaded from a path; empty for an image in memory.
  std::vector<float> storage_;
  // Views into the image. Each weight as (out x in), so a layer is y = W x + b.
  // The rounded weights after quantize(); the views then point here.
  std::vector<float> quantized_;
  int activation_levels_{0};  // 2^bits - 1, or 0 for float layer inputs
  std::vector<float> activation_ranges_;
  std::vector<Eigen::Map<const Eigen::MatrixXf>> weights_;
  std::vector<Eigen::Map<const Eigen::VectorXf>> biases_;
  std::vector<Eigen::VectorXf> activations_;
};

// Everything the controller needs from a policy's policy.json, as ROS
// parameters (sandro_bringup/config/rl_policies.yaml). Joint arrays are in
// right-inner, right-outer, right-wheel, left-inner, left-outer, left-wheel
// order, the training's JOINTS.
struct RlPolicySettings {
  std::string policy_file;
  // When set, the policy is this image in memory instead of policy_file
  // (MlpPolicy::load: aligned for float, alive as long as the core).
  const std::uint8_t *policy_data{nullptr};
  std::size_t policy_size{0};
  // A test of quantised inference (MlpQuantization); off by default.
  MlpQuantization quantization{};
  double policy_rate_hz{100.0};
  int history{4};
  int history_stride{1};  // policy steps between the stacked frames
  int command_size{3};
  // Hop requests (policies trained with jump events, sandro_rl jump.yaml):
  // 0, or 2 for the two inputs [target / jump_height_max_m, time left /
  // jump_window_s] after the command, zero outside a window. A window opens
  // on the rising edge of RlPolicyCommand::jump_m.
  int jump_size{0};
  double jump_height_min_m{0.02};
  double jump_height_max_m{0.08};
  double jump_window_s{0.8};
  // Terrain profile of sandro_perception (/terrain_profile) appended to the
  // frame: 0 for a blind policy, kProfileSize for one trained on it
  // (sandro_rl interface.profile_observation).
  int profile_size{0};
  double profile_height_scale{10.0};
  double profile_clip_min_m{-0.15};
  double profile_clip_max_m{0.25};
  double profile_timeout_s{0.5};  // older than this, the profile reads unknown
  double gyro_scale{0.25};
  double leg_velocity_scale{0.1};
  double wheel_velocity_scale{0.05};
  double imu_offset_rad{0.0};

  double forward_m_s{0.5};
  double yaw_rad_s{1.5};
  double height_min_m{0.14};
  double height_max_m{0.185};
  double roll_rad{0.0};
  double initial_height_m{0.17};

  double forward_accel_m_s2{1.0};
  double yaw_time_constant_s{0.15};
  double height_rate_m_s{0.05};
  double roll_rate_rad_s{0.5};
  double leg_height_min_m{0.14};
  double leg_height_max_m{0.185};
  double track_width_m{0.304};

  double leg_scale_rad{0.5};
  double leg_kp_nm_rad{12.0};
  double leg_kd_nm_s_rad{0.5};
  double joint_min_rad{-2.0943951024};
  double joint_max_rad{2.0943951024};
  bool wheel_velocity_mode{true};
  double wheel_scale_rad_s{20.0};
  double wheel_kd_nm_s_rad{0.4};
  double wheel_scale_nm{3.0};
  // First-order low-pass on the wheel commands sent to the drives, Hz; 0 off.
  // The observation keeps the policy's own action, as in training.
  double wheel_filter_hz{0.0};
  // First-order low-pass on the opposed half of the two wheel commands, Hz;
  // 0 off. The common half (balance) passes unfiltered; the opposed half
  // drives the body's yaw, which rings at about 9 Hz on the drive trains'
  // compliance and backlash (DESIGN.md, the 8-10 Hz yaw mode).
  double wheel_differential_filter_hz{0.0};
  std::array<double, 6> stand_q{};

  LegGeometry leg_geometry{};

  // Once engaged, a tilt beyond this latches the drives limp.
  double fall_angle_rad{1.0};
  double imu_timeout_s{0.15};
  double command_timeout_s{0.3};
  // Before the policy takes over, legs farther than stand_tolerance_rad from
  // stand_q are moved there over stand_s, since the policy only ever started
  // near that pose. It then engages once the body has been within
  // engage_tilt_rad, turning slower than engage_rate_rad_s and every joint
  // slower than engage_joint_velocity_rad_s for engage_hold_s: the first
  // frame fills the whole observation history. Training episodes start
  // within 0.05 rad of the stand pose and nearly still; the old flat_level
  // engaged at 0.12 rad with the legs still moving at 0.9 rad/s and kicked
  // straight into its 7.5 Hz ringing (recordings/rl_flat_vibration_2026-10-21).
  double stand_s{1.5};
  double stand_tolerance_rad{0.15};
  double engage_tilt_rad{0.08};
  double engage_rate_rad_s{1.0};
  double engage_joint_velocity_rad_s{0.3};
  double engage_hold_s{0.2};
  // A hand-over from another balancer engages up to this tilt: that robot is
  // already balancing, possibly leaning into an acceleration, and refusing
  // leaves it unbalanced.
  double hand_over_tilt_rad{0.15};
  double fallen_kd_nm_s_rad{0.5};
  // Oscillation watchdog, while the policy runs: per joint, the joint
  // velocity band-passed to 5-15 Hz (two first-order high-passes and two
  // low-passes), RMS over oscillation_window_s. Beyond the leg or the wheel
  // limit the drives go limp as on a fall. The robot's 7.5 Hz ringing reached
  // 1.8 (legs) and 3-3.9 rad/s (wheels); the deployed policies in simulation
  // stay below 0.61 and 3.3 rad/s, pushes and 80 ms of wheel lag included.
  // 0 disables a limit.
  double oscillation_leg_rad_s{1.0};
  double oscillation_wheel_rad_s{5.0};
  double oscillation_window_s{0.3};
  // The RMS has to stay beyond a limit this long before the drives go limp;
  // 0: at once. A hop is one swing of the legs, not an oscillation, and still
  // reads 2.2-2.4 rad/s in the band, beyond 1.0 for 0.7-0.8 s (agile_step in
  // simulation, 3 to 8 cm requested): a policy that hops needs more than that.
  double oscillation_hold_s{0.0};
  // Stand-up policies, trained from limp rest poses: the drives wait limp
  // (fallen_kd_nm_s_rad) instead of moving to stand_q, the policy engages
  // once every joint and the body have been still for engage_hold_s at any
  // tilt, and the fall cut-off and the watchdog arm only once the body has
  // been within upright_tilt_rad. Getting up swings the legs harder than the
  // watchdog allows a balancing robot.
  bool start_lying{false};
  double upright_tilt_rad{0.25};
  // The watchdog arms this long after the fall cut-off: a stand-up policy's
  // last push and settling swing the legs at up to 1.9 rad/s in the band for
  // about 3 s (0.8 afterwards, driving included).
  double oscillation_arm_delay_s{0.0};
};

// /terrain_profile: 8 floor heights (m) ahead of the right wheel, 8 ahead of
// the left, then a known flag for each.
inline constexpr int kProfileSize = 32;

struct RlPolicyState {
  // The last /terrain_profile and its age; unknown until one arrives.
  std::array<float, kProfileSize> profile{};
  double profile_age_s{1e9};
  std::array<double, 6> position{};
  std::array<double, 6> velocity{};
  // ROS order x, y, z, w; non-finite when the IMU is stale.
  std::array<double, 4> orientation{0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> angular_velocity{};
};

// /cmd_vel: linear.x, angular.z, linear.z (height rate), angular.x (body roll
// target, rad; used by policies trained with a roll command).
struct RlPolicyCommand {
  double forward_m_s{};
  double yaw_rate_rad_s{};
  double height_rate_m_s{};
  double roll_rad{};
  double age_s{};
  // linear.y: the wheel clearance of a requested hop, m; 0 for none. Its
  // rising edge starts a hop (policies with jump_size 2).
  double jump_m{};
};

// One MIT frame per joint: the drive applies
// kp (position - q) + kd (velocity - v) + effort.
struct RlPolicyFrame {
  std::array<double, 6> effort{};
  std::array<double, 6> position{};
  std::array<double, 6> velocity{};
  std::array<double, 6> kp{};
  std::array<double, 6> kd{};
};

enum class RlPhase : std::uint8_t { kStand = 0, kPolicy = 1, kFallen = 2 };

enum RlStatus : std::uint32_t {
  RL_OK = 0U,
  RL_IMU_STALE = 1U << 0,
  RL_FALLEN = 1U << 1,
  RL_COMMAND_TIMEOUT = 1U << 2,
  RL_WAITING_UPRIGHT = 1U << 4,
  RL_NON_FINITE_ACTION = 1U << 5,
  RL_OSCILLATION = 1U << 6,
  RL_WAITING_STILL = 1U << 7,  // start_lying: limp, waiting for the robot to rest
  RL_DISARMED = 1U << 8,       // oscillation watchdog not armed yet (start_lying: nor the fall cut-off before upright)
};

struct RlPolicyOutput {
  RlPolicyFrame frame;
  RlPhase phase{RlPhase::kStand};
  std::uint32_t status{RL_OK};
  double tilt_rad{};
  double pitch_rad{};
  double roll_rad{};
  double rate_rad_s{};
  std::array<double, 4> reference{};  // forward, yaw rate, height, roll
  std::array<double, 2> leg_height_m{};
  std::array<float, 6> action{};
  // The oscillation watchdog's 5-15 Hz velocity RMS, largest leg and wheel.
  std::array<double, 2> oscillation_rad_s{};
  double inference_s{};
  bool inferred{false};
};

class RlPolicyCore {
public:
  // Loads the policy and sizes every buffer; checks it against the settings.
  bool configure(const RlPolicySettings &settings, int update_rate_hz,
                 std::string *error);
  void reset(const RlPolicyState &state);
  // Takes over from another balancer holding the robot upright: engages at
  // once from the measured pose, without the stand phase. False (and the
  // stand phase stays) unless the IMU is valid and the body within
  // hand_over_tilt_rad.
  bool hand_over(const RlPolicyState &state);
  RlPolicyOutput update(const RlPolicyState &state,
                        const RlPolicyCommand &command, double period_s);

  // The yaw filter (action.wheel_differential_filter_hz) may change while the
  // policy runs: the panel's toggle. Called from the update thread. Switching
  // it on starts from the opposed command being applied, so nothing steps.
  // Values that are not finite, negative or above kDifferentialFilterMaxHz
  // are ignored.
  static constexpr double kDifferentialFilterMaxHz = 50.0;
  void set_wheel_differential_filter_hz(double hz);
  double wheel_differential_filter_hz() const { return settings_.wheel_differential_filter_hz; }

  int frame_size() const { return frame_size_; }
  RlPhase phase() const { return phase_; }
  // The observation frame of one cycle, exposed for tests.
  void build_frame(const RlPolicyState &state, Eigen::Ref<Eigen::VectorXf> frame) const;
  RlPolicyFrame frames_from_action(const std::array<float, 6> &action) const;
  void shape(const RlPolicyCommand &command);
  const std::array<double, 4> &reference() const { return reference_; }
  // The policy input of the last inference (history frames, newest first).
  const Eigen::VectorXf &observation() const { return observation_; }
  std::array<double, 2> leg_heights(const RlPolicyState &state) const;

private:
  // Fills the whole history with frame_.
  void fill_history();
  // Pushes frame_ as the newest frame and gathers the strided observation.
  void push_frame();
  Eigen::Matrix3d body_rotation(const RlPolicyState &state) const;
  void engage(const RlPolicyState &state);
  double feasible_roll(double roll, double height) const;
  // Advances the watchdog filters; the largest leg and wheel band RMS.
  std::array<double, 2> watch_oscillation(const RlPolicyState &state, double period_s);
  void reset_oscillation(const RlPolicyState &state);

  RlPolicySettings settings_{};
  MlpPolicy policy_;
  int frame_size_{};
  int cycles_per_action_{3};
  double policy_dt_s_{0.01};
  Eigen::Matrix3d body_from_imu_{Eigen::Matrix3d::Identity()};

  RlPhase phase_{RlPhase::kStand};
  double stand_elapsed_s_{};
  double still_s_{};
  std::array<double, 6> stand_start_{};
  double imu_stale_s_{};
  long cycle_{};
  std::array<double, 4> reference_{};
  double height_command_m_{};
  std::array<float, 6> last_action_{};
  // The hop window: time left, its target and the last request (for the edge).
  double jump_timer_s_{-10.0};
  double jump_height_m_{};
  double jump_request_m_{};
  std::array<float, 6> applied_action_{};
  float applied_differential_{};  // the filtered opposed half of the wheel actions
  std::array<std::array<double, 6>, 2> oscillation_high_pass_{};  // the high-passes' low-pass states
  std::array<std::array<double, 6>, 2> oscillation_low_pass_{};
  std::array<double, 6> oscillation_mean_square_{};
  bool oscillation_tripped_{false};
  double oscillation_over_s_{0.0};  // how long the RMS has been beyond a limit
  bool armed_{true};  // fall cut-off active
  double armed_s_{};  // time since the fall cut-off armed
  Eigen::VectorXf frames_;  // the last (history - 1) * history_stride + 1 frames, newest first
  Eigen::VectorXf observation_;
  Eigen::VectorXf frame_;
  RlPolicyFrame policy_frame_{};
};

} // namespace sandro_controllers
