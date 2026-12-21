#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "sandro_controllers/rl_policy_core.hpp"

namespace sc = sandro_controllers;

namespace {

const std::string kSource = SANDRO_CONTROLLERS_SOURCE_DIR;

sc::RlPolicySettings flat_settings() {
  sc::RlPolicySettings s;
  s.policy_file = kSource + "/policies/flat_level.bin";
  s.stand_q = {0.41133484, 0.21714621, 0.0, 0.21523191, 0.41288111, 0.0};
  return s;
}

sc::RlPolicySettings agile_settings() {
  sc::RlPolicySettings s = flat_settings();
  s.policy_file = kSource + "/policies/agile_terrain.bin";
  s.command_size = 4;
  s.forward_m_s = 1.0;
  s.yaw_rad_s = 3.0;
  s.height_min_m = 0.09;
  s.height_max_m = 0.19;
  s.roll_rad = 0.3;
  s.forward_accel_m_s2 = 2.0;
  s.height_rate_m_s = 0.15;
  s.roll_rate_rad_s = 0.6;
  s.leg_height_min_m = 0.07;
  s.leg_height_max_m = 0.195;
  s.wheel_scale_rad_s = 25.0;
  return s;
}

// agile_perceptive: agile_terrain's settings and the terrain profile.
sc::RlPolicySettings perceptive_settings() {
  sc::RlPolicySettings s = agile_settings();
  s.policy_file = kSource + "/policies/agile_perceptive.bin";
  s.profile_size = sc::kProfileSize;
  return s;
}

// agile_step: the same with the hop input (/cmd_vel linear.y).
sc::RlPolicySettings step_settings() {
  sc::RlPolicySettings s = perceptive_settings();
  s.policy_file = kSource + "/policies/agile_step.bin";
  s.jump_size = 2;
  s.jump_height_max_m = 0.08;
  s.jump_window_s = 0.8;
  return s;
}

sc::RlPolicyState standing(const sc::RlPolicySettings &s) {
  sc::RlPolicyState state;
  state.position = s.stand_q;
  return state;
}

}  // namespace

// The C++ actor reproduces onnxruntime on the exported policy.onnx.
TEST(RlPolicy, ActorMatchesOnnxReference) {
  for (const std::string name : {"flat_level", "agile_terrain", "stand_up", "stand_up_v2", "stand_up_v4", "flat_level_fast", "flat_level_sysid", "flat_level_fast_sysid", "agile_terrain_v3", "agile_terrain_v5", "agile_terrain_v6", "agile_perceptive", "agile_step", "agile_step_v2", "fun_split", "fun_fast", "fun_one_leg", "fun_one_leg_long", "fun_show", "fun_stride", "fun_bow", "fun_hop_high", "fun_one_leg_v4", "agile_terrain_v7", "agile_terrain_v8", "agile_terrain_v9", "agile_terrain_v9s"}) {
    sc::MlpPolicy policy;
    std::string error;
    ASSERT_TRUE(policy.load(kSource + "/policies/" + name + ".bin", &error)) << error;
    std::ifstream in(kSource + "/test/data/" + name + "_reference.txt");
    ASSERT_TRUE(in) << name;
    std::size_t count{}, inputs{}, outputs{};
    in >> count >> inputs >> outputs;
    ASSERT_EQ(inputs, policy.input_size());
    ASSERT_EQ(outputs, policy.output_size());
    Eigen::VectorXf obs(static_cast<Eigen::Index>(inputs));
    for (std::size_t n = 0; n < count; ++n) {
      for (std::size_t i = 0; i < inputs; ++i) {
        in >> obs[static_cast<Eigen::Index>(i)];
      }
      const Eigen::VectorXf action = policy.run(obs);
      for (std::size_t i = 0; i < outputs; ++i) {
        float expected{};
        in >> expected;
        EXPECT_NEAR(action[static_cast<Eigen::Index>(i)], expected, 1e-4F) << name << " case " << n;
      }
    }
  }
}

// A policy image used in place (the microcontroller's flash) gives the very
// actions of the same file loaded from disk, also through the core's settings.
TEST(RlPolicy, AnImageInMemoryMatchesTheFile) {
  const std::string path = kSource + "/policies/agile_step.bin";
  std::ifstream file(path, std::ios::binary);
  const std::string bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  std::vector<float> image(bytes.size() / sizeof(float) + 1U);
  std::memcpy(image.data(), bytes.data(), bytes.size());
  const auto *data = reinterpret_cast<const std::uint8_t *>(image.data());

  sc::MlpPolicy from_file, in_place;
  std::string error;
  ASSERT_TRUE(from_file.load(path, &error)) << error;
  ASSERT_TRUE(in_place.load(data, bytes.size(), "image", &error)) << error;
  Eigen::VectorXf obs = Eigen::VectorXf::LinSpaced(
      static_cast<Eigen::Index>(from_file.input_size()), -1.0F, 1.0F);
  EXPECT_EQ(from_file.run(obs), in_place.run(obs));

  EXPECT_FALSE(in_place.load(data, bytes.size() - 4U, "image", &error));
  EXPECT_FALSE(in_place.load(data, bytes.size() + 1U, "image", &error));
  EXPECT_FALSE(in_place.load(data + 1, bytes.size() - 1U, "image", &error));
  EXPECT_EQ(in_place.output_size(), 0U);

  sc::RlPolicySettings s = step_settings();
  s.policy_file.clear();
  s.policy_data = data;
  s.policy_size = bytes.size();
  sc::RlPolicyCore core;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  EXPECT_EQ(core.frame_size(), 60);
}

// The microcontroller's product agrees with Eigen's, whatever is left over
// after the columns taken four at a time.
TEST(RlPolicy, AffineByColumnsMatchesEigen) {
  for (const int columns : {1, 3, 4, 7, 100}) {
    const Eigen::MatrixXf w = Eigen::MatrixXf::Random(37, columns);
    const Eigen::VectorXf b = Eigen::VectorXf::Random(37);
    const Eigen::VectorXf x = Eigen::VectorXf::Random(columns);
    Eigen::VectorXf y(37);
    sc::affine_by_columns(w.data(), b.data(), x.data(), y.data(), 37U,
                          static_cast<std::size_t>(columns));
    EXPECT_TRUE(y.isApprox(w * x + b, 1e-5F)) << columns;
  }
}

// Quantised inference (MlpQuantization): fine grids barely move the action,
// coarse ones move it more, and what does not fit the policy is refused.
TEST(RlPolicy, QuantisationMovesTheActionByItsGrid) {
  const std::string path = kSource + "/policies/flat_level.bin";
  sc::MlpPolicy exact;
  std::string error;
  ASSERT_TRUE(exact.load(path, &error)) << error;
  const Eigen::VectorXf obs = Eigen::VectorXf::LinSpaced(100, -1.0F, 1.0F);
  const Eigen::VectorXf reference = exact.run(obs);
  const std::vector<double> ranges{-10.0, 10.0, -1.0, 20.0, -1.0, 20.0, -1.0, 20.0};

  const auto error_of = [&](const sc::MlpQuantization &q) {
    sc::MlpPolicy policy;
    std::string message;
    EXPECT_TRUE(policy.load(path, &message)) << message;
    EXPECT_TRUE(policy.quantize(q, &message)) << message;
    return (policy.run(obs) - reference).cwiseAbs().maxCoeff();
  };
  sc::MlpQuantization q;
  q.weight_bits = 16;
  const float w16 = error_of(q);
  q.weight_bits = 6;
  const float w6 = error_of(q);
  q.per_row = true;
  const float w6_per_row = error_of(q);
  EXPECT_GT(w16, 0.0F);
  EXPECT_LT(w16, 1e-3F);
  EXPECT_GT(w6, 10.0F * w16);
  EXPECT_LT(w6_per_row, 0.3F);

  q = sc::MlpQuantization{};
  q.activation_bits = 16;
  q.activation_ranges = ranges;
  EXPECT_LT(error_of(q), 1e-2F);
  q.activation_bits = 4;
  EXPECT_GT(error_of(q), 1e-3F);

  sc::MlpPolicy policy;
  ASSERT_TRUE(policy.load(path, &error)) << error;
  q.activation_ranges.pop_back();
  EXPECT_FALSE(policy.quantize(q, &error));
  q.activation_ranges = ranges;
  q.activation_ranges[1] = -10.0;  // empty range
  EXPECT_FALSE(policy.quantize(q, &error));
  q = sc::MlpQuantization{};
  q.weight_bits = 1;
  EXPECT_FALSE(policy.quantize(q, &error));
  EXPECT_EQ(policy.run(obs), reference);  // refused: still the exported policy

  sc::RlPolicySettings s = flat_settings();
  s.quantization.weight_bits = 8;
  sc::RlPolicyCore core;
  EXPECT_TRUE(core.configure(s, 300, &error)) << error;
  s.quantization.activation_bits = 8;  // without ranges
  EXPECT_FALSE(core.configure(s, 300, &error));
}

TEST(RlPolicy, RejectsMismatchedSettings) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = flat_settings();
  s.command_size = 4;
  s.roll_rad = 0.3;
  EXPECT_FALSE(core.configure(s, 300, &error));
  EXPECT_FALSE(core.configure(flat_settings(), 250, &error));
  EXPECT_TRUE(core.configure(flat_settings(), 300, &error)) << error;
  EXPECT_TRUE(core.configure(agile_settings(), 300, &error)) << error;
}

TEST(RlPolicy, FrameLayout) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = agile_settings();
  s.imu_offset_rad = 0.1;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  auto state = standing(s);
  // IMU rolled by exactly its mounting offset: the body is level.
  state.orientation = {std::sin(0.05), 0.0, 0.0, std::cos(0.05)};
  state.angular_velocity = {0.4, 0.0, 0.0};
  state.position[0] += 0.1;
  state.velocity[2] = 10.0;
  Eigen::VectorXf frame(core.frame_size());
  core.build_frame(state, frame);
  ASSERT_EQ(frame.size(), 26);
  EXPECT_NEAR(frame[0], 0.0F, 1e-6F);
  EXPECT_NEAR(frame[1], 0.0F, 1e-6F);
  EXPECT_NEAR(frame[2], -1.0F, 1e-6F);
  EXPECT_NEAR(frame[3], 0.1F, 1e-6F);    // gyro * 0.25
  EXPECT_NEAR(frame[6], 0.1F, 1e-6F);    // right inner - stand
  EXPECT_NEAR(frame[14], 0.5F, 1e-6F);   // right wheel * 0.05
}

// build_frame reproduces interface.PolicyInterface.frame on random signals
// (zero last action and command reference, as before the first policy step).
TEST(RlPolicy, FrameMatchesThePythonInterface) {
  for (const std::string name : {"flat_level", "agile_terrain", "agile_perceptive", "agile_step"}) {
    std::ifstream in(kSource + "/test/data/" + name + "_frames.txt");
    ASSERT_TRUE(in) << name;
    auto s = name == "flat_level" ? flat_settings()
                                  : name == "agile_terrain" ? agile_settings()
                                  : name == "agile_perceptive" ? perceptive_settings() : step_settings();
    std::size_t count{};
    in >> count >> s.imu_offset_rad;
    for (auto &q : s.stand_q) {
      in >> q;
    }
    sc::RlPolicyCore core;
    std::string error;
    ASSERT_TRUE(core.configure(s, 300, &error)) << error;
    Eigen::VectorXf frame(core.frame_size());
    for (std::size_t n = 0; n < count; ++n) {
      sc::RlPolicyState state;
      for (auto &v : state.orientation) in >> v;
      for (auto &v : state.angular_velocity) in >> v;
      for (auto &v : state.position) in >> v;
      for (auto &v : state.velocity) in >> v;
      if (s.profile_size > 0) {
        // A /terrain_profile message follows the signals; it arrived just now.
        for (auto &v : state.profile) in >> v;
        state.profile_age_s = 0.0;
      }
      core.build_frame(state, frame);
      for (Eigen::Index i = 0; i < frame.size(); ++i) {
        float expected{};
        in >> expected;
        EXPECT_NEAR(frame[i], expected, 1e-5F) << name << " case " << n << " element " << i;
      }
    }
  }
}

// A profile policy without a fresh profile reads all unknown, and a blind
// policy's frame is unchanged by one.
TEST(RlPolicy, AStaleOrMissingProfileReadsUnknown) {
  const auto s = perceptive_settings();
  sc::RlPolicyCore core;
  std::string error;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  ASSERT_EQ(core.frame_size(), 26 + sc::kProfileSize);
  Eigen::VectorXf frame(core.frame_size());
  sc::RlPolicyState state = standing(s);
  for (int i = 0; i < sc::kProfileSize / 2; ++i) {
    state.profile[static_cast<std::size_t>(i)] = 0.03F;
    state.profile[static_cast<std::size_t>(sc::kProfileSize / 2 + i)] = 1.0F;
  }
  core.build_frame(state, frame);  // never received
  EXPECT_TRUE(frame.tail(sc::kProfileSize).isZero());
  state.profile_age_s = 0.1;
  state.profile[0] = 0.40F;  // above the clip
  state.profile[sc::kProfileSize / 2 + 1] = 0.0F;  // second point unknown
  core.build_frame(state, frame);
  EXPECT_NEAR(frame[26], 2.5F, 1e-6F);
  EXPECT_NEAR(frame[27], 0.0F, 1e-6F);
  EXPECT_NEAR(frame[28], 0.3F, 1e-6F);
  EXPECT_NEAR(frame[26 + 16], 1.0F, 1e-6F);
  EXPECT_NEAR(frame[26 + 17], 0.0F, 1e-6F);
  state.profile_age_s = s.profile_timeout_s + 0.01;
  core.build_frame(state, frame);
  EXPECT_TRUE(frame.tail(sc::kProfileSize).isZero());

  sc::RlPolicyCore blind;
  ASSERT_TRUE(blind.configure(agile_settings(), 300, &error)) << error;
  EXPECT_EQ(blind.frame_size(), 26);
  auto wrong = perceptive_settings();
  wrong.profile_size = 16;
  EXPECT_FALSE(sc::RlPolicyCore().configure(wrong, 300, &error));
}

TEST(RlPolicy, ShapingFollowsTheRateLimits) {
  sc::RlPolicyCore core;
  std::string error;
  ASSERT_TRUE(core.configure(agile_settings(), 300, &error)) << error;
  core.reset(standing(agile_settings()));
  // Upright and still for engage_hold_s, then the first policy step.
  for (int i = 0; i < 100 && core.phase() != sc::RlPhase::kPolicy; ++i) {
    core.update(standing(agile_settings()), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  ASSERT_EQ(core.phase(), sc::RlPhase::kPolicy);
  const double h0 = core.reference()[2];
  sc::RlPolicyCommand command{5.0, 10.0, 1.0, 1.0, 0.0};
  core.shape(command);
  EXPECT_NEAR(core.reference()[0], 0.02, 1e-9);                 // 2 m/s^2 * 10 ms
  EXPECT_NEAR(core.reference()[1], 3.0 * (1.0 - std::exp(-0.01 / 0.15)), 1e-9);
  // The height command starts at initial_height_m (0.17) and rises 1.5 mm
  // per step; the reference follows it at the same rate from the measured height.
  EXPECT_NEAR(core.reference()[2], h0 + std::clamp(0.17 + 2 * 0.0015 - h0, -0.0015, 0.0015), 1e-9);
  EXPECT_NEAR(core.reference()[3], 0.006, 1e-9);                // 0.6 rad/s * 10 ms
}

TEST(RlPolicy, MapsActionsToMitFrames) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = flat_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  const sc::RlPolicyFrame f = core.frames_from_action({1.0F, 0.0F, 1.0F, 0.0F, -8.0F, -1.0F});
  EXPECT_NEAR(f.position[0], s.stand_q[0] + 0.5, 1e-9);
  EXPECT_NEAR(f.position[4], s.joint_min_rad, 1e-9);
  EXPECT_EQ(f.kp[0], 12.0);
  EXPECT_EQ(f.kd[0], 0.5);
  EXPECT_NEAR(f.velocity[2], 20.0, 1e-9);
  EXPECT_NEAR(f.velocity[5], -20.0, 1e-9);
  EXPECT_EQ(f.kp[2], 0.0);
  EXPECT_EQ(f.kd[2], 0.4);
}

TEST(RlPolicy, StandsUpThenEngagesAndLatchesAFall) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = flat_settings();
  s.engage_hold_s = 0.1;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  auto state = standing(s);
  state.position[0] -= 0.6;
  core.reset(state);
  auto tipped = standing(s);
  tipped.orientation = {0.0, std::sin(0.6), 0.0, std::cos(0.6)};  // 1.2 rad of pitch
  // Tipped before engaging (held, or settling after a reset) is not a fall.
  tipped.position = state.position;
  auto out = core.update(tipped, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  out = core.update(state, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  EXPECT_NEAR(out.frame.position[0], state.position[0] + 2.0 * 0.6 / (1.5 * 300.0), 1e-6);
  // A body still turning does not engage, even upright at the stand pose.
  auto turning = standing(s);
  turning.angular_velocity = {0.0, 2.0, 0.0};
  for (int i = 0; i < 60; ++i) {
    out = core.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  EXPECT_TRUE(out.status & sc::RL_WAITING_UPRIGHT);
  // Nor does a spinning wheel.
  auto spinning = standing(s);
  spinning.velocity[5] = 5.0;
  for (int i = 0; i < 60; ++i) {
    out = core.update(spinning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  int cycles = 0;
  for (; cycles < 460 && core.phase() == sc::RlPhase::kStand; ++cycles) {
    out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_TRUE(out.inferred);
  EXPECT_EQ(cycles, 30);  // engage_hold_s at 300 Hz

  tipped.position = s.stand_q;
  out = core.update(tipped, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
  out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
  EXPECT_EQ(out.frame.kp[0], 0.0);
  EXPECT_EQ(out.frame.kd[2], 0.5);
}

TEST(RlPolicy, LegsAtTheStandPoseHoldItWhateverTheStartPose) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = flat_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  auto collapsed = standing(s);
  for (const int j : {0, 1, 3, 4}) {
    collapsed.position[j] -= 1.0;
  }
  core.reset(collapsed);
  auto tipped = standing(s);
  tipped.orientation = {0.0, std::sin(0.3), 0.0, std::cos(0.3)};
  const auto out = core.update(tipped, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  for (const int j : {0, 1, 3, 4}) {
    EXPECT_NEAR(out.frame.position[j], s.stand_q[j], 1e-9);
  }
}

TEST(RlPolicy, HandOverEngagesAtOnceFromTheMeasuredPoseOnlyWhenUpright) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = agile_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  // Balancing crouched, legs far outside the stand tolerance.
  auto crouched = standing(s);
  for (const int j : {0, 1, 3, 4}) {
    crouched.position[j] += 0.4;
  }
  auto tipped = crouched;
  tipped.orientation = {0.0, std::sin(0.15), 0.0, std::cos(0.15)};
  core.reset(tipped);
  EXPECT_FALSE(core.hand_over(tipped));
  EXPECT_EQ(core.phase(), sc::RlPhase::kStand);

  core.reset(crouched);
  ASSERT_TRUE(core.hand_over(crouched));
  EXPECT_EQ(core.phase(), sc::RlPhase::kPolicy);
  const auto heights = core.leg_heights(crouched);
  EXPECT_NEAR(core.reference()[2],
              std::clamp(0.5 * (heights[0] + heights[1]), s.height_min_m, s.height_max_m), 1e-9);
  const auto out = core.update(crouched, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_TRUE(out.inferred);
}

// A hop request (/cmd_vel linear.y) opens one window on its rising edge: the
// height asked for and the window's remaining fraction, zero once it has run
// out, however long the button is held.
TEST(RlPolicy, AHopRequestOpensOneWindowOnItsRisingEdge) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = step_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  const auto state = standing(s);
  core.reset(state);
  ASSERT_TRUE(core.hand_over(state));
  Eigen::VectorXf frame(core.frame_size());
  const Eigen::Index jump = core.frame_size() - sc::kProfileSize - 2;
  const auto step = [&](double request) {
    sc::RlPolicyCommand command;
    command.jump_m = request;
    for (int cycle = 0; cycle < 3; ++cycle) {
      core.update(state, command, 1.0 / 300.0);
    }
    core.build_frame(state, frame);
  };
  step(0.0);
  EXPECT_EQ(frame[jump], 0.0F);
  EXPECT_EQ(frame[jump + 1], 0.0F);
  step(0.05);
  EXPECT_NEAR(frame[jump], 0.05F / 0.08F, 1e-6F);
  EXPECT_NEAR(frame[jump + 1], 1.0F, 1e-6F);
  step(0.05);
  EXPECT_NEAR(frame[jump + 1], 0.79F / 0.8F, 1e-5F);
  for (int n = 0; n < 100; ++n) {
    step(0.05);   // held past the window: no second hop
  }
  EXPECT_EQ(frame[jump], 0.0F);
  EXPECT_EQ(frame[jump + 1], 0.0F);
  step(0.0);
  step(0.2);      // released and pressed again: a hop, no higher than the policy's range
  EXPECT_NEAR(frame[jump], 1.0F, 1e-6F);
}

// A 300 Hz policy with stride 3 infers every cycle on frames 10 ms apart.
TEST(RlPolicy, StridedHistoryStacksEveryStrideThFrame) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = flat_settings();
  s.policy_rate_hz = 300.0;
  s.history_stride = 3;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  auto state = standing(s);
  core.reset(state);
  ASSERT_TRUE(core.hand_over(state));
  constexpr int kCycles = 20;
  for (int n = 1; n <= kCycles; ++n) {
    state.angular_velocity = {0.01 * n, 0.0, 0.0};
    const auto out = core.update(state, sc::RlPolicyCommand{}, 1.0 / 300.0);
    ASSERT_TRUE(out.inferred) << n;
  }
  const auto &obs = core.observation();
  ASSERT_EQ(obs.size(), 4 * core.frame_size());
  for (int k = 0; k < 4; ++k) {
    EXPECT_NEAR(obs[k * core.frame_size() + 3], 0.25 * 0.01 * (kCycles - 3 * k), 1e-6) << k;
  }
  s.history_stride = 0;
  EXPECT_FALSE(core.configure(s, 300, &error));
}

TEST(RlPolicy, WheelFilterSmoothsOnlyTheWheelCommands) {
  std::string error;
  const auto s = flat_settings();
  auto filtered_settings = s;
  filtered_settings.wheel_filter_hz = 4.0;
  sc::RlPolicyCore plain;
  sc::RlPolicyCore filtered;
  ASSERT_TRUE(plain.configure(s, 300, &error)) << error;
  ASSERT_TRUE(filtered.configure(filtered_settings, 300, &error)) << error;
  auto leaning = standing(s);
  leaning.orientation = {0.0, std::sin(0.04), 0.0, std::cos(0.04)};
  plain.reset(leaning);
  filtered.reset(leaning);
  ASSERT_TRUE(plain.hand_over(leaning));
  ASSERT_TRUE(filtered.hand_over(leaning));
  const auto a = plain.update(leaning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  const auto b = filtered.update(leaning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  ASSERT_TRUE(a.inferred && b.inferred);
  const double blend = 1.0 - std::exp(-2.0 * M_PI * 4.0 * 0.01);
  for (const int j : {2, 5}) {
    EXPECT_FLOAT_EQ(a.action[j], b.action[j]);  // the observation keeps the raw action
    ASSERT_GT(std::abs(a.frame.velocity[j]), 0.1);
    EXPECT_NEAR(b.frame.velocity[j], blend * a.frame.velocity[j], 1e-4);
  }
  for (const int j : {0, 1, 3, 4}) {
    EXPECT_DOUBLE_EQ(a.frame.position[j], b.frame.position[j]);
  }
  filtered_settings.wheel_filter_hz = -1.0;
  EXPECT_FALSE(filtered.configure(filtered_settings, 300, &error));
}

// The yaw filter acts on the opposed half of the wheel commands only.
TEST(RlPolicy, DifferentialWheelFilterSmoothsOnlyTheOpposedHalf) {
  std::string error;
  const auto s = flat_settings();
  auto filtered_settings = s;
  filtered_settings.wheel_differential_filter_hz = 3.0;
  sc::RlPolicyCore plain;
  sc::RlPolicyCore filtered;
  ASSERT_TRUE(plain.configure(s, 300, &error)) << error;
  ASSERT_TRUE(filtered.configure(filtered_settings, 300, &error)) << error;
  auto turning = standing(s);
  turning.orientation = {0.0, std::sin(0.04), 0.0, std::cos(0.04)};
  turning.angular_velocity = {0.0, 0.0, 1.5};
  plain.reset(turning);
  filtered.reset(turning);
  ASSERT_TRUE(plain.hand_over(turning));
  ASSERT_TRUE(filtered.hand_over(turning));
  const auto a = plain.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  const auto b = filtered.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  ASSERT_TRUE(a.inferred && b.inferred);
  const double blend = 1.0 - std::exp(-2.0 * M_PI * 3.0 * 0.01);
  const double common_a = 0.5 * (a.frame.velocity[2] + a.frame.velocity[5]);
  const double opposed_a = 0.5 * (a.frame.velocity[2] - a.frame.velocity[5]);
  ASSERT_GT(std::abs(opposed_a), 0.05);
  EXPECT_NEAR(0.5 * (b.frame.velocity[2] + b.frame.velocity[5]), common_a, 1e-4);
  EXPECT_NEAR(0.5 * (b.frame.velocity[2] - b.frame.velocity[5]), blend * opposed_a, 1e-4);
  for (const int j : {0, 1, 3, 4}) {
    EXPECT_DOUBLE_EQ(a.frame.position[j], b.frame.position[j]);
  }
  filtered_settings.wheel_differential_filter_hz = -1.0;
  EXPECT_FALSE(filtered.configure(filtered_settings, 300, &error));
}

// The panel's toggle: the yaw filter switched on and off while the policy runs.
TEST(RlPolicy, DifferentialWheelFilterTogglesWhileRunning) {
  std::string error;
  const auto s = flat_settings();
  sc::RlPolicyCore plain;
  sc::RlPolicyCore toggled;
  ASSERT_TRUE(plain.configure(s, 300, &error)) << error;
  ASSERT_TRUE(toggled.configure(s, 300, &error)) << error;
  auto turning = standing(s);
  turning.orientation = {0.0, std::sin(0.04), 0.0, std::cos(0.04)};
  turning.angular_velocity = {0.0, 0.0, 1.5};
  plain.reset(turning);
  toggled.reset(turning);
  ASSERT_TRUE(plain.hand_over(turning));
  ASSERT_TRUE(toggled.hand_over(turning));
  const auto opposed = [](const sc::RlPolicyOutput &out) {
    return 0.5 * (out.frame.velocity[2] - out.frame.velocity[5]);
  };
  // Off: the two are the same controller.
  auto a = plain.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  auto b = toggled.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  ASSERT_TRUE(a.inferred && b.inferred);
  ASSERT_GT(std::abs(opposed(a)), 0.05);
  EXPECT_DOUBLE_EQ(opposed(a), opposed(b));
  // Switched on between inferences: it starts from the opposed command being
  // applied, so the next inference moves it by one blend of the change only.
  const double before = opposed(b);
  toggled.set_wheel_differential_filter_hz(3.0);
  EXPECT_DOUBLE_EQ(toggled.wheel_differential_filter_hz(), 3.0);
  turning.angular_velocity = {0.0, 0.0, -1.5};
  for (int i = 0; i < 3; ++i) {
    a = plain.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
    b = toggled.update(turning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  ASSERT_TRUE(a.inferred && b.inferred);
  const double blend = 1.0 - std::exp(-2.0 * M_PI * 3.0 * 0.01);
  ASSERT_GT(std::abs(opposed(a) - before), 0.05);
  EXPECT_LT(std::abs(opposed(b) - before), std::abs(opposed(a) - before));
  EXPECT_LE(std::abs(opposed(b) - before), blend * 2.0 * 20.0 + 1e-6);
  // Values that make no sense leave it as it is.
  for (const double bad : {-1.0, 1e3, std::nan("")}) {
    toggled.set_wheel_differential_filter_hz(bad);
    EXPECT_DOUBLE_EQ(toggled.wheel_differential_filter_hz(), 3.0);
  }
  // Off again: the raw command from the next inference on.
  toggled.set_wheel_differential_filter_hz(0.0);
  EXPECT_DOUBLE_EQ(toggled.wheel_differential_filter_hz(), 0.0);
}

TEST(RlPolicy, EngagesOnlyInsideTheTrainingStartStates) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = flat_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  core.reset(standing(s));
  // Held at 0.1 rad, as the old flat_level was when it kicked into ringing.
  auto leaning = standing(s);
  leaning.orientation = {0.0, std::sin(0.05), 0.0, std::cos(0.05)};
  sc::RlPolicyOutput out;
  for (int i = 0; i < 300; ++i) {
    out = core.update(leaning, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  EXPECT_TRUE(out.status & sc::RL_WAITING_UPRIGHT);
  // Upright but the legs still settling at 0.9 rad/s.
  auto settling = standing(s);
  for (const int j : {0, 1, 3, 4}) {
    settling.velocity[j] = -0.9;
  }
  for (int i = 0; i < 300; ++i) {
    out = core.update(settling, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  int cycles = 0;
  for (; cycles < 300 && core.phase() == sc::RlPhase::kStand; ++cycles) {
    out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_EQ(cycles, 60);  // engage_hold_s 0.2 s at 300 Hz
}

TEST(RlPolicy, HandOverAcceptsALeanTheStandPhaseRefuses) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = flat_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  auto leaning = standing(s);
  leaning.orientation = {0.0, std::sin(0.06), 0.0, std::cos(0.06)};  // 0.12 rad
  core.reset(leaning);
  EXPECT_TRUE(core.hand_over(leaning));
  EXPECT_EQ(core.phase(), sc::RlPhase::kPolicy);
}

TEST(RlPolicy, OscillationWatchdogTripsOnLegRingingNotOnDriving) {
  std::string error;
  const auto s = flat_settings();
  {
    sc::RlPolicyCore core;
    ASSERT_TRUE(core.configure(s, 300, &error)) << error;
    core.reset(standing(s));
    ASSERT_TRUE(core.hand_over(standing(s)));
    // The front leg motors at 7.5 Hz, +-4 rad/s: the robot's ringing.
    sc::RlPolicyOutput out;
    int cycles = 0;
    for (; cycles < 300 && out.phase != sc::RlPhase::kFallen; ++cycles) {
      auto ringing = standing(s);
      const double v = 4.0 * std::sin(2.0 * M_PI * 7.5 * cycles / 300.0);
      ringing.velocity[1] = v;
      ringing.velocity[3] = v;
      out = core.update(ringing, sc::RlPolicyCommand{}, 1.0 / 300.0);
    }
    EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
    EXPECT_TRUE(out.status & sc::RL_OSCILLATION);
    EXPECT_LT(cycles, 150);  // within half a second
    EXPECT_EQ(out.frame.kp[1], 0.0);
    out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
    EXPECT_TRUE(out.status & sc::RL_OSCILLATION);  // latched with the fall
  }
  {
    sc::RlPolicyCore core;
    ASSERT_TRUE(core.configure(s, 300, &error)) << error;
    core.reset(standing(s));
    ASSERT_TRUE(core.hand_over(standing(s)));
    // Driving: wheels swinging +-15 rad/s at 1 Hz, legs moving slowly.
    sc::RlPolicyOutput out;
    double largest_wheel = 0.0;
    for (int i = 0; i < 900; ++i) {
      auto driving = standing(s);
      const double t = i / 300.0;
      driving.velocity[2] = driving.velocity[5] = 15.0 * std::sin(2.0 * M_PI * t);
      for (const int j : {0, 1, 3, 4}) {
        driving.velocity[j] = 1.0 * std::sin(2.0 * M_PI * 0.5 * t);
      }
      out = core.update(driving, sc::RlPolicyCommand{}, 1.0 / 300.0);
      largest_wheel = std::max(largest_wheel, out.oscillation_rad_s[1]);
    }
    EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
    EXPECT_LT(largest_wheel, 0.5 * s.oscillation_wheel_rad_s);
  }
}

TEST(RlPolicy, OscillationWatchdogLetsAHopThroughAndStillTripsOnRinging) {
  std::string error;
  auto s = flat_settings();
  s.oscillation_hold_s = 1.2;
  sc::RlPolicyCore core;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  core.reset(standing(s));
  ASSERT_TRUE(core.hand_over(standing(s)));
  // legs(amplitude, cycles): every leg motor at 7.5 Hz for that long.
  sc::RlPolicyOutput out;
  double largest = 0.0;
  const auto legs = [&](const double amplitude, const int cycles) {
    int i = 0;
    for (; i < cycles && out.phase != sc::RlPhase::kFallen; ++i) {
      auto state = standing(s);
      for (const int j : {0, 1, 3, 4}) {
        state.velocity[j] = amplitude * std::sin(2.0 * M_PI * 7.5 * i / 300.0);
      }
      out = core.update(state, sc::RlPolicyCommand{}, 1.0 / 300.0);
      largest = std::max(largest, out.oscillation_rad_s[0]);
    }
    return i;
  };
  // A hop: the legs swing hard for 0.4 s, the RMS stays beyond the limit for
  // well under the hold, then the robot stands again. Twice in a row.
  for (int hop = 0; hop < 2; ++hop) {
    legs(6.0, 120);
    legs(0.0, 450);
    EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  }
  EXPECT_GT(largest, 1.5 * s.oscillation_leg_rad_s);
  // Ringing that does not stop: limp after the hold, not at once.
  const int cycles = legs(4.0, 900);
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
  EXPECT_TRUE(out.status & sc::RL_OSCILLATION);
  EXPECT_GT(cycles, 360);
  EXPECT_LT(cycles, 480);
  // No hold is not accepted negative.
  s.oscillation_hold_s = -1.0;
  EXPECT_FALSE(sc::RlPolicyCore().configure(s, 300, &error));
}

TEST(RlPolicy, StandUpPolicyEngagesLyingDownAndArmsOnceUpright) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = flat_settings();
  s.start_lying = true;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  // Lying at 1.2 rad with the legs folded far from the stand pose.
  auto lying = standing(s);
  lying.orientation = {0.0, std::sin(0.6), 0.0, std::cos(0.6)};
  for (const int j : {0, 1, 3, 4}) {
    lying.position[j] += 1.0;
  }
  core.reset(lying);
  // Still settling: limp, no stand-up move.
  auto settling = lying;
  settling.velocity[1] = 1.0;
  sc::RlPolicyOutput out;
  for (int i = 0; i < 120; ++i) {
    out = core.update(settling, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kStand);
  EXPECT_TRUE(out.status & sc::RL_WAITING_STILL);
  EXPECT_EQ(out.frame.kp[0], 0.0);
  EXPECT_EQ(out.frame.kd[0], s.fallen_kd_nm_s_rad);
  int cycles = 0;
  for (; cycles < 300 && core.phase() == sc::RlPhase::kStand; ++cycles) {
    out = core.update(lying, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_EQ(cycles, 60);  // engage_hold_s
  EXPECT_TRUE(out.inferred);
  // Lying is no fall, and getting up swings the legs past the watchdog.
  for (int i = 0; i < 150; ++i) {
    auto pushing = lying;
    const double v = 4.0 * std::sin(2.0 * M_PI * 7.5 * i / 300.0);
    pushing.velocity[1] = pushing.velocity[3] = v;
    out = core.update(pushing, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_TRUE(out.status & sc::RL_DISARMED);
  // Upright arms both: then a fall latches.
  out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_FALSE(out.status & sc::RL_DISARMED);
  out = core.update(lying, sc::RlPolicyCommand{}, 1.0 / 300.0);
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
}

TEST(RlPolicy, WatchdogArmsOnlyAfterTheDelayOnceUpright) {
  sc::RlPolicyCore core;
  std::string error;
  auto s = flat_settings();
  s.start_lying = true;
  s.oscillation_arm_delay_s = 1.0;
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  core.reset(standing(s));
  sc::RlPolicyOutput out;
  for (int i = 0; i < 61; ++i) {
    out = core.update(standing(s), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  ASSERT_EQ(out.phase, sc::RlPhase::kPolicy);
  // The settling swing right after standing up does not trip it...
  const auto ringing = [&](int i) {
    auto state = standing(s);
    state.velocity[1] = state.velocity[3] = 4.0 * std::sin(2.0 * M_PI * 7.5 * i / 300.0);
    return state;
  };
  int i = 0;
  for (; i < 270; ++i) {
    out = core.update(ringing(i), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kPolicy);
  EXPECT_TRUE(out.status & sc::RL_DISARMED);
  // ...ringing that lasts past it does.
  for (; i < 600 && out.phase == sc::RlPhase::kPolicy; ++i) {
    out = core.update(ringing(i), sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
  EXPECT_TRUE(out.status & sc::RL_OSCILLATION);
  EXPECT_LT(i, 300 + 150);
}

TEST(RlPolicy, StaleImuBeyondTheTimeoutIsAFall) {
  sc::RlPolicyCore core;
  std::string error;
  const auto s = flat_settings();
  ASSERT_TRUE(core.configure(s, 300, &error)) << error;
  core.reset(standing(s));
  auto stale = standing(s);
  stale.orientation[0] = std::nan("");
  sc::RlPolicyOutput out;
  for (int i = 0; i < 30; ++i) {
    out = core.update(stale, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_NE(out.phase, sc::RlPhase::kFallen);
  for (int i = 0; i < 30; ++i) {
    out = core.update(stale, sc::RlPolicyCommand{}, 1.0 / 300.0);
  }
  EXPECT_EQ(out.phase, sc::RlPhase::kFallen);
}
