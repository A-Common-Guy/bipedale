// The world map on a simulated room: does the pose hold while the odometry
// drifts, does it leave alone what a scan cannot tell, does a saved map take
// the robot back in.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "world_sim.hpp"

namespace sp = sandro_perception;
using world_sim::Robot;

namespace {

struct Errors {
  double map_m{0.0}, map_rad{0.0}, odom_m{0.0}, odom_rad{0.0};
};

Errors errors(const Robot &robot, const sp::WorldMap &world, const sp::Pose2 &odom_start) {
  // The odometry's own estimate: its start laid on the true start.
  const sp::Pose2 raw = sp::compose(odom_start, robot.odom);
  const sp::Pose2 pose = world.to_map(robot.odom);
  return {std::hypot(pose.x - robot.truth.x, pose.y - robot.truth.y),
          std::fabs(std::remainder(pose.yaw - robot.truth.yaw, 2 * M_PI)),
          std::hypot(raw.x - robot.truth.x, raw.y - robot.truth.y),
          std::fabs(std::remainder(raw.yaw - robot.truth.yaw, 2 * M_PI))};
}

const std::vector<std::array<double, 2>> kLap{{3.4, -1.6}, {3.6, 0.6}, {2.6, 1.6}, {0.6, 1.2},
                                              {-0.3, -0.2}, {0.4, -1.6}};

}  // namespace

TEST(WorldMap, HoldsThePoseWhileTheOdometryDrifts) {
  const auto walls = world_sim::room();
  Robot robot;
  robot.start({0.4, -1.6, 0.0}, {0.4, -1.6, 0.0});
  sp::WorldMap world;
  double worst_m = 0.0, worst_rad = 0.0;
  int matched = 0, disagreed = 0, scans = 0;
  const auto each = [&] {
    if (++scans % 3) {
      return;                                   // every third image, 5 Hz
    }
    const sp::MatchReport report = world.add_scan(robot.look(walls));
    matched += report.result == sp::MatchReport::Result::kMatched;
    disagreed += report.result == sp::MatchReport::Result::kDisagreed;
    const Errors e = errors(robot, world, sp::Pose2());
    if (std::getenv("WORLD_TRACE")) {
      std::printf("%6.1f r%d hits %3d known %3d in %3d win %.2f %.3f | map %.3f %.2f odom %.3f %.2f\n",
                  robot.t, static_cast<int>(report.result), report.hits, report.known,
                  report.inliers, report.window_m, report.window_rad, e.map_m,
                  e.map_rad * 180 / M_PI, e.odom_m, e.odom_rad * 180 / M_PI);
    }
    worst_m = std::max(worst_m, e.map_m);
    worst_rad = std::max(worst_rad, e.map_rad);
  };
  const int laps = std::getenv("WORLD_LAPS") ? std::atoi(std::getenv("WORLD_LAPS")) : 4;
  for (int lap = 0; lap < laps; ++lap) {
    world_sim::drive(&robot, kLap, 0.5, each);
  }
  const Errors e = errors(robot, world, sp::Pose2());
  std::printf("%d laps, %.0f s: odometry off by %.2f m %.1f deg; in the map %.3f m %.2f deg "
              "(worst %.3f m %.2f deg); %d matched, %d disagreed, %zu chunks, %zu occupied cells\n",
              laps, robot.t, e.odom_m, e.odom_rad * 180 / M_PI, e.map_m, e.map_rad * 180 / M_PI, worst_m,
              worst_rad * 180 / M_PI, matched, disagreed, world.chunks(), world.occupied_cells());
  EXPECT_GT(e.odom_m, 0.25);                    // the test is one: the odometry did drift
  EXPECT_LT(e.map_m, 0.15);
  EXPECT_LT(e.map_rad, 3.0 * M_PI / 180);
  EXPECT_LT(worst_m, 0.20);
  EXPECT_LT(worst_rad, 4.0 * M_PI / 180);
  EXPECT_GT(matched, 100);
  EXPECT_LT(disagreed, matched / 10);
  // The room's far wall is where it is, and the middle of the floor is free.
  EXPECT_GE(world.value(5.02, 0.0), world.settings().occupied - 10);
  EXPECT_LE(world.value(3.0, -1.5), world.settings().free);
  EXPECT_EQ(world.value(8.0, 8.0), sp::WorldMap::kUnknown);
}

TEST(WorldMap, LeavesAloneWhatAScanCannotTell) {
  // A corridor 40 m long: the walls tell the place across and the heading,
  // nothing along. The odometry runs 5 % long.
  std::vector<world_sim::Wall> walls{{-20.0, -0.9, 20.0, -0.9}, {-20.0, 0.9, 20.0, 0.9}};
  Robot robot;
  robot.drift.scale = 1.05;
  robot.start({-8.0, 0.2, 0.0}, {-8.0, 0.2, 0.0});
  sp::WorldMap world;
  int scans = 0;
  for (int k = 0; k < 15 * 30; ++k) {
    robot.step(0.5, 0.0);
    if (++scans % 3 == 0) {
      world.add_scan(robot.look(walls));
    }
  }
  const sp::Pose2 pose = world.to_map(robot.odom);
  std::printf("corridor, 15 m: along %.3f m from the odometry's, across %.3f m and %.2f deg from "
              "the truth; sigma along %.2f m, across %.3f m\n",
              pose.x - robot.odom.x, pose.y - robot.truth.y,
              (pose.yaw - robot.truth.yaw) * 180 / M_PI, std::sqrt(world.covariance()[0]),
              std::sqrt(world.covariance()[4]));
  // Between the odometry's place and the true one (the far end of what the
  // camera reaches tells a little), not dragged about along the walls.
  EXPECT_LT(pose.x, robot.odom.x + 0.10);
  EXPECT_GT(pose.x, robot.truth.x - 0.10);
  EXPECT_NEAR(pose.y, robot.truth.y, 0.05);
  EXPECT_NEAR(pose.yaw, robot.truth.yaw, 1.5 * M_PI / 180);
  EXPECT_GT(world.covariance()[0], 4.0 * world.covariance()[4]);   // and it knows which it knows less
}

TEST(WorldMap, ASavedMapTakesTheRobotBackIn) {
  const auto walls = world_sim::room();
  const std::string path = ::testing::TempDir() + "/sandro_world_test.swmap";
  sp::Pose2 parked;
  {
    Robot robot;
    robot.drift = world_sim::Drift{1.0, 0.0, 1.0};
    robot.start({0.4, -1.6, 0.0}, {0.4, -1.6, 0.0});
    sp::WorldMap world;
    int scans = 0;
    world_sim::drive(&robot, kLap, 0.5, [&] {
      if (++scans % 3 == 0) {
        world.add_scan(robot.look(walls));
      }
    });
    parked = robot.truth;
    ASSERT_TRUE(world.save(path));
  }
  // Switched on again 0.3 m and 12 degrees from where it was parked, its
  // odometry at zero. It turns on the spot.
  Robot robot;
  robot.start({parked.x + 0.25, parked.y - 0.17, parked.yaw + 0.21});
  sp::WorldMap world;
  ASSERT_TRUE(world.load(path));
  EXPECT_FALSE(world.localized());
  const std::size_t before = world.occupied_cells();
  int scans = 0, needed = 0;
  for (int k = 0; k < 15 * 8; ++k) {
    robot.step(0.0, 0.8);
    if (++scans % 3 == 0) {
      const sp::MatchReport report = world.add_scan(robot.look(walls));
      needed += !world.localized();
      if (std::getenv("WORLD_TRACE")) {
        const sp::Pose2 now = world.to_map(robot.odom);
        std::printf("%5.1f r%d hits %3d known %3d in %3d win %.2f %.3f poses %d | %.3f %.3f %.2f\n",
                    robot.t, static_cast<int>(report.result), report.hits, report.known,
                    report.inliers, report.window_m, report.window_rad, report.poses,
                    now.x - robot.truth.x, now.y - robot.truth.y,
                    std::remainder(now.yaw - robot.truth.yaw, 2 * M_PI) * 180 / M_PI);
      }
    }
  }
  const sp::Pose2 pose = world.to_map(robot.odom);
  std::printf("back in after %d scans: %.3f m, %.2f deg off; cells %zu -> %zu\n", needed + 1,
              std::hypot(pose.x - robot.truth.x, pose.y - robot.truth.y),
              std::remainder(pose.yaw - robot.truth.yaw, 2 * M_PI) * 180 / M_PI, before,
              world.occupied_cells());
  EXPECT_TRUE(world.localized());
  EXPECT_LT(std::hypot(pose.x - robot.truth.x, pose.y - robot.truth.y), 0.08);
  EXPECT_LT(std::fabs(std::remainder(pose.yaw - robot.truth.yaw, 2 * M_PI)), 2.0 * M_PI / 180);
  std::remove(path.c_str());
  EXPECT_FALSE(world.load(path));
}

TEST(WorldMap, SomeoneWalkingThroughIsForgotten) {
  const auto walls = world_sim::room();
  Robot robot;
  robot.drift = world_sim::Drift{1.0, 0.0, 1.0};
  robot.start({0.0, 0.0, 0.0});
  sp::WorldMap world;
  auto with_person = walls;
  world_sim::box(&with_person, 0.9, -0.2, 1.2, 0.2);
  for (int k = 0; k < 12; ++k) {
    robot.t += 1.1;
    world.add_scan(robot.look(with_person));
  }
  int high = -128;
  for (double x = 0.82; x < 1.0; x += 0.05) {
    high = std::max<int>(high, world.value(x, 0.0));
  }
  EXPECT_GE(high, world.settings().occupied);
  for (int k = 0; k < 30; ++k) {
    robot.t += 1.1;
    world.add_scan(robot.look(walls));
  }
  EXPECT_LE(world.value(0.92, 0.0), world.settings().free);
  EXPECT_LE(world.value(0.87, 0.0), world.settings().free);
}
