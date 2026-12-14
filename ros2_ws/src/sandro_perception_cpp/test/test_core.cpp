// The core alone, without Python: a floor and a box rendered here. What it
// must give bit for bit is test_parity.py's business; this is that the thing
// stands on its own feet.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "sandro_perception_cpp/follower.hpp"
#include "sandro_perception_cpp/height_profile.hpp"

namespace sp = sandro_perception;

namespace {

constexpr int kWidth = 424, kHeight = 240;
constexpr double kFx = 215.0, kFy = 215.0, kCx = 212.0, kCy = 120.0;
const std::array<double, 4> kStand{0.4113, 0.2171, 0.2152, 0.4129};

struct Box {
  double x0, x1, y0, y1, height;
};

// Depth along the view of a floor at z = 0 with boxes on it, from a level
// body at `origin` heading along x; 0 beyond 6 m.
std::vector<float> render(const std::array<double, 3> &origin, const sp::Mount &mount,
                          const std::vector<Box> &boxes) {
  const auto r = sp::rotation(mount.roll_rad, mount.pitch_rad, mount.yaw_rad);
  const double eye[3] = {origin[0] + mount.x_m, origin[1] + mount.y_m, origin[2] + mount.z_m};
  std::vector<float> depth(static_cast<std::size_t>(kWidth) * kHeight, 0.0F);
  for (int v = 0; v < kHeight; ++v) {
    for (int u = 0; u < kWidth; ++u) {
      const double x = (u - kCx) / kFx, y = (v - kCy) / kFy;
      double ray[3];
      for (int i = 0; i < 3; ++i) {
        ray[i] = -x * r[3 * i + 1] - y * r[3 * i + 2] + r[3 * i];
      }
      double best = std::numeric_limits<double>::infinity();
      if (ray[2] < 0.0) {
        best = -eye[2] / ray[2];
      }
      for (const Box &box : boxes) {
        const double low[3] = {box.x0, box.y0, -1.0}, high[3] = {box.x1, box.y1, box.height};
        double near = -std::numeric_limits<double>::infinity(), far = -near;
        for (int i = 0; i < 3; ++i) {
          const double a = (low[i] - eye[i]) / ray[i], b = (high[i] - eye[i]) / ray[i];
          near = std::max(near, std::min(a, b));
          far = std::min(far, std::max(a, b));
        }
        if (near < far && near > 0.0 && near < best) {
          best = near;
        }
      }
      depth[static_cast<std::size_t>(v) * kWidth + u] = best < 6.0 ? static_cast<float>(best) : 0.0F;
    }
  }
  return depth;
}

// The robot standing for `images` images at 15 Hz, state at 50 Hz, on a
// floor `lift` above the rendered one (the top of a box it stands on).
void stand(sp::HeightProfile &profile, const std::vector<Box> &boxes, const int images,
           const double lift = 0.0) {
  double t = profile.has_time() ? profile.time() : 0.0;
  for (int k = 0; k < images; ++k) {
    for (int step = 0; step < 3; ++step) {
      t += 0.02;
      profile.update_state(t, kStand, {0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}, 0.0);
    }
    std::array<double, 3> origin = profile.pose().position;
    origin[2] += lift;
    const std::vector<float> depth = render(origin, profile.settings().mount, boxes);
    sp::DepthImage image;
    image.data = reinterpret_cast<const std::uint8_t *>(depth.data());
    image.width = kWidth;
    image.height = kHeight;
    image.row_bytes = 4 * kWidth;
    image.type = sp::DepthImage::Type::kFloat32;
    profile.add_depth(t, image, kFx, kFy, kCx, kCy);
  }
}

int count(const sp::LocalMap &map, const int value) {
  int total = 0;
  for (const auto cell : map.cells) {
    total += cell == value;
  }
  return total;
}

}  // namespace

TEST(Kinematics, TheLegsPutTheAxlesWhereTheModelHasThem) {
  sp::HeightProfile profile;
  profile.update_state(0.0, kStand, {0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}, 0.0);
  // The body origin above the floor by the legs' length and the wheel's
  // radius: sandro_description's stand keyframe has the axles 0.2776 m down.
  EXPECT_NEAR(profile.pose().position[2], 0.2776 + 0.0672, 1.5e-3);
  EXPECT_NEAR(profile.pose().position[0], -0.0207, 1.5e-3);
  double x = 0.0, y = 0.0;
  EXPECT_TRUE(sp::leg_forward_kinematics(kStand[0], kStand[1], sp::Body(), &x, &y));
  EXPECT_NEAR(y, 0.2776 - 0.0922, 1.5e-3);
  sp::Body short_links;
  short_links.lower_m = 0.04;       // too short to close the five-bar
  EXPECT_FALSE(sp::leg_forward_kinematics(kStand[0], kStand[1], short_links, &x, &y));
}

TEST(Kinematics, EulerAnglesOfARotation) {
  // A quaternion of roll 0.1, pitch -0.2, yaw 0.7 (ZYX).
  const double roll = 0.1, pitch = -0.2, yaw = 0.7;
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2), cp = std::cos(pitch / 2),
               sp_ = std::sin(pitch / 2), cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  const auto angles = sp::euler({sr * cp * cy - cr * sp_ * sy, cr * sp_ * cy + sr * cp * sy,
                                 cr * cp * sy - sr * sp_ * cy, cr * cp * cy + sr * sp_ * sy});
  EXPECT_NEAR(angles[0], roll, 1e-12);
  EXPECT_NEAR(angles[1], pitch, 1e-12);
  EXPECT_NEAR(angles[2], yaw, 1e-12);
}

TEST(Odometry, TheWheelsAndThePitchRateMoveTheAxleMidpoint) {
  sp::HeightProfile profile;
  const double wheel = 0.4 / sp::Body().wheel_radius_m;
  for (int k = 0; k <= 100; ++k) {
    profile.update_state(0.02 * k, kStand, {wheel, wheel}, {0.0, 0.0, 0.0, 1.0}, 0.0);
  }
  EXPECT_NEAR(profile.x(), 0.8, 1e-9);
  EXPECT_NEAR(profile.y(), 0.0, 1e-12);
  EXPECT_NEAR(profile.speed(), 0.4, 1e-12);
}

TEST(Map, AFlatFloorIsFreeAndFitsAPlane) {
  sp::HeightProfile profile;
  stand(profile, {}, 6);
  EXPECT_EQ(profile.images(), 6);
  sp::LocalMap map;
  profile.local_map(&map);
  EXPECT_GT(count(map, 0), 300);
  EXPECT_EQ(count(map, 100) + count(map, 90), 0);
  std::vector<double> free;
  profile.clear_fan({-0.5, 0.0, 0.5, M_PI}, map, 2.0, false, &free);
  for (const double distance : free) {
    EXPECT_EQ(distance, 2.0);
  }
  const sp::FloorFit fit = profile.last_fit();
  ASSERT_TRUE(fit.valid);
  EXPECT_LT(std::fabs(fit.pitch), 2e-3);
  EXPECT_LT(std::fabs(fit.roll), 2e-3);
  EXPECT_LT(std::fabs(fit.offset), 2e-3);
  EXPECT_GT(fit.points, 200);
}

TEST(Map, ABoxAheadIsAnObstacleAtItsDistanceAndADropIsToldApart) {
  sp::HeightProfile profile;
  stand(profile, {{1.2, 1.5, -0.3, 0.3, 0.30}}, 6);
  sp::LocalMap map;
  profile.local_map(&map);
  EXPECT_GE(count(map, 100), 10);
  EXPECT_EQ(count(map, 90), 0);
  std::vector<double> free, drops;
  profile.clear_fan({0.0, 1.2}, map, 2.0, false, &free);
  profile.clear_fan({0.0}, map, 2.0, true, &drops);
  EXPECT_NEAR(free[0], 1.2, 0.08);
  EXPECT_EQ(free[1], 2.0);
  EXPECT_EQ(drops[0], 2.0);

  // On a table 0.8 m high that ends 1 m ahead: the rays that go on below it.
  sp::HeightProfile table;
  stand(table, {{-1.0, 1.0, -2.0, 2.0, 0.80}}, 6, 0.80);
  table.local_map(&map);
  EXPECT_GE(count(map, 90), 5);
  table.clear_fan({0.0}, map, 2.0, true, &drops);
  EXPECT_NEAR(drops[0], 1.0, 0.12);
  sp::Settings blind;
  blind.void_floor = false;
  sp::HeightProfile without(blind);
  stand(without, {{-1.0, 1.0, -2.0, 2.0, 0.80}}, 6, 0.80);
  without.local_map(&map);
  without.clear_fan({0.0}, map, 2.0, false, &free);
  EXPECT_EQ(free[0], 2.0);
}

TEST(Follower, LegsInFrontAreTakenAndAWallIsNot) {
  const std::vector<Box> legs{{0.84, 0.96, -0.16, -0.04, 1.0}, {0.84, 0.96, 0.04, 0.16, 1.0}};
  sp::HeightProfile profile;
  sp::Follower follower;
  for (int k = 0; k < 8; ++k) {
    stand(profile, legs, 1);
    follower.update(profile.time(), profile.last_points(), profile.floor_mean(), profile.x(),
                    profile.y(), profile.yaw());
  }
  const sp::Target target = follower.target(profile.time(), profile.x(), profile.y(), profile.yaw());
  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.range, 0.84, 0.08);
  EXPECT_NEAR(target.bearing, 0.0, 0.08);
  EXPECT_NEAR(target.away, 0.0, 0.05);
  EXPECT_LT(target.age, 0.1);
  // Unseen for longer than search_s: dropped.
  EXPECT_FALSE(follower.target(profile.time() + 3.5, 0.0, 0.0, 0.0).valid);

  sp::HeightProfile walled;
  sp::Follower nobody;
  for (int k = 0; k < 8; ++k) {
    stand(walled, {{1.0, 1.1, -2.0, 2.0, 1.0}}, 1);
    nobody.update(walled.time(), walled.last_points(), walled.floor_mean(), walled.x(), walled.y(),
                  walled.yaw());
  }
  EXPECT_FALSE(nobody.target(walled.time(), 0.0, 0.0, 0.0).valid);
}

TEST(Scan, TheScanSeesAWallBeyondTheFloorMap) {
  // A wall across the view 3 m ahead, further than the floor map reaches, and
  // a box nearer on the left that hides part of it.
  sp::HeightProfile profile;
  const std::vector<Box> boxes{{3.0, 3.3, -4.0, 4.0, 1.0}, {1.2, 1.5, 0.3, 0.7, 0.3}};
  stand(profile, boxes, 3);
  sp::Scan scan;
  ASSERT_TRUE(profile.last_scan(sp::ScanSettings(), &scan));
  int wall = 0, box = 0, other = 0, clear = 0;
  for (const sp::Scan::Ray &ray : scan.rays) {
    if (!ray.hit) {
      ++clear;
    } else if (std::fabs(ray.x - 3.0) < 0.06) {
      ++wall;
    } else if (std::fabs(ray.x - 1.2) < 0.05 && ray.y > 0.25 && ray.y < 0.75) {
      ++box;
    } else {
      ++other;
    }
  }
  EXPECT_GT(wall, 120);          // of 212 columns
  EXPECT_GT(box, 15);
  EXPECT_LE(other, 6);           // the box's edges, mixed with the wall behind
  EXPECT_NEAR(scan.yaw, 0.0, 1e-9);
  EXPECT_NEAR(scan.eye_x - scan.x, profile.settings().mount.x_m, 1e-6);

  // Nothing standing anywhere: the floor seen to its end, no hit.
  sp::HeightProfile open_floor;
  stand(open_floor, {}, 3);
  ASSERT_TRUE(open_floor.last_scan(sp::ScanSettings(), &scan));
  int hits = 0;
  double reach = 0.0;
  for (const sp::Scan::Ray &ray : scan.rays) {
    hits += ray.hit;
    reach = std::max<double>(reach, ray.range);
  }
  EXPECT_EQ(hits, 0);
  EXPECT_GT(reach, 2.0);         // the floor is seen as far as its bins fill
}
