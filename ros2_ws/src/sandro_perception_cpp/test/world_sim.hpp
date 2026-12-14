#pragma once

// A flat world of walls seen as the robot's camera sees it (87 degrees wide,
// 0.3 to 4 m), and a robot driven through it whose odometry runs long and
// whose heading creeps: what the world map is tested and timed on.

#include <cmath>
#include <random>
#include <vector>

#include "sandro_perception_cpp/world_map.hpp"

namespace world_sim {

namespace sp = sandro_perception;

struct Wall {
  double x0, y0, x1, y1;
};

inline void box(std::vector<Wall> *walls, double x0, double y0, double x1, double y1) {
  walls->push_back({x0, y0, x1, y0});
  walls->push_back({x1, y0, x1, y1});
  walls->push_back({x1, y1, x0, y1});
  walls->push_back({x0, y1, x0, y0});
}

// A room of 6 x 5 m with a cupboard, a box and a pillar in it.
inline std::vector<Wall> room() {
  std::vector<Wall> walls;
  box(&walls, -1.0, -2.5, 5.0, 2.5);
  box(&walls, 1.6, -0.5, 2.4, 0.4);
  box(&walls, 4.2, 1.2, 5.0, 2.5);
  box(&walls, -0.2, 1.7, 0.2, 2.0);
  return walls;
}

struct Drift {
  double scale{1.03};           // the odometry's metres per metre
  double yaw_rad_s{0.0003};     // a degree a minute, twice a BNO085's game rotation vector
  double turn_scale{1.005};
};

struct Robot {
  sp::Pose2 truth, odom;
  double t{0.0};
  Drift drift;
  std::mt19937 random{7};

  void start(const sp::Pose2 &at, const sp::Pose2 &odom_at = sp::Pose2()) {
    truth = at;
    odom = odom_at;
  }
  // One image period: `speed` m/s ahead, `rate` rad/s to the left.
  void step(double speed, double rate, double dt = 1.0 / 15.0) {
    truth.x += speed * dt * std::cos(truth.yaw + 0.5 * rate * dt);
    truth.y += speed * dt * std::sin(truth.yaw + 0.5 * rate * dt);
    truth.yaw += rate * dt;
    const double odom_rate = rate * drift.turn_scale + drift.yaw_rad_s;
    odom.x += drift.scale * speed * dt * std::cos(odom.yaw + 0.5 * odom_rate * dt);
    odom.y += drift.scale * speed * dt * std::sin(odom.yaw + 0.5 * odom_rate * dt);
    odom.yaw += odom_rate * dt;
    t += dt;
  }
  // What the camera sees from here, placed by the odometry as the node does.
  sp::Scan look(const std::vector<Wall> &walls, int columns = 212, double noise = 1.0) {
    sp::Scan scan;
    scan.t = t;
    scan.x = odom.x;
    scan.y = odom.y;
    scan.yaw = odom.yaw;
    const double mount = 0.114, half = 0.5 * 87.0 * M_PI / 180.0;
    scan.eye_x = odom.x + mount * std::cos(odom.yaw);
    scan.eye_y = odom.y + mount * std::sin(odom.yaw);
    const double ex = truth.x + mount * std::cos(truth.yaw), ey = truth.y + mount * std::sin(truth.yaw);
    std::normal_distribution<double> normal(0.0, 1.0);
    for (int k = 0; k < columns; ++k) {
      const double bearing = half - 2.0 * half * (k + 0.5) / columns;
      const double dx = std::cos(truth.yaw + bearing), dy = std::sin(truth.yaw + bearing);
      double nearest = 1e9;
      for (const Wall &w : walls) {
        const double sx = w.x1 - w.x0, sy = w.y1 - w.y0;
        const double det = dx * sy - dy * sx;
        if (std::fabs(det) < 1e-12) {
          continue;
        }
        const double along = ((w.x0 - ex) * sy - (w.y0 - ey) * sx) / det;
        const double across = ((w.x0 - ex) * dy - (w.y0 - ey) * dx) / det;
        if (along > 0.0 && across >= 0.0 && across <= 1.0) {
          nearest = std::min(nearest, along);
        }
      }
      sp::Scan::Ray ray;
      double range;
      if (nearest < 0.3) {
        continue;                               // too near for the depth camera
      }
      if (nearest < 4.0) {
        // Stereo depth: the error grows with the square of the range.
        range = nearest + noise * (0.005 + 0.006 * nearest * nearest) * normal(random);
        ray.hit = true;
      } else {
        range = 2.5;                            // the floor is seen this far
        ray.hit = false;
      }
      ray.range = static_cast<float>(range);
      ray.x = static_cast<float>(scan.eye_x + range * std::cos(odom.yaw + bearing));
      ray.y = static_cast<float>(scan.eye_y + range * std::sin(odom.yaw + bearing));
      scan.rays.push_back(ray);
    }
    scan.valid = !scan.rays.empty();
    return scan;
  }
};

// Drives toward each waypoint in turn: turns on the spot when it is far off
// the heading, as the robot does.
template <typename Each>
void drive(Robot *robot, const std::vector<std::array<double, 2>> &waypoints, double speed, Each each) {
  for (const auto &goal : waypoints) {
    for (int guard = 0; guard < 4000; ++guard) {
      const double dx = goal[0] - robot->truth.x, dy = goal[1] - robot->truth.y;
      if (std::hypot(dx, dy) < 0.08) {
        break;
      }
      const double error = std::remainder(std::atan2(dy, dx) - robot->truth.yaw, 2.0 * M_PI);
      const double rate = std::min(std::max(3.0 * error, -1.5), 1.5);
      robot->step(std::fabs(error) > 0.5 ? 0.0 : speed, rate);
      each();
    }
  }
}

}  // namespace world_sim
