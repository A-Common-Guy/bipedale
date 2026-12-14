// What the world map costs: the simulated room of test/world_sim.hpp driven
// round, each call timed; and the scan taken from a depth image, on a wall
// rendered here. Prints medians and worst cases in milliseconds.
//   world_bench [laps] [map.pgm]

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "world_sim.hpp"

namespace sp = sandro_perception;
using Clock = std::chrono::steady_clock;

namespace {

double ms_since(const Clock::time_point started) {
  return std::chrono::duration<double, std::milli>(Clock::now() - started).count();
}

void report(const char *name, std::vector<double> times) {
  if (times.empty()) {
    return;
  }
  std::sort(times.begin(), times.end());
  double total = 0.0;
  for (const double t : times) {
    total += t;
  }
  std::printf("%-28s n %5zu  median %7.3f ms  p90 %7.3f  max %7.3f  mean %7.3f\n", name,
              times.size(), times[times.size() / 2], times[times.size() * 9 / 10], times.back(),
              total / times.size());
}

}  // namespace

int main(int argc, char **argv) {
  const int laps = argc > 1 ? std::atoi(argv[1]) : 6;
  const auto walls = world_sim::room();
  const std::vector<std::array<double, 2>> lap{{3.4, -1.6}, {3.6, 0.6}, {2.6, 1.6},
                                               {0.6, 1.2},  {-0.3, -0.2}, {0.4, -1.6}};
  world_sim::Robot robot;
  robot.start({0.4, -1.6, 0.0}, {0.4, -1.6, 0.0});
  sp::WorldMap world;
  std::vector<double> scans, skipped;
  int images = 0;
  for (int k = 0; k < laps; ++k) {
    world_sim::drive(&robot, lap, 0.5, [&] {
      if (++images % 3) {
        return;
      }
      const sp::Scan scan = robot.look(walls);
      const auto started = Clock::now();
      const sp::MatchReport result = world.add_scan(scan);
      (result.result == sp::MatchReport::Result::kSkipped ? skipped : scans).push_back(ms_since(started));
    });
  }
  const sp::Pose2 pose = world.to_map(robot.odom);
  std::printf("%d laps, %.0f s of driving: %.3f m and %.2f deg from the truth, %zu chunks\n", laps,
              robot.t, std::hypot(pose.x - robot.truth.x, pose.y - robot.truth.y),
              std::remainder(pose.yaw - robot.truth.yaw, 2 * M_PI) * 180 / M_PI, world.chunks());
  report("add_scan (match + draw)", scans);

  // Found again in the saved map: the wide search, the dearest call there is.
  const std::string path = "/tmp/world_bench.swmap";
  world.save(path);
  std::vector<double> wide;
  for (int trial = 0; trial < 20; ++trial) {
    sp::WorldMap again;
    again.load(path);
    world_sim::Robot lost;
    lost.start({robot.truth.x + 0.2, robot.truth.y - 0.15, robot.truth.yaw + 0.2 + 0.3 * trial});
    const sp::Scan scan = lost.look(walls);
    const auto started = Clock::now();
    again.add_scan(scan);
    wide.push_back(ms_since(started));
  }
  report("first scan in a loaded map", wide);

  std::vector<double> whole, saves;
  sp::Occupancy occupancy;
  for (int k = 0; k < 50; ++k) {
    auto started = Clock::now();
    world.occupancy(&occupancy);
    whole.push_back(ms_since(started));
    started = Clock::now();
    world.save(path);
    saves.push_back(ms_since(started));
  }
  report("occupancy (for /map)", whole);
  report("save", saves);
  std::remove(path.c_str());

  // The scan out of a depth image: a floor and a wall 2.2 m ahead, 424 x 240.
  const int width = 424, height = 240;
  const double fx = 215.0, fy = 215.0, cx = 212.0, cy = 120.0;
  sp::HeightProfile profile;
  double t = 0.0;
  std::vector<double> depth_times, scan_times;
  std::vector<float> depth(static_cast<std::size_t>(width) * height);
  for (int image = 0; image < 100; ++image) {
    for (int step = 0; step < 3; ++step) {
      t += 0.02;
      profile.update_state(t, {0.4113, 0.2171, 0.2152, 0.4129}, {0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}, 0.0);
    }
    const auto origin = profile.pose().position;
    const sp::Mount &mount = profile.settings().mount;
    const auto r = sp::rotation(mount.roll_rad, mount.pitch_rad, mount.yaw_rad);
    const double eye[3] = {origin[0] + mount.x_m, origin[1] + mount.y_m, origin[2] + mount.z_m};
    for (int v = 0; v < height; ++v) {
      for (int u = 0; u < width; ++u) {
        const double x = (u - cx) / fx, y = (v - cy) / fy;
        double ray[3];
        for (int i = 0; i < 3; ++i) {
          ray[i] = -x * r[3 * i + 1] - y * r[3 * i + 2] + r[3 * i];
        }
        double best = ray[2] < 0.0 ? -eye[2] / ray[2] : 1e9;
        if (ray[0] > 0.0) {
          best = std::min(best, (2.2 - eye[0]) / ray[0]);
        }
        depth[static_cast<std::size_t>(v) * width + u] = best < 6.0 ? static_cast<float>(best) : 0.0F;
      }
    }
    sp::DepthImage picture;
    picture.data = reinterpret_cast<const std::uint8_t *>(depth.data());
    picture.width = width;
    picture.height = height;
    picture.row_bytes = 4 * width;
    picture.type = sp::DepthImage::Type::kFloat32;
    auto started = Clock::now();
    profile.add_depth(t, picture, fx, fy, cx, cy);
    depth_times.push_back(ms_since(started));
    sp::Scan scan;
    started = Clock::now();
    profile.last_scan(sp::ScanSettings(), &scan);
    scan_times.push_back(ms_since(started));
  }
  report("add_depth (as before)", depth_times);
  report("last_scan", scan_times);

  if (argc > 2) {
    world.occupancy(&occupancy);
    std::FILE *file = std::fopen(argv[2], "wb");
    if (file != nullptr) {
      std::fprintf(file, "P5\n%d %d\n255\n", occupancy.width, occupancy.height);
      for (int j = occupancy.height - 1; j >= 0; --j) {
        for (int i = 0; i < occupancy.width; ++i) {
          const std::int8_t v = occupancy.cells[static_cast<std::size_t>(j) * occupancy.width + i];
          std::fputc(v < 0 ? 128 : v == 0 ? 255 : 0, file);
        }
      }
      std::fclose(file);
    }
  }
  return 0;
}
