// replay TRACE [OUTPUT]: the core fed from a file, for the parity test and the
// benchmark (test/perception_trace.py writes the trace and reads the output; the format
// is described there). Without OUTPUT nothing is written. The time spent in
// each kind of call goes to stdout as one JSON object.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "sandro_perception_cpp/follower.hpp"
#include "sandro_perception_cpp/height_profile.hpp"

namespace sp = sandro_perception;

namespace {

template <typename T>
T read(std::istream &in) {
  T value{};
  in.read(reinterpret_cast<char *>(&value), sizeof(T));
  return value;
}

template <typename T>
void write(std::ostream &out, const T &value) {
  out.write(reinterpret_cast<const char *>(&value), sizeof(T));
}

template <typename T>
void write(std::ostream &out, const std::vector<T> &values) {
  out.write(reinterpret_cast<const char *>(values.data()),
            static_cast<std::streamsize>(values.size() * sizeof(T)));
}

struct Timer {
  std::map<std::string, std::vector<double>> spent;
  std::chrono::steady_clock::time_point started;
  void start() { started = std::chrono::steady_clock::now(); }
  void stop(const std::string &kind) {
    spent[kind].push_back(
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
  }
};

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: replay TRACE [OUTPUT]\n");
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  if (!in || read<std::uint32_t>(in) != 0x52545053U) {     // "SPTR"
    std::fprintf(stderr, "replay: %s is not a trace\n", argv[1]);
    return 2;
  }
  std::ofstream out;
  const bool writing = argc > 2;
  if (writing) {
    out.open(argv[2], std::ios::binary);
  }
  std::vector<double> v(read<std::uint32_t>(in));
  in.read(reinterpret_cast<char *>(v.data()), static_cast<std::streamsize>(8 * v.size()));
  if (v.size() != 58) {
    std::fprintf(stderr, "replay: %zu settings, 58 expected\n", v.size());
    return 2;
  }
  sp::Settings s;
  s.mount = {v[0], v[1], v[2], v[3], v[4], v[5]};
  s.body = {v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13]};
  s.cell_m = v[14];
  s.cells = static_cast<int>(v[15]);
  s.window_ahead_m = v[16];
  s.min_range_m = v[17];
  s.max_range_m = v[18];
  s.stride = static_cast<int>(v[19]);
  s.min_points = static_cast<int>(v[20]);
  s.blend = v[21];
  s.spread = v[22];
  s.confirm_m = v[23];
  s.confirm_s = v[24];
  s.footprint_m = v[25];
  s.max_age_s = v[26];
  s.band_m = {v[27], v[28]};
  s.floor_rate_m_s = v[29];
  s.history_s = v[30];
  s.step_m = v[31];
  s.gap_m = v[32];
  s.slope = v[33];
  s.drop_m = v[34];
  s.void_floor = v[35] != 0.0;
  s.corridor_margin_m = v[36];
  sp::FollowSettings f;
  f.low_m = v[37];
  f.high_m = v[38];
  f.gate_near_m = v[39];
  f.gate_far_m = v[40];
  f.gate_half_m = v[41];
  f.radius_m = v[42];
  f.core_m = v[43];
  f.widen_m_s = v[44];
  f.widen_max_m = v[45];
  f.min_points = static_cast<int>(v[46]);
  f.max_width_m = v[47];
  f.blend = v[48];
  f.velocity_blend = v[49];
  f.max_speed_m_s = v[50];
  f.predict_s = v[51];
  f.regate_s = v[52];
  f.search_s = v[53];
  const std::array<double, 3> offset{v[54], v[55], v[56]};
  const double clear_max = v[57];
  std::vector<double> fan(read<std::uint32_t>(in));
  in.read(reinterpret_cast<char *>(fan.data()), static_cast<std::streamsize>(8 * fan.size()));
  const std::vector<double> straight{0.0};

  sp::HeightProfile profile(s);
  sp::Follower follower(f);
  sp::LocalMap local;
  std::vector<double> free, drops;
  std::vector<std::uint8_t> pixels;
  Timer timer;
  const double nan = std::nan("");

  for (char tag; in.get(tag);) {
    if (tag == 'S') {
      double d[13];
      in.read(reinterpret_cast<char *>(d), sizeof(d));
      timer.start();
      profile.update_state(d[0], {d[1], d[2], d[3], d[4]}, {d[5], d[6]}, {d[7], d[8], d[9], d[10]},
                           d[11], d[12]);
      timer.stop("state");
    } else if (tag == 'D') {
      double d[6];
      in.read(reinterpret_cast<char *>(d), sizeof(d));
      const auto height = read<std::uint32_t>(in), width = read<std::uint32_t>(in);
      const auto type = read<std::uint8_t>(in);
      const std::size_t size = type == 1 ? 2 : 4;
      pixels.resize(static_cast<std::size_t>(height) * width * size);
      in.read(reinterpret_cast<char *>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
      sp::DepthImage image;
      image.data = pixels.data();
      image.width = static_cast<int>(width);
      image.height = static_cast<int>(height);
      image.row_bytes = width * size;
      image.type = type == 1 ? sp::DepthImage::Type::kUint16 : sp::DepthImage::Type::kFloat32;
      timer.start();
      const int refreshed = profile.add_depth(d[0], image, d[1], d[2], d[3], d[4], d[5]);
      timer.stop("depth");
      if (writing) {
        out.put('D');
        write(out, static_cast<std::int32_t>(refreshed));
        write(out, static_cast<std::int32_t>(profile.images()));
      }
    } else if (tag == 'F') {
      const auto t = read<double>(in);
      timer.start();
      const std::vector<double> &points = profile.last_points();
      if (profile.images() > 0) {
        follower.update(t, points, profile.floor_mean(), profile.x(), profile.y(), profile.yaw());
      }
      timer.stop("follow");
    } else if (tag == 'T') {
      const auto t = read<double>(in);
      const sp::Target target = follower.target(t, profile.x(), profile.y(), profile.yaw());
      if (writing) {
        out.put('T');
        write(out, std::vector<double>{target.valid ? 1.0 : 0.0, target.range, target.bearing,
                                       target.away, target.age});
      }
    } else if (tag == 'X') {
      const auto dx = read<double>(in), dy = read<double>(in);
      profile.shift(dx, dy);
    } else if (tag == 'M') {
      // What the node does with the map, five times a second.
      timer.start();
      profile.local_map(&local);
      timer.stop("local_map");
      timer.start();
      profile.clear_fan(fan, local, clear_max, false, &free);
      profile.clear_fan(straight, local, clear_max, true, &drops);
      timer.stop("clear_fan");
      timer.start();
      const sp::Pose pose = profile.pose(offset);
      timer.stop("pose");
      (void)pose;
    } else if (tag == 'Q') {
      const auto t = read<double>(in);
      if (std::isnan(t)) {
        profile.local_map(&local);
      } else {
        profile.local_map(t, &local);
      }
      profile.clear_fan(fan, local, clear_max, false, &free);
      profile.clear_fan(fan, local, clear_max, true, &drops);
      if (!writing) {
        continue;
      }
      out.put('Q');
      write(out, static_cast<std::uint32_t>(s.cells));
      write(out, profile.height());
      write(out, profile.seen());
      write(out, profile.candidate());
      write(out, profile.candidate_seen());
      write(out, profile.key_i());
      write(out, profile.key_j());
      write(out, local.cells);
      write(out, local.corner_x);
      write(out, local.corner_y);
      write(out, free);
      write(out, drops);
      const sp::Pose pose = profile.pose(offset);
      const sp::Pose body = profile.pose();
      write(out, std::vector<double>{pose.position[0], pose.position[1], pose.position[2], pose.roll,
                                     pose.pitch, pose.yaw, body.position[0], body.position[1],
                                     body.position[2], profile.x(), profile.y(), profile.speed(),
                                     profile.floor()[0], profile.floor()[1], profile.time()});
      sp::FloorFit fit;
      if (profile.images() > 0) {
        fit = profile.last_fit();
      }
      write(out, std::vector<double>{fit.valid ? fit.pitch : nan, fit.valid ? fit.roll : nan,
                                     fit.valid ? fit.offset : nan,
                                     fit.valid ? static_cast<double>(fit.points) : nan});
      const std::vector<double> &points = profile.last_points();
      write(out, static_cast<std::uint32_t>(points.size() / 3));
      write(out, points);
    } else {
      std::fprintf(stderr, "replay: unknown record '%c'\n", tag);
      return 2;
    }
  }
  std::printf("{");
  bool first = true;
  for (auto &[kind, samples] : timer.spent) {
    double total = 0.0;
    for (const double sample : samples) {
      total += sample;
    }
    std::sort(samples.begin(), samples.end());
    std::printf("%s\"%s\": {\"calls\": %zu, \"mean_us\": %.4f, \"median_us\": %.4f, \"max_us\": %.4f}",
                first ? "" : ", ", kind.c_str(), samples.size(), 1e6 * total / samples.size(),
                1e6 * samples[samples.size() / 2], 1e6 * samples.back());
    first = false;
  }
  std::printf("}\n");
  return 0;
}
