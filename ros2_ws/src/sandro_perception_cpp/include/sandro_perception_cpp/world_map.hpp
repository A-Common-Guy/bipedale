#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "sandro_perception_cpp/height_profile.hpp"

namespace sandro_perception {

// The map that stays: where the walls and the furniture are, in a frame
// (`map`) that does not drift, and where the robot is in it. No ROS here.
//
// Each scan (HeightProfile::last_scan: per image column the nearest thing
// standing above the floor, out to 4 m) is first laid on the map made so far
// to find where the robot must be for the two to agree, then added to it.
// The wheel odometry carries the pose between scans and says how far it can
// have gone wrong since the last agreement (a covariance); the match is
// searched that far and no further, and counts only along the directions the
// scan can tell: before one bare wall the pose along the wall stays the
// odometry's. What comes out is the correction map -> odom.
//
// The map is one grid (no pose graph): a drift that grew while the robot saw
// nothing it knew is closed in the pose when it comes back, not smoothed out
// of what was drawn meanwhile. And the grid is redrawn by what is matched to
// it: with an odometry that always errs the same way (3 % long, driven round
// one room for a quarter of an hour) the whole map crept 0.2 m. Submaps that
// are closed and no longer drawn on are the cure, not done yet.

struct Pose2 {
  double x{0.0}, y{0.0}, yaw{0.0};
};

// a then b: the pose b, given in the frame a, in a's parent frame.
Pose2 compose(const Pose2 &a, const Pose2 &b);
Pose2 inverse(const Pose2 &a);

struct WorldSettings {
  double cell_m{0.05};
  // A cell's evidence, in steps: a hit adds, a ray passing through takes
  // away, within [low, high]. Occupied from `occupied` up, free below `free`.
  int hit{20};
  int miss{-3};
  int low{-40};
  int high{80};
  int occupied{30};
  int free{-8};
  int firm{60};                 // a wall this sure is not redrawn a cell to the side
  double far_m{3.0};            // hits beyond this are matched but not drawn (depth noise)
  double depth_noise{0.007};    // a hit's range error, m per m^2 (stereo depth)
  // Matching.
  double sigma_m{0.08};         // a hit's distance to the map's nearest wall, one sigma
  double reach_m{0.40};         // beyond this a hit has no wall: an outlier, at a fixed price
  double unknown_m{0.15};       // a hit on ground never seen costs as if this far: it tells nothing
  double information{0.10};     // hits are not independent: this much of each
  double inlier_m{0.12};
  int min_points{25};           // hits near the map's walls, to accept a match
  double min_agree{0.30};       // of the hits that fall on known ground: the rest is what
                                // has changed there (someone standing in the room)
  int min_map_cells{20};        // occupied cells in reach, to try at all
  // The search window: three sigma of the pose, within these.
  double window_min_m{0.10}, window_max_m{1.2};
  double window_min_rad{0.035}, window_max_rad{0.6};
  double wide_m{0.35};          // a window wider than this must agree better
  double wide_agree{0.70};
  int wide_points{50};
  int max_poses{60000};         // of the coarse search
  int coarse_points{90};
  // How the odometry goes wrong: variances added per metre, radian and second.
  double drift_m2_per_m{0.001};
  double drift_rad2_per_m{2e-5};        // the heading is the IMU's, not the wheels'
  double drift_rad2_per_rad{1e-4};
  double drift_rad2_per_s{4e-6};
  // A scan is used when the robot has moved this far or after this long.
  double every_m{0.05}, every_rad{0.03}, every_s{1.0};
};

struct MatchReport {
  enum class Result {
    kSkipped,       // the robot has not moved
    kNew,           // nothing known in view: added as the odometry says
    kMatched,       // agreed with the map: pose corrected, scan added
    kDisagreed,     // known ground in view, no agreement: not added
  };
  Result result{Result::kSkipped};
  int hits{0};
  int known{0};                 // hits on ground the map knows
  int inliers{0};
  double window_m{0.0}, window_rad{0.0};
  int poses{0};
  Pose2 shift;                  // the pose's change by this match, in the map
};

struct Occupancy {
  int width{0}, height{0};      // cells along x, y
  double origin_x{0.0}, origin_y{0.0};
  double cell_m{0.05};
  std::vector<std::int8_t> cells;   // [y * width + x]: -1 unknown, 0 free, 100 occupied
};

class WorldMap {
public:
  explicit WorldMap(const WorldSettings &settings = WorldSettings());

  // One scan: carries the pose on by the odometry, matches, adds.
  MatchReport add_scan(const Scan &scan);

  // map -> odom, and the pose of something given in odom.
  const Pose2 &correction() const { return correction_; }
  Pose2 to_map(const Pose2 &in_odom) const { return compose(correction_, in_odom); }
  // The pose's covariance in the map (x, y, yaw), row by row.
  const std::array<double, 9> &covariance() const { return covariance_; }
  // False from load() or relocalize() until a scan has agreed with the map:
  // nothing is added meanwhile.
  bool localized() const { return localized_; }
  int lost_scans() const { return disagreed_; }

  // The robot is at `pose` in the map, give or take (one sigma), while its
  // odometry says `in_odom`.
  void relocalize(const Pose2 &pose, const Pose2 &in_odom, double sigma_m, double sigma_rad);
  void clear();

  // The whole map, or the part within `margin_m` of a box.
  void occupancy(Occupancy *out) const;
  std::size_t chunks() const { return chunks_.size(); }
  std::size_t occupied_cells() const;
  std::uint64_t revision() const { return revision_; }
  std::int8_t value(double x, double y) const;      // kUnknown where never seen

  // The map with the robot's last pose in it. load() leaves the pose there,
  // a little unsure (sigma), for the first scans to settle.
  bool save(const std::string &path) const;
  // The same in two steps, for a caller that must not wait for the disk: the
  // file's bytes (fast), and their writing (an SD card takes up to 0.2 s).
  void serialize(std::string *out) const;
  static bool write(const std::string &path, const std::string &bytes);
  bool load(const std::string &path, double sigma_m = 0.35, double sigma_rad = 0.3);

  const WorldSettings &settings() const { return s_; }
  static constexpr std::int8_t kUnknown = -128;
  static constexpr int kChunk = 64;

private:
  struct Chunk {
    std::array<std::int8_t, kChunk * kChunk> cells;
  };
  static std::int64_t key(std::int64_t cx, std::int64_t cy) {
    return cx * 4294967296LL + (cy & 0xffffffffLL);
  }
  static std::int64_t key_x(std::int64_t k) {
    return (k - (k & 0xffffffffLL)) / 4294967296LL;
  }
  static std::int64_t key_y(std::int64_t k) { return static_cast<std::int32_t>(k & 0xffffffffLL); }
  const Chunk *find(std::int64_t cx, std::int64_t cy) const;
  Chunk *make(std::int64_t cx, std::int64_t cy);
  std::int8_t at(std::int64_t ix, std::int64_t iy) const;
  void predict(const Pose2 &odom, double t);
  bool match(const Scan &scan, const Pose2 &prior, Pose2 *pose, MatchReport *report);
  void integrate(const Scan &scan, const Pose2 &correction);

  WorldSettings s_;
  std::unordered_map<std::int64_t, std::unique_ptr<Chunk>> chunks_;
  mutable const Chunk *last_chunk_{nullptr};
  mutable std::int64_t last_key_{0};
  mutable bool has_last_{false};
  Pose2 correction_;
  std::array<double, 9> covariance_{};
  bool localized_{true};
  int disagreed_{0};
  std::uint64_t revision_{0};
  bool has_odom_{false};
  Pose2 odom_, used_;
  double odom_t_{0.0}, used_t_{0.0};
  bool has_used_{false};
  Pose2 last_pose_;             // in the map, for save()
  bool pending_{false};         // load(): the pose waits for the first odometry
  double pending_sigma_m_{0.0}, pending_sigma_rad_{0.0};

  // Scratch.
  std::vector<float> distance_, field_, blur_;
  std::vector<std::int8_t> window_;
  std::vector<std::uint8_t> mark_;
  std::vector<float> body_x_, body_y_, weight_, coarse_weight_, normal_x_, normal_y_;
  std::vector<std::int32_t> cell_x_, cell_y_;
};

}  // namespace sandro_perception
