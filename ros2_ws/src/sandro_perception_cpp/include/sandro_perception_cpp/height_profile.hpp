#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace sandro_perception {

// The C++ twin of sandro_perception/height_profile.py, which stays the
// definition: the same arithmetic in the same order and precision, so that a
// point falls into the same cell and a cell reads the same height
// (test/test_parity.py holds the two against each other). No ROS here.
// profile(), the old terrain profile for the policies, is not ported.

// Sandro's legs and wheels in the body frame (sandro_description, stand keyframe).
struct Body {
  double pivot_z_m{-0.0922};
  double rear_pivot_x_m{-0.0131};   // right inner, left outer
  double front_pivot_x_m{0.0769};   // right outer, left inner
  double base_m{0.09};
  double upper_m{0.08};
  double lower_m{0.13};
  double wheel_radius_m{0.0672};
  double half_track_m{0.152};
};

// The camera's depth origin in the body frame (the IMU's).
struct Mount {
  double x_m{0.11411};
  double y_m{0.0175};
  double z_m{0.00056};
  double pitch_rad{0.349066};       // positive looks down
  double roll_rad{0.0};
  double yaw_rad{0.0};
};

// height_profile.py's Settings, without the profile's layout and shadow.
struct Settings {
  Body body;
  Mount mount;
  double cell_m{0.04};
  int cells{64};
  double window_ahead_m{0.5};
  double min_range_m{0.25};
  double max_range_m{2.5};
  int stride{2};
  int min_points{3};
  double blend{0.6};
  double spread{1.5};
  double confirm_m{0.03};
  double confirm_s{0.4};
  double footprint_m{0.05};
  double max_age_s{8.0};
  std::array<double, 2> band_m{-0.30, 0.45};
  double floor_rate_m_s{0.5};
  double history_s{1.0};
  double step_m{0.05};
  double gap_m{0.6};
  double slope{0.15};
  double drop_m{0.08};
  bool void_floor{true};
  double corridor_margin_m{0.08};
};

// A depth image as it lies in memory: 16-bit (a D435's millimetres) or float.
struct DepthImage {
  enum class Type { kUint16, kFloat32 };
  const std::uint8_t *data{nullptr};
  int width{0};
  int height{0};
  std::size_t row_bytes{0};         // from one row to the next
  Type type{Type::kUint16};
  bool swap_bytes{false};           // 16-bit pixels of the other endianness
  bool zero_non_finite{false};      // float pixels: nan and inf read as no depth
};

// local_map(): cells[i * n + j] along x then y of the floor frame: -1 unknown,
// 0 free, 100 obstacle, 90 the edge of a drop; the corner is cell [0, 0]'s.
struct LocalMap {
  std::vector<std::int8_t> cells;
  int n{0};
  double corner_x{0.0};
  double corner_y{0.0};
};

struct FloorFit {
  bool valid{false};
  double pitch{0.0};
  double roll{0.0};
  double offset{0.0};
  int points{0};
};

struct Pose {
  std::array<double, 3> position{};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

// What one image shows of the walls and furniture around, out to where the
// floor map does not reach: per image column the nearest thing standing in a
// band above the floor, or else how far the floor is seen. The world map
// (world_map.hpp) is made of these. C++ only: height_profile.py has no twin.
struct ScanSettings {
  double max_range_m{4.0};      // horizontal, from the camera
  double low_m{0.07};           // above the floor under the wheels, at the camera
  double rise{0.02};            // and this much more per metre of range (pitch errors)
  double high_m{0.50};          // what the robot passes under is no obstacle
  double floor_m{0.04};         // floor: within this of the floor, plus `rise` per metre
  double bin_m{0.10};
  int min_points{3};            // pixels of one column in one bin
};

struct Scan {
  struct Ray {
    float x, y;                 // the hit, or the end of the clear view, in odom
    float range;                // horizontal, from the camera
    bool hit;
  };
  bool valid{false};
  double t{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};   // the body origin in odom when the image was taken
  double eye_x{0.0}, eye_y{0.0};     // the camera there
  std::vector<Ray> rays;
};

// (x toward the outer pivot, y down from the pivot line) of the axle; false
// when the angles do not close the five-bar.
bool leg_forward_kinematics(double theta_inner, double theta_outer, const Body &body,
                            double *x, double *y);
// (roll, pitch, yaw) of a body-to-world quaternion (x, y, z, w).
std::array<double, 3> euler(const std::array<double, 4> &quaternion_xyzw);
// Body to world, ZYX, row by row.
std::array<double, 9> rotation(double roll, double pitch, double yaw);

class HeightProfile {
public:
  explicit HeightProfile(const Settings &settings = Settings());

  // One sample of the robot's state. joints: right inner, right outer, left
  // inner, left outer (rad); wheel_velocity: right, left (rad/s, positive
  // rolling forward); the IMU's attitude and its gyro's y and z.
  void update_state(double t, const std::array<double, 4> &joints,
                    const std::array<double, 2> &wheel_velocity,
                    const std::array<double, 4> &quaternion_xyzw, double pitch_rate,
                    double yaw_rate = 0.0);
  // One depth image taken at time t, in metres times `scale`. Returns how many
  // floor cells it refreshed.
  int add_depth(double t, const DepthImage &image, double fx, double fy, double cx, double cy,
                double scale = 1.0);
  // The map's window around the robot at time t (the last state's when
  // omitted), into `out` (reused between calls).
  void local_map(LocalMap *out) const;
  void local_map(double t, LocalMap *out) const;
  // The free distance along each heading (rad to the left of the robot's own)
  // in `local`; drops_only: to the first edge of a drop.
  void clear_fan(const std::vector<double> &angles_rad, const LocalMap &local, double max_m,
                 bool drops_only, std::vector<double> *out);
  // The pose of the point at `offset_m` in the body frame.
  Pose pose(const std::array<double, 3> &offset_m = {0.0, 0.0, 0.0}) const;
  // The points of the last image that went into the map, x y z each, in the
  // floor frame; empty before the first.
  const std::vector<double> &last_points();
  // A plane through the floor points of the last image 0.6-1.6 m ahead.
  FloorFit last_fit();
  // The last image given to add_depth as a scan; false when there is none.
  bool last_scan(const ScanSettings &settings, Scan *out);

  const Settings &settings() const { return s_; }
  bool has_time() const { return has_time_; }
  double time() const { return time_; }
  double x() const { return x_; }
  double y() const { return y_; }
  double yaw() const { return yaw_; }
  double speed() const { return speed_; }
  double yaw_rate() const { return yaw_rate_; }
  const std::array<double, 2> &floor() const { return floor_; }
  double floor_mean() const { return (floor_[0] + floor_[1]) / 2.0; }
  int images() const { return images_; }
  // The odometry moved by hand (a test's "the odometry has run long").
  void shift(double dx, double dy) { x_ += dx; y_ += dy; }

  // The map's slots, [a * cells + b], for the parity test.
  const std::vector<float> &height() const { return height_; }
  const std::vector<double> &seen() const { return seen_; }
  const std::vector<float> &candidate() const { return candidate_; }
  const std::vector<double> &candidate_seen() const { return candidate_seen_; }
  const std::vector<std::int64_t> &key_i() const { return key_i_; }
  const std::vector<std::int64_t> &key_j() const { return key_j_; }

private:
  using Point = std::array<double, 3>;
  struct Frame {
    std::array<double, 9> r;
    Point right, left;      // the axles turned into the floor frame
    double x, y;            // the body origin there
  };
  struct Sample {
    double t, x, y, z, roll, pitch, yaw;
  };
  struct Origin {
    double x, y, z;
    std::array<double, 9> r;
  };

  Frame frame(const Point &right, const Point &left) const;
  Origin origin() const;
  bool pose_at(double t, Origin *out) const;
  void floor_under(const std::array<std::array<double, 2>, 2> &wheels, double t,
                   std::array<double, 2> *height, std::array<bool, 2> *known) const;
  void prepare_rays(int rows, int columns, double fx, double fy, double cx, double cy);

  Settings s_;
  int n_;
  std::vector<float> height_;
  std::vector<double> seen_;
  std::vector<float> candidate_;
  std::vector<double> candidate_seen_;
  std::vector<std::int64_t> key_i_, key_j_;
  double x_{0.0}, y_{0.0}, yaw_{0.0}, roll_{0.0}, pitch_{0.0};
  std::array<double, 2> floor_{0.0, 0.0};
  std::array<Point, 2> axles_;
  bool has_time_{false};
  double time_{0.0};
  double speed_{0.0}, yaw_rate_{0.0};
  std::deque<Sample> history_;
  int images_{0};

  // add_depth's rays (body frame, per metre of depth) and scratch arrays.
  struct RayKey {
    int rows{0}, columns{0};
    double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
    bool operator==(const RayKey &o) const {
      return rows == o.rows && columns == o.columns && fx == o.fx && fy == o.fy && cx == o.cx &&
             cy == o.cy;
    }
  };
  RayKey ray_key_;
  std::vector<float> ray_x_, ray_y_, ray_z_;
  std::vector<float> depth_;
  std::vector<std::int32_t> count_;
  std::vector<double> total_, squares_, top_;
  std::vector<std::int32_t> touched_;

  // Of the last image put into the map.
  struct Kept {
    bool valid{false};
    std::vector<double> cell_x, cell_y, up;
    double cell{0.0};
    std::int64_t first_i{0}, first_j{0};
    double reference{0.0};
    Point origin{};
    std::array<double, 9> r{};
  };
  Kept kept_, scratch_;
  std::vector<double> points_;
  bool points_ready_{false};
  FloorFit fit_;
  bool fit_ready_{true};

  // The last image's pose and size, for last_scan().
  bool scan_ready_{false};
  double scan_t_{0.0}, scan_reference_{0.0};
  Origin scan_pose_{};
  int scan_rows_{0}, scan_columns_{0};
  std::vector<std::int32_t> scan_count_, scan_floor_;
  std::vector<float> scan_sum_x_, scan_sum_y_;

  // local_map's and clear_fan's tables.
  mutable std::vector<double> step_;
  mutable std::array<double, 5> step_key_{};
  mutable std::vector<std::uint8_t> known_, obstacle_, drop_;
  mutable std::vector<float> window_;
  std::array<double, 4> fan_key_{};
  std::vector<double> along_, across_;
};

}  // namespace sandro_perception
