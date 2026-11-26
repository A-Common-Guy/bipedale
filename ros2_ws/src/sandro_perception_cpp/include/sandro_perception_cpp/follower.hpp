#pragma once

#include <array>
#include <limits>
#include <vector>

namespace sandro_perception {

// The C++ twin of sandro_perception/follow.py: the nearest thing standing in
// front of the robot, kept track of. Fed with HeightProfile::last_points().

struct FollowSettings {
  double low_m{0.12};
  double high_m{0.45};
  double gate_near_m{0.35};
  double gate_far_m{1.6};
  double gate_half_m{0.35};
  double radius_m{0.30};
  double core_m{0.20};
  double widen_m_s{0.3};
  double widen_max_m{0.6};
  int min_points{25};
  double max_width_m{0.7};
  double blend{0.6};
  double velocity_blend{0.35};
  double max_speed_m_s{2.0};
  double predict_s{0.5};
  double regate_s{0.5};
  double search_s{3.0};
};

struct Target {
  bool valid{false};
  double range{0.0};      // m
  double bearing{0.0};    // rad to the left
  double away{0.0};       // m/s along the line to it
  double age{0.0};        // s since it was last seen
};

class Follower {
public:
  explicit Follower(const FollowSettings &settings = FollowSettings()) : s_(settings) {}

  // One image's points (x y z each, the floor frame), the floor's height under
  // the robot and where the robot is.
  void update(double t, const std::vector<double> &points, double floor, double x, double y,
              double yaw);
  Target target(double t, double x, double y, double yaw) const;

  bool has_place() const { return has_place_; }
  const std::array<double, 2> &place() const { return place_; }
  const std::array<double, 2> &velocity() const { return velocity_; }

private:
  bool track(double t, double c, double sn);

  FollowSettings s_;
  bool has_place_{false};
  std::array<double, 2> place_{0.0, 0.0};
  std::array<double, 2> velocity_{0.0, 0.0};
  double seen_{-std::numeric_limits<double>::infinity()};
  // Scratch, kept between images.
  std::vector<double> standing_x_, standing_y_, ahead_, left_, near_x_, near_y_, sort_;
};

}  // namespace sandro_perception
