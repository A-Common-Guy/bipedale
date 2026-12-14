#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <atomic>
#include <thread>

#include <std_srvs/srv/trigger.hpp>

#include "sandro_perception_cpp/follower.hpp"
#include "sandro_perception_cpp/height_profile.hpp"
#include "sandro_perception_cpp/world_map.hpp"

namespace sandro_perception {

// sandro_perception/node.py in C++: the same node name, parameters, topics,
// messages, QoS and diagnostics, so that either runs under the same launch
// files and parameter files. An executable (height_profile) and a component.
class HeightProfileNode : public rclcpp::Node {
public:
  explicit HeightProfileNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~HeightProfileNode() override;

private:
  // Where the node's time goes: per part, the time spent since the last report.
  struct Load {
    using Clock = std::chrono::steady_clock;
    Load();
    void add(const std::string &part, Clock::time_point started);
    void tick();
    void report(std::vector<std::pair<std::string, double>> *values);
    std::vector<std::pair<std::string, double>> spent;
    Clock::time_point since;
    double cpu{0.0};
    int ticks{0};
    bool ticked{false};
    Clock::time_point last_tick;
    double gap{0.0};
  };

  void on_timer();
  void on_depth(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
  void on_diagnostics();
  void publish_odometry(std::int32_t sec, std::uint32_t nanosec);
  void publish_local_map(std::int32_t sec, std::uint32_t nanosec);
  void publish_hints();
  void publish_preview(const DepthImage &image, double stamp);
  void update_world(double stamp);
  void publish_world();
  bool save_world(bool wait);

  std::unique_ptr<HeightProfile> profile_;
  std::unique_ptr<Follower> follower_;
  std::string odom_frame_, base_frame_;
  std::array<double, 3> base_in_imu_{};
  double clear_max_{2.0};
  std::vector<double> fan_;
  std::size_t fan_ahead_{0};
  double imu_roll_offset_{0.0};
  double preview_period_{0.0};
  int preview_stride_{4};
  double preview_next_{0.0};
  bool has_intrinsics_{false};
  std::array<double, 4> intrinsics_{};
  int odom_every_{0}, map_every_{0};
  bool publish_tf_{true};
  long tick_{0};

  // The newest sample of the two fast topics: their subscriptions are in a
  // callback group no executor spins, a take per 50 Hz tick hands it over.
  rclcpp::CallbackGroup::SharedPtr sampled_group_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  sensor_msgs::msg::JointState joints_;
  sensor_msgs::msg::Imu imu_;
  bool has_joints_{false}, has_imu_{false};
  std::vector<std::string> names_;
  std::array<std::size_t, 6> index_{};
  bool has_index_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr preview_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_map_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr clear_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr drive_hints_;
  rclcpp::TimerBase::SharedPtr state_timer_, diagnostics_timer_;

  // Built once, refilled for each publication.
  nav_msgs::msg::Odometry odom_message_;
  tf2_msgs::msg::TFMessage tf_message_;
  nav_msgs::msg::OccupancyGrid grid_;
  std_msgs::msg::Float32MultiArray hints_message_;
  LocalMap local_;
  std::vector<double> free_, drops_;

  // The map that stays (world_map.hpp), C++ node only: /map, map -> odom.
  std::unique_ptr<WorldMap> world_;
  ScanSettings scan_settings_;
  Scan scan_;
  std::string map_frame_, world_file_;
  double scan_period_{0.2}, scan_next_{0.0};
  double world_publish_period_{2.0}, autosave_period_{30.0};
  std::chrono::steady_clock::time_point world_published_at_{}, world_saved_at_{};
  std::uint64_t world_published_{0}, world_saved_{0};
  std::thread world_writer_;
  std::atomic<bool> world_writing_{false}, world_write_failed_{false};
  MatchReport world_report_;
  int world_matched_{0}, world_new_{0}, world_disagreed_{0};
  double world_ms_{0.0};
  Occupancy occupancy_;
  nav_msgs::msg::OccupancyGrid world_grid_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr world_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_, clear_service_;

  Load load_;
  bool has_hints_{false};
  double drop_ahead_{0.0};
  double clear_ahead_{0.0};
  bool has_counts_{false};
  double cells_known_{0.0}, cells_obstacle_{0.0}, cells_drop_{0.0}, cells_{0.0};
  std::vector<double> depth_stamps_;
  double refreshed_{0.0}, process_ms_{0.0}, image_age_ms_{0.0};
  bool clock_warned_{false}, encoding_warned_{false};
};

}  // namespace sandro_perception
