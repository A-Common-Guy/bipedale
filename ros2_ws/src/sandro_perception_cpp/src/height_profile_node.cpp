#include "sandro_perception_cpp/height_profile_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>

#include <rclcpp_components/register_node_macro.hpp>

namespace sandro_perception {

namespace {

constexpr double kStateHz = 50.0;   // joint states and IMU into the odometry
const char *const kLegs[4] = {"right_motor_inner", "right_motor_outer", "left_motor_inner",
                              "left_motor_outer"};
const char *const kWheels[2] = {"right_wheel", "left_wheel"};

double process_seconds() {
  timespec spec{};
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &spec);
  return static_cast<double>(spec.tv_sec) + 1e-9 * static_cast<double>(spec.tv_nsec);
}

double seconds_since(const std::chrono::steady_clock::time_point started) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
}

double degrees(const double radians) { return radians * (180.0 / M_PI); }

// Python's f"{value:.4g}".
std::string four_digits(const double value) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.4g", value);
  return text;
}

}  // namespace

HeightProfileNode::Load::Load() : since(Clock::now()), cpu(process_seconds()) {}

void HeightProfileNode::Load::add(const std::string &part, const Clock::time_point started) {
  const double took = seconds_since(started);
  for (auto &entry : spent) {
    if (entry.first == part) {
      entry.second += took;
      return;
    }
  }
  spent.emplace_back(part, took);
}

void HeightProfileNode::Load::tick() {
  const auto now = Clock::now();
  if (ticked) {
    gap = std::max(gap, std::chrono::duration<double>(now - last_tick).count());
  }
  ticked = true;
  last_tick = now;
  ++ticks;
}

void HeightProfileNode::Load::report(std::vector<std::pair<std::string, double>> *values) {
  const auto now = Clock::now();
  const double cpu_now = process_seconds();
  const double elapsed = std::max(std::chrono::duration<double>(now - since).count(), 1e-6);
  for (auto &entry : spent) {
    values->emplace_back("load_" + entry.first + "_pct", 100.0 * entry.second / elapsed);
    entry.second = 0.0;
  }
  // Every thread of the process, the middleware's included: what is not in
  // the parts above is receiving and decoding messages.
  values->emplace_back("cpu_pct", 100.0 * (cpu_now - cpu) / elapsed);
  values->emplace_back("tick_hz", ticks / elapsed);
  values->emplace_back("tick_gap_ms", 1e3 * gap);
  since = now;
  cpu = cpu_now;
  ticks = 0;
  gap = 0.0;
}

HeightProfileNode::HeightProfileNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("height_profile", options) {
  const auto number = [this](const char *name, const double fallback) {
    return declare_parameter<double>(name, fallback);
  };
  const auto text = [this](const char *name, const char *fallback) {
    return declare_parameter<std::string>(name, fallback);
  };
  Settings settings;
  const Settings defaults;
  Mount &mount = settings.mount;
  mount.x_m = number("mount.x_m", mount.x_m);
  mount.y_m = number("mount.y_m", mount.y_m);
  mount.z_m = number("mount.z_m", mount.z_m);
  mount.pitch_rad = number("mount.pitch_rad", mount.pitch_rad);
  mount.roll_rad = number("mount.roll_rad", mount.roll_rad);
  mount.yaw_rad = number("mount.yaw_rad", mount.yaw_rad);
  settings.cell_m = number("map.cell_m", defaults.cell_m);
  settings.max_range_m = number("depth.max_range_m", defaults.max_range_m);
  settings.min_range_m = number("depth.min_range_m", defaults.min_range_m);
  settings.stride = static_cast<int>(declare_parameter<int>("depth.stride", defaults.stride));
  settings.max_age_s = number("map.max_age_s", defaults.max_age_s);
  settings.step_m = number("local_map.step_m", defaults.step_m);
  settings.gap_m = number("local_map.gap_m", defaults.gap_m);
  settings.slope = number("local_map.slope", defaults.slope);
  settings.corridor_margin_m = number("local_map.corridor_margin_m", defaults.corridor_margin_m);
  settings.drop_m = number("local_map.drop_m", defaults.drop_m);
  settings.void_floor = declare_parameter<bool>("local_map.void_floor", defaults.void_floor);
  profile_ = std::make_unique<HeightProfile>(settings);
  // Something to follow (follower.cpp): what stands in front of the robot, kept track of.
  FollowSettings follow;
  follow.gate_far_m = number("follow.gate_far_m", follow.gate_far_m);
  follow.gate_half_m = number("follow.gate_half_m", follow.gate_half_m);
  follow.max_width_m = number("follow.max_width_m", follow.max_width_m);
  follow.search_s = number("follow.search_s", follow.search_s);
  if (declare_parameter<bool>("follow.enable", true)) {
    follower_ = std::make_unique<Follower>(follow);
  }
  // Odometry: the pose of base_frame (base_in_imu_m: its origin in the IMU's
  // frame, the inverse of the URDF's imu_mount) in odom_frame.
  odom_frame_ = text("odom.frame", "odom");
  base_frame_ = text("odom.base_frame", "base_link");
  const auto base =
      declare_parameter<std::vector<double>>("odom.base_in_imu_m", {0.027, 0.0, -0.070});
  if (base.size() != 3) {
    throw std::invalid_argument("odom.base_in_imu_m takes three numbers");
  }
  base_in_imu_ = {base[0], base[1], base[2]};
  clear_max_ = number("local_map.clear_max_m", 2.0);
  const auto fan_deg = declare_parameter<std::vector<double>>(
      "local_map.fan_deg", {-60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 180.0});
  for (const double angle : fan_deg) {
    fan_.push_back(angle * (M_PI / 180.0));
  }
  if (std::find(fan_.begin(), fan_.end(), 0.0) == fan_.end()) {
    fan_.push_back(0.0);
  }
  fan_ahead_ = static_cast<std::size_t>(std::find(fan_.begin(), fan_.end(), 0.0) - fan_.begin());
  clear_ahead_ = std::numeric_limits<double>::quiet_NaN();
  // The IMU's roll when the body is level, as tasks.roll.imu_offset_rad of the controllers.
  imu_roll_offset_ = number("imu.roll_offset_rad", 0.0);
  const double preview_hz = number("preview.hz", 3.0);
  preview_period_ = preview_hz > 0.0 ? 1.0 / preview_hz : std::numeric_limits<double>::infinity();
  preview_stride_ = std::max(1, static_cast<int>(declare_parameter<int>("preview.stride", 4)));

  // The fast topics, a queue of one each: the middleware keeps the newest
  // sample, no executor is woken for them.
  sampled_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions sampled;
  sampled.callback_group = sampled_group_;
  const rclcpp::QoS newest = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      text("topics.joint_states", "/joint_states"), newest,
      [](sensor_msgs::msg::JointState::ConstSharedPtr) {}, sampled);
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      text("topics.imu", "/imu_broadcaster/imu"), newest,
      [](sensor_msgs::msg::Imu::ConstSharedPtr) {}, sampled);
  const std::string depth_topic = text("topics.depth", "/camera/camera/depth/image_rect_raw");
  depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr &msg) { on_depth(msg); });
  info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      text("topics.camera_info", "/camera/camera/depth/camera_info"), rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr &msg) {
        intrinsics_ = {msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
        has_intrinsics_ = true;
      });
  diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 5);
  preview_ = create_publisher<sensor_msgs::msg::Image>("~/depth_preview", 2);
  const double odom_hz = number("odom.publish_hz", 25.0);
  const double map_hz = number("local_map.publish_hz", 5.0);
  odom_every_ = odom_hz > 0.0 ? std::max(1, static_cast<int>(std::nearbyint(kStateHz / odom_hz))) : 0;
  map_every_ = map_hz > 0.0 ? std::max(1, static_cast<int>(std::nearbyint(kStateHz / map_hz))) : 0;
  odom_ = create_publisher<nav_msgs::msg::Odometry>(text("topics.odom", "/odom"), 10);
  publish_tf_ = declare_parameter<bool>("odom.publish_tf", true);
  if (publish_tf_) {
    tf_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);     // as tf2_ros broadcasts
  }
  odom_message_.header.frame_id = odom_frame_;
  odom_message_.child_frame_id = base_frame_;
  tf_message_.transforms.resize(1);
  tf_message_.transforms[0].header.frame_id = odom_frame_;
  tf_message_.transforms[0].child_frame_id = base_frame_;
  // The map that stays: the walls around, out to world.scan.max_range_m, in a
  // frame the odometry's drift does not move (world_map.hpp).
  if (declare_parameter<bool>("world.enable", true)) {
    WorldSettings world;
    world.cell_m = number("world.cell_m", world.cell_m);
    world.far_m = number("world.draw_range_m", world.far_m);
    world.depth_noise = number("world.depth_noise", world.depth_noise);
    world.drift_m2_per_m = number("world.drift.m2_per_m", world.drift_m2_per_m);
    world.drift_rad2_per_m = number("world.drift.rad2_per_m", world.drift_rad2_per_m);
    world.drift_rad2_per_rad = number("world.drift.rad2_per_rad", world.drift_rad2_per_rad);
    world.drift_rad2_per_s = number("world.drift.rad2_per_s", world.drift_rad2_per_s);
    scan_settings_.max_range_m = number("world.scan.max_range_m", scan_settings_.max_range_m);
    scan_settings_.low_m = number("world.scan.low_m", scan_settings_.low_m);
    scan_settings_.high_m = number("world.scan.high_m", scan_settings_.high_m);
    scan_settings_.rise = number("world.scan.rise", scan_settings_.rise);
    const double scan_hz = number("world.scan.hz", 5.0);
    scan_period_ = 1.0 / std::max(scan_hz, 0.1);
    const double publish_hz = number("world.publish_hz", 0.5);
    world_publish_period_ = publish_hz > 0.0 ? 1.0 / publish_hz : -1.0;
    autosave_period_ = number("world.autosave_s", 30.0);
    map_frame_ = text("world.frame", "map");
    world_file_ = text("world.file", "");
    world_ = std::make_unique<WorldMap>(world);
    if (!world_file_.empty()) {
      if (world_->load(world_file_, number("world.start_sigma_m", 0.35),
                       number("world.start_sigma_rad", 0.3))) {
        RCLCPP_INFO(get_logger(), "world map: %zu chunks from %s; finding the robot in it",
                    world_->chunks(), world_file_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "world map: none at %s yet, starting an empty one",
                    world_file_.c_str());
      }
      world_saved_ = world_->revision();
    }
    world_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        text("topics.map", "/map"), rclcpp::QoS(1).reliable().transient_local());
    world_grid_.header.frame_id = map_frame_;
    world_grid_.info.origin.orientation.w = 1.0;
    save_service_ = create_service<std_srvs::srv::Trigger>(
        "~/save_map", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = save_world(true);
          response->message = world_file_.empty() ? "world.file is not set" : world_file_;
        });
    clear_service_ = create_service<std_srvs::srv::Trigger>(
        "~/clear_map", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                              std_srvs::srv::Trigger::Response::SharedPtr response) {
          world_->clear();
          response->success = true;
          response->message = "the map starts again from here";
        });
    if (tf_) {
      tf_message_.transforms.resize(2);
      tf_message_.transforms[1].header.frame_id = map_frame_;
      tf_message_.transforms[1].child_frame_id = odom_frame_;
      tf_message_.transforms[1].transform.rotation.w = 1.0;
    }
    world_published_at_ = world_saved_at_ = std::chrono::steady_clock::now();
  }
  local_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>(text("topics.local_map", "/local_map"), 1);
  clear_ = create_publisher<std_msgs::msg::Float32>(text("topics.clear_ahead", "/clear_ahead"), 5);
  drive_hints_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      text("topics.drive_hints", "/drive_hints"), 5);
  state_timer_ = create_timer(std::chrono::duration<double>(1.0 / kStateHz), [this] { on_timer(); });
  diagnostics_timer_ = create_timer(std::chrono::milliseconds(500), [this] { on_diagnostics(); });
  RCLCPP_INFO(get_logger(),
              "odometry %s -> %s; local map from %s; camera %g m ahead of the IMU, pitched %.1f deg "
              "down (C++ node)",
              odom_frame_.c_str(), base_frame_.c_str(), depth_topic.c_str(), mount.x_m,
              degrees(mount.pitch_rad));
}

HeightProfileNode::~HeightProfileNode() {
  if (world_ && world_->revision() != world_saved_) {
    save_world(true);
  } else if (world_writer_.joinable()) {
    world_writer_.join();
  }
}

// The map to its file. The bytes are taken here; the disk is another thread's
// business unless `wait` (an SD card can take 0.2 s, eight odometry periods).
bool HeightProfileNode::save_world(const bool wait) {
  if (!world_ || world_file_.empty()) {
    return false;
  }
  world_saved_at_ = std::chrono::steady_clock::now();
  if (world_writing_.load() && !wait) {
    return true;                      // the last one is still being written: next time
  }
  if (world_writer_.joinable()) {
    world_writer_.join();
  }
  if (world_write_failed_.exchange(false)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 60000, "world map: cannot write %s",
                         world_file_.c_str());
  }
  auto bytes = std::make_shared<std::string>();
  world_->serialize(bytes.get());
  world_saved_ = world_->revision();
  if (wait) {
    return WorldMap::write(world_file_, *bytes);
  }
  world_writing_.store(true);
  world_writer_ = std::thread([this, bytes, path = world_file_] {
    if (!WorldMap::write(path, *bytes)) {
      world_write_failed_.store(true);
    }
    world_writing_.store(false);
  });
  return true;
}

// The last image as a scan into the world map, world.scan.hz times a second.
void HeightProfileNode::update_world(const double stamp) {
  if (stamp < scan_next_ && stamp > scan_next_ - 2.0 * scan_period_) {
    return;
  }
  scan_next_ = stamp + scan_period_ - 0.02;
  const auto started = Load::Clock::now();
  if (profile_->last_scan(scan_settings_, &scan_)) {
    world_report_ = world_->add_scan(scan_);
    world_matched_ += world_report_.result == MatchReport::Result::kMatched;
    world_new_ += world_report_.result == MatchReport::Result::kNew;
    world_disagreed_ += world_report_.result == MatchReport::Result::kDisagreed;
  }
  world_ms_ = 1e3 * seconds_since(started);
  load_.add("world", started);
}

void HeightProfileNode::publish_world() {
  const auto now_steady = std::chrono::steady_clock::now();
  if (!world_file_.empty() && autosave_period_ > 0.0 && world_->revision() != world_saved_ &&
      std::chrono::duration<double>(now_steady - world_saved_at_).count() >= autosave_period_) {
    const auto started = Load::Clock::now();
    save_world(false);
    load_.add("world", started);
  }
  if (world_publish_period_ <= 0.0 || world_->revision() == world_published_ ||
      std::chrono::duration<double>(now_steady - world_published_at_).count() < world_publish_period_) {
    return;
  }
  const auto started = Load::Clock::now();
  world_published_ = world_->revision();
  world_published_at_ = now_steady;
  world_->occupancy(&occupancy_);
  world_grid_.header.stamp = now();
  world_grid_.info.map_load_time = world_grid_.header.stamp;
  world_grid_.info.resolution = static_cast<float>(occupancy_.cell_m);
  world_grid_.info.width = static_cast<std::uint32_t>(occupancy_.width);
  world_grid_.info.height = static_cast<std::uint32_t>(occupancy_.height);
  world_grid_.info.origin.position.x = occupancy_.origin_x;
  world_grid_.info.origin.position.y = occupancy_.origin_y;
  world_grid_.data = occupancy_.cells;
  world_publisher_->publish(world_grid_);
  load_.add("world", started);
}

void HeightProfileNode::on_timer() {
  auto started = Load::Clock::now();
  load_.tick();
  rclcpp::MessageInfo info;
  has_joints_ = joint_subscription_->take(joints_, info) || has_joints_;
  has_imu_ = imu_subscription_->take(imu_, info) || has_imu_;
  if (!has_joints_ || !has_imu_) {
    return;
  }
  if (joints_.name != names_) {
    names_ = joints_.name;
    has_index_ = true;
    for (std::size_t k = 0; k < 6; ++k) {
      const auto at = std::find(names_.begin(), names_.end(), k < 4 ? kLegs[k] : kWheels[k - 4]);
      if (at == names_.end()) {
        has_index_ = false;
        break;
      }
      index_[k] = static_cast<std::size_t>(at - names_.begin());
    }
  }
  if (!has_index_ || joints_.position.size() < names_.size() ||
      joints_.velocity.size() < names_.size()) {
    return;
  }
  const auto &q = imu_.orientation;
  if (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0) {
    return;
  }
  // Take the mounting roll out of the attitude: rotate by -offset about the body's x.
  const double half = -0.5 * imu_roll_offset_;
  const double c = std::cos(half), s = std::sin(half);
  const std::array<double, 4> attitude{q.x * c + q.w * s, q.y * c + q.z * s, q.z * c - q.y * s,
                                       q.w * c - q.x * s};
  const std::int32_t sec = joints_.header.stamp.sec;
  const std::uint32_t nanosec = joints_.header.stamp.nanosec;
  const auto &position = joints_.position;
  const auto &velocity = joints_.velocity;
  profile_->update_state(
      sec + nanosec * 1e-9,
      {position[index_[0]], position[index_[1]], position[index_[2]], position[index_[3]]},
      {velocity[index_[4]], velocity[index_[5]]}, attitude, imu_.angular_velocity.y,
      imu_.angular_velocity.z);
  ++tick_;
  load_.add("state", started);
  if (odom_every_ && tick_ % odom_every_ == 0) {
    started = Load::Clock::now();
    publish_odometry(sec, nanosec);
    load_.add("odom", started);
  }
  if (map_every_ && tick_ % map_every_ == 0) {
    started = Load::Clock::now();
    publish_local_map(sec, nanosec);
    load_.add("map", started);
  }
}

void HeightProfileNode::publish_odometry(const std::int32_t sec, const std::uint32_t nanosec) {
  const Pose pose = profile_->pose(base_in_imu_);
  auto &odom = odom_message_;
  odom.header.stamp.sec = sec;
  odom.header.stamp.nanosec = nanosec;
  odom.pose.pose.position.x = pose.position[0];
  odom.pose.pose.position.y = pose.position[1];
  odom.pose.pose.position.z = pose.position[2];
  // (x, y, z, w) of the ZYX angles.
  const double cr = std::cos(pose.roll / 2), sr = std::sin(pose.roll / 2);
  const double cp = std::cos(pose.pitch / 2), sp = std::sin(pose.pitch / 2);
  const double cy = std::cos(pose.yaw / 2), sy = std::sin(pose.yaw / 2);
  auto &o = odom.pose.pose.orientation;
  o.x = sr * cp * cy - cr * sp * sy;
  o.y = cr * sp * cy + sr * cp * sy;
  o.z = cr * cp * sy - sr * sp * cy;
  o.w = cr * cp * cy + sr * sp * sy;
  // In the base frame: the axle midpoint's speed along the heading, the gyro's rates.
  odom.twist.twist.linear.x = profile_->speed();
  odom.twist.twist.angular = imu_.angular_velocity;
  odom_->publish(odom);
  if (tf_) {
    auto &transform = tf_message_.transforms[0];
    transform.header.stamp = odom.header.stamp;
    transform.transform.translation.x = pose.position[0];
    transform.transform.translation.y = pose.position[1];
    transform.transform.translation.z = pose.position[2];
    transform.transform.rotation = o;
    if (world_) {
      const Pose2 &correction = world_->correction();
      auto &lift = tf_message_.transforms[1];
      lift.header.stamp = odom.header.stamp;
      lift.transform.translation.x = correction.x;
      lift.transform.translation.y = correction.y;
      lift.transform.rotation.z = std::sin(correction.yaw / 2);
      lift.transform.rotation.w = std::cos(correction.yaw / 2);
    }
    tf_->publish(tf_message_);
  }
}

void HeightProfileNode::publish_local_map(const std::int32_t sec, const std::uint32_t nanosec) {
  profile_->local_map(&local_);
  profile_->clear_fan(fan_, local_, clear_max_, false, &free_);
  clear_ahead_ = free_[fan_ahead_];
  static const std::vector<double> straight{0.0};
  profile_->clear_fan(straight, local_, clear_max_, true, &drops_);
  drop_ahead_ = drops_[0];
  has_hints_ = true;
  publish_hints();
  cells_known_ = cells_obstacle_ = cells_drop_ = 0.0;
  for (const std::int8_t cell : local_.cells) {
    cells_known_ += cell >= 0;
    cells_obstacle_ += cell == 100;
    cells_drop_ += cell == 90;
  }
  cells_ = static_cast<double>(local_.cells.size());
  has_counts_ = true;
  std_msgs::msg::Float32 clear;
  clear.data = static_cast<float>(clear_ahead_);
  clear_->publish(clear);
  if (local_map_->get_subscription_count() == 0) {
    return;
  }
  const int n = local_.n;
  auto &grid = grid_;
  grid.header.stamp.sec = sec;
  grid.header.stamp.nanosec = nanosec;
  grid.header.frame_id = odom_frame_;
  grid.info.resolution = static_cast<float>(profile_->settings().cell_m);
  grid.info.width = static_cast<std::uint32_t>(n);
  grid.info.height = static_cast<std::uint32_t>(n);
  grid.info.origin.position.x = local_.corner_x;
  grid.info.origin.position.y = local_.corner_y;
  // The floor under the wheels, for a viewer that draws the map in 3D.
  grid.info.origin.position.z = profile_->floor_mean();
  grid.info.origin.orientation.w = 1.0;
  // Row-major with x along a row: the transpose of cells[along x, along y].
  grid.data.resize(local_.cells.size());
  for (int j = 0; j < n; ++j) {
    for (int i = 0; i < n; ++i) {
      grid.data[static_cast<std::size_t>(j) * n + i] = local_.cells[static_cast<std::size_t>(i) * n + j];
    }
  }
  local_map_->publish(grid);
}

void HeightProfileNode::publish_hints() {
  if (!has_hints_ || !profile_->has_time()) {
    return;
  }
  auto &data = hints_message_.data;
  data.clear();
  data.push_back(static_cast<float>(drop_ahead_));
  Target target;
  if (follower_) {
    target = follower_->target(profile_->time(), profile_->x(), profile_->y(), profile_->yaw());
  }
  if (target.valid) {
    data.push_back(static_cast<float>(target.range));
    data.push_back(static_cast<float>(target.bearing));
    data.push_back(static_cast<float>(target.away));
    data.push_back(static_cast<float>(target.age));
  } else {
    data.insert(data.end(), 4, std::numeric_limits<float>::quiet_NaN());
  }
  for (std::size_t k = 0; k < fan_.size(); ++k) {
    data.push_back(static_cast<float>(fan_[k]));
    data.push_back(static_cast<float>(free_[k]));
  }
  drive_hints_->publish(hints_message_);
}

void HeightProfileNode::on_depth(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
  if (!has_intrinsics_ || !profile_->has_time()) {
    return;
  }
  const auto entered = Load::Clock::now();
  DepthImage image;
  double scale = 0.0;
  std::size_t pixel = 0;
  if (msg->encoding == "16UC1" || msg->encoding == "mono16") {
    image.type = DepthImage::Type::kUint16;
    const std::uint16_t one = 1;
    const bool host_big = *reinterpret_cast<const std::uint8_t *>(&one) == 0;
    image.swap_bytes = (msg->is_bigendian != 0) != host_big;
    scale = 1e-3;
    pixel = 2;
  } else if (msg->encoding == "32FC1") {
    image.type = DepthImage::Type::kFloat32;
    image.zero_non_finite = true;
    scale = 1.0;
    pixel = 4;
  }
  if (pixel == 0 || msg->step < pixel * msg->width ||
      msg->data.size() < static_cast<std::size_t>(msg->step) * msg->height) {
    if (!encoding_warned_) {
      encoding_warned_ = true;
      RCLCPP_ERROR(get_logger(), "depth encoding %s is not 16UC1 or 32FC1 (or the image is short)",
                   msg->encoding.c_str());
    }
    return;
  }
  image.data = msg->data.data();
  image.width = static_cast<int>(msg->width);
  image.height = static_cast<int>(msg->height);
  image.row_bytes = msg->step;
  double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  double age = profile_->time() - stamp;
  if (!(-0.2 < age && age < 0.5)) {
    // The camera's clock is not the controller manager's: assume a usual latency.
    if (!clock_warned_) {
      clock_warned_ = true;
      RCLCPP_WARN(get_logger(),
                  "depth stamps are %+.2f s from the joint states': using arrival time minus 50 ms",
                  age);
    }
    stamp = profile_->time() - 0.05;
    age = 0.05;
  }
  const auto started = Load::Clock::now();
  const int images = profile_->images();
  refreshed_ = profile_->add_depth(stamp, image, intrinsics_[0], intrinsics_[1], intrinsics_[2],
                                   intrinsics_[3], scale);
  if (follower_ && profile_->images() != images) {
    // The points this image put into the map: the target's are among them.
    follower_->update(stamp, profile_->last_points(), profile_->floor_mean(), profile_->x(),
                      profile_->y(), profile_->yaw());
    publish_hints();
  }
  process_ms_ = 1e3 * seconds_since(started);
  image_age_ms_ = 1e3 * age;
  if (world_) {
    update_world(stamp);
  }
  depth_stamps_.erase(std::remove_if(depth_stamps_.begin(), depth_stamps_.end(),
                                     [stamp](const double t) { return !(t > stamp - 2.0); }),
                      depth_stamps_.end());
  depth_stamps_.push_back(stamp);
  if (stamp >= preview_next_) {
    preview_next_ = stamp + preview_period_;
    publish_preview(image, stamp);
  }
  load_.add("depth", entered);
}

// Every preview.stride-th pixel as 16UC1 millimetres, stamped as the image
// was used, with the small image's intrinsics in frame_id ("fx fy cx cy").
void HeightProfileNode::publish_preview(const DepthImage &image, const double stamp) {
  const int stride = preview_stride_;
  sensor_msgs::msg::Image small;
  small.height = static_cast<std::uint32_t>((image.height + stride - 1) / stride);
  small.width = static_cast<std::uint32_t>((image.width + stride - 1) / stride);
  small.encoding = "16UC1";
  small.is_bigendian = 0;
  small.step = 2 * small.width;
  small.data.resize(static_cast<std::size_t>(small.step) * small.height);
  std::size_t at = 0;
  for (std::uint32_t row = 0; row < small.height; ++row) {
    const std::uint8_t *line = image.data + static_cast<std::size_t>(row) * stride * image.row_bytes;
    for (std::uint32_t column = 0; column < small.width; ++column, at += 2) {
      std::uint16_t value;
      if (image.type == DepthImage::Type::kUint16) {
        std::memcpy(&value, line + 2 * static_cast<std::size_t>(column) * stride, 2);
        if (image.swap_bytes) {
          value = static_cast<std::uint16_t>((value >> 8) | (value << 8));
        }
      } else {
        float metres;
        std::memcpy(&metres, line + 4 * static_cast<std::size_t>(column) * stride, 4);
        if (!std::isfinite(metres)) {
          metres = 0.0F;
        }
        value = static_cast<std::uint16_t>(
            std::min(std::max(std::nearbyint(metres * 1000.0F), 0.0F), 65535.0F));
      }
      small.data[at] = static_cast<std::uint8_t>(value & 0xFF);
      small.data[at + 1] = static_cast<std::uint8_t>(value >> 8);
    }
  }
  small.header.stamp.sec = static_cast<std::int32_t>(stamp);
  small.header.stamp.nanosec =
      static_cast<std::uint32_t>((stamp - static_cast<double>(small.header.stamp.sec)) * 1e9);
  char text[96];
  std::snprintf(text, sizeof(text), "%.4f %.4f %.4f %.4f", intrinsics_[0] / stride,
                intrinsics_[1] / stride, intrinsics_[2] / stride, intrinsics_[3] / stride);
  small.header.frame_id = text;
  preview_->publish(small);
}

void HeightProfileNode::on_diagnostics() {
  std::vector<std::pair<std::string, double>> values;
  const double depth_hz =
      static_cast<double>(std::max<std::size_t>(depth_stamps_.size(), 1) - 1) / 2.0;
  values.emplace_back("state", profile_->has_time() ? 1.0 : 0.0);
  values.emplace_back("depth_hz", depth_hz);
  values.emplace_back("image_age_ms", image_age_ms_);
  values.emplace_back("process_ms", process_ms_);
  values.emplace_back("cells_refreshed", refreshed_);
  load_.report(&values);
  if (profile_->has_time()) {
    const Pose pose = profile_->pose(base_in_imu_);
    values.emplace_back("odom_x_m", pose.position[0]);
    values.emplace_back("odom_y_m", pose.position[1]);
    values.emplace_back("odom_yaw_deg", degrees(pose.yaw));
    values.emplace_back("speed_m_s", profile_->speed());
    if (std::isfinite(clear_ahead_)) {
      values.emplace_back("clear_ahead_m", clear_ahead_);
    }
    if (follower_) {
      const Target target =
          follower_->target(profile_->time(), profile_->x(), profile_->y(), profile_->yaw());
      if (target.valid) {
        values.emplace_back("target_range_m", target.range);
        values.emplace_back("target_bearing_deg", degrees(target.bearing));
        values.emplace_back("target_speed_m_s", target.away);
        values.emplace_back("target_age_s", target.age);
      }
    }
    if (has_counts_) {
      values.emplace_back("cells_known", cells_known_);
      values.emplace_back("cells_obstacle", cells_obstacle_);
      values.emplace_back("cells_drop", cells_drop_);
      values.emplace_back("cells", cells_);
      values.emplace_back("drop_ahead_m", drop_ahead_);
    }
  }
  if (world_) {
    publish_world();
    // Where the robot is in the map, and how the last scans sat on it.
    const Pose pose = profile_->pose(base_in_imu_);
    const Pose2 in_map = world_->to_map({pose.position[0], pose.position[1], pose.yaw});
    const Pose2 &correction = world_->correction();
    const auto &covariance = world_->covariance();
    values.emplace_back("map_x_m", in_map.x);
    values.emplace_back("map_y_m", in_map.y);
    values.emplace_back("map_yaw_deg", degrees(in_map.yaw));
    values.emplace_back("map_odom_x_m", correction.x);
    values.emplace_back("map_odom_y_m", correction.y);
    values.emplace_back("map_odom_yaw_deg", degrees(correction.yaw));
    values.emplace_back("map_sigma_m", std::sqrt(std::max(covariance[0], covariance[4])));
    values.emplace_back("map_sigma_deg", degrees(std::sqrt(covariance[8])));
    values.emplace_back("map_localized", world_->localized() ? 1.0 : 0.0);
    values.emplace_back("map_matched", world_matched_);
    values.emplace_back("map_new", world_new_);
    values.emplace_back("map_disagreed", world_disagreed_);
    values.emplace_back("map_hits", world_report_.hits);
    values.emplace_back("map_inliers", world_report_.inliers);
    values.emplace_back("map_chunks", static_cast<double>(world_->chunks()));
    values.emplace_back("map_ms", world_ms_);
    world_matched_ = world_new_ = world_disagreed_ = 0;
  }
  if (profile_->images() > 0) {
    const FloorFit fit = profile_->last_fit();
    if (fit.valid) {
      // Standing on a flat floor these are the mount's errors: add
      // floor_pitch_deg to mount.pitch_rad (in radians) to zero it.
      values.emplace_back("floor_pitch_deg", degrees(fit.pitch));
      values.emplace_back("floor_roll_deg", degrees(fit.roll));
      values.emplace_back("floor_offset_mm", 1e3 * fit.offset);
    }
  }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.status.resize(1);
  auto &status = message.status[0];
  status.name = "height_profile";
  status.hardware_id = "d435";
  const bool fresh = depth_hz > 5.0;
  status.level = fresh ? diagnostic_msgs::msg::DiagnosticStatus::OK
                       : diagnostic_msgs::msg::DiagnosticStatus::WARN;
  status.message = fresh ? "running" : "no depth images: odometry only";
  status.values.reserve(values.size());
  for (const auto &[key, value] : values) {
    diagnostic_msgs::msg::KeyValue pair;
    pair.key = key;
    pair.value = four_digits(value);
    status.values.push_back(std::move(pair));
  }
  message.header.stamp = now();
  diagnostics_->publish(message);
}

}  // namespace sandro_perception

RCLCPP_COMPONENTS_REGISTER_NODE(sandro_perception::HeightProfileNode)
