#include "preprocess/preprocess_node.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>

#include <pcl_conversions/pcl_conversions.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace
{
builtin_interfaces::msg::Time toStamp(double t)
{
  builtin_interfaces::msg::Time s;
  const double sec = std::floor(t);
  s.sec = static_cast<int32_t>(sec);
  s.nanosec = static_cast<uint32_t>(std::llround((t - sec) * 1e9));
  if (s.nanosec >= 1000000000u) {
    s.sec += 1;
    s.nanosec -= 1000000000u;
  }
  return s;
}

sensor_msgs::msg::PointCloud2 toPointCloud(
  const pcl::PointCloud<pcl::PointXYZ> &cloud, double stamp)
{
  sensor_msgs::msg::PointCloud2 result;
  pcl::toROSMsg(cloud, result);
  result.header.frame_id = "map";
  result.header.stamp = toStamp(stamp);
  return result;
}
}  // namespace

PreprocessNode::PreprocessNode()
: Node("preprocess_node")
{
  robot_name_ = declare_parameter<std::string>("robot_name", "ddmr");
  world_ = declare_parameter<std::string>("world", "winding_room");
  const double offset_z = declare_parameter<double>("lidar_offset_z", 0.49);
  pose_buffer_s_ = declare_parameter<double>("pose_buffer_s", 3.0);
  max_wait_s_ = declare_parameter<double>("max_wait_s", 0.25);
  max_interp_gap_s_ = declare_parameter<double>("max_interp_gap_s", 0.1);
  tf_period_s_ = declare_parameter<double>("tf_period_s", 0.01);
  hold_pose_ = declare_parameter<bool>("hold_pose", false);
  publish_separate_outputs_ = declare_parameter<bool>("publish_separate_outputs", false);

  // virtual lidar
  const std::string boxes_file = declare_parameter<std::string>("boxes_file", "");
  const double rate_hz = declare_parameter<double>("scan_rate_hz", 5.0);
  const double points_per_second =
    declare_parameter<double>("points_per_second", 320000.0);
  const double v_min_deg = declare_parameter<double>("v_min_deg", -45.0);
  const double v_max_deg = declare_parameter<double>("v_max_deg", 45.0);
  const double jitter_deg = declare_parameter<double>("angular_jitter_deg", 0.0);
  jitter_rad_ = jitter_deg * M_PI / 180.0;
  min_range_ = static_cast<float>(declare_parameter<double>("min_range", 0.3));
  max_range_ = static_cast<float>(declare_parameter<double>("max_range", 20.0));
  range_noise_std_ = declare_parameter<double>("range_noise_std", 0.0);

  scan_mode_ = declare_parameter<std::string>("scan_mode", "lidar");
  scan_pattern_ = declare_parameter<std::string>("scan_pattern", "zigzag");
  const double az_min_deg = declare_parameter<double>("az_min_deg", -180.0);
  const double az_max_deg = declare_parameter<double>("az_max_deg", 180.0);
  const double mount_pitch_deg = declare_parameter<double>("mount_pitch_deg", 0.0);
  const double h_resolution_deg = declare_parameter<double>("h_resolution_deg", 0.2);
  const double v_resolution_deg = declare_parameter<double>("v_resolution_deg", 1.0);
  range_quant_ = declare_parameter<double>("range_quantization", 0.0);
  dropout_prob_ = declare_parameter<double>("dropout_prob", 0.0);
  grid_spacing_ = declare_parameter<double>("grid_spacing", 0.15);
  grid_lattice_ = declare_parameter<std::string>("grid_lattice", "hex");
  const double grid_radius_param = declare_parameter<double>("grid_radius", 0.0);
  grid_spin_ = declare_parameter<std::string>("grid_spin", "golden");
  grid_jitter_ = declare_parameter<double>("grid_jitter", 0.0);
  rosette_f1_hz_ = declare_parameter<double>("rosette_f1_hz", 120.0);
  rosette_f2_hz_ = declare_parameter<double>("rosette_f2_hz", -194.164);
  const double rosette_half_angle_deg =
    declare_parameter<double>("rosette_half_angle_deg", 135.0);

  remove_box_ = declare_parameter<std::string>("remove_box", "");
  disappear_after_ = declare_parameter<int>("disappear_after", -1);
  const auto waypoints =
    declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
  trigger_radius_ = declare_parameter<double>("trigger_radius", 0.3);
  rng_.seed(static_cast<uint32_t>(declare_parameter<int>("seed", 1)));
  noise_enabled_ = declare_parameter<bool>("noise_enabled", true);
  mid360_channels_ = declare_parameter<int>("mid360_channels", 4);
  mid360_revs_per_frame_ = declare_parameter<double>("mid360_revs_per_frame", 6.0);
  mid360_el_cycles_ = declare_parameter<double>("mid360_el_cycles", 1.0);
  mid360_ring_tilt_rad_ =
    declare_parameter<double>("mid360_ring_tilt_deg", 3.0) * M_PI / 180.0;
  if (!noise_enabled_) {
    range_noise_std_ = 0.0;
    jitter_rad_ = 0.0;
    range_quant_ = 0.0;
    dropout_prob_ = 0.0;
    grid_jitter_ = 0.0;
  }

  if (rate_hz <= 0.0 || points_per_second <= 0.0 || v_max_deg <= v_min_deg ||
    jitter_deg < 0.0)
  {
    throw std::invalid_argument(
            "scan_rate_hz and points_per_second must be positive, v_max_deg > v_min_deg");
  }
  if (trigger_radius_ < 0.0) {
    throw std::invalid_argument("trigger_radius must be non-negative");
  }
  if (scan_mode_ != "lidar" && scan_mode_ != "grid") {
    throw std::invalid_argument("scan_mode must be 'lidar' or 'grid'");
  }
  if (scan_pattern_ != "zigzag" && scan_pattern_ != "raster" &&
    scan_pattern_ != "rosette" && scan_pattern_ != "mid360")
  {
    throw std::invalid_argument(
      "scan_pattern must be 'zigzag', 'raster', 'rosette' or 'mid360'");
  }
  if (mid360_channels_ < 1 || mid360_revs_per_frame_ <= 0.0 || mid360_el_cycles_ <= 0.0) {
    throw std::invalid_argument(
      "mid360_channels >= 1, mid360_revs_per_frame > 0, mid360_el_cycles > 0");
  }
  if (rosette_f1_hz_ == 0.0 || rosette_f2_hz_ == 0.0 ||
    rosette_half_angle_deg <= 0.0 || rosette_half_angle_deg > 180.0)
  {
    throw std::invalid_argument(
      "rosette_f1_hz/f2_hz must be non-zero, rosette_half_angle_deg in (0, 180]");
  }
  if (az_max_deg <= az_min_deg || az_min_deg < -180.0 || az_max_deg > 180.0) {
    throw std::invalid_argument("azimuth window must satisfy -180 <= az_min < az_max <= 180");
  }
  if (grid_spacing_ <= 0.0) {
    throw std::invalid_argument("grid_spacing must be positive");
  }
  if (h_resolution_deg <= 0.0 || v_resolution_deg <= 0.0) {
    throw std::invalid_argument("h_resolution_deg and v_resolution_deg must be positive");
  }
  if (grid_lattice_ != "hex" && grid_lattice_ != "square") {
    throw std::invalid_argument("grid_lattice must be 'hex' or 'square'");
  }
  if (grid_spin_ != "golden" && grid_spin_ != "random" && grid_spin_ != "fixed") {
    throw std::invalid_argument("grid_spin must be 'golden', 'random', or 'fixed'");
  }
  if (range_quant_ < 0.0 || dropout_prob_ < 0.0 || dropout_prob_ > 1.0 ||
    grid_jitter_ < 0.0)
  {
    throw std::invalid_argument(
      "range_quantization and grid_jitter must be non-negative, dropout_prob in [0, 1]");
  }
  if (waypoints.size() % 2 != 0) {
    throw std::invalid_argument("waypoints must be x,y pairs");
  }
  for (size_t i = 0; i + 1 < waypoints.size(); i += 2) {
    wps_.emplace_back(waypoints[i], waypoints[i + 1]);
  }
  loadBoxes(boxes_file);
  event_pub_ = create_publisher<std_msgs::msg::String>("/mission/events", 10);
  if (!remove_box_.empty()) {
    const bool found = std::any_of(
      boxes_.begin(), boxes_.end(),
      [&](const Box & b) {return b.name == remove_box_;});
    if (!found) {
      throw std::runtime_error("remove_box '" + remove_box_ + "' not in boxes file");
    }
    if (disappear_after_ < 0) {
      RCLCPP_WARN(
        get_logger(), "remove_box set but disappear_after < 0: wall never disappears.");
    } else if (static_cast<std::size_t>(disappear_after_) >= wps_.size()) {
      throw std::invalid_argument("disappear_after is beyond the last waypoint");
    }
  }
  scan_period_s_ = 1.0 / rate_hz;
  az_min_rad_ = az_min_deg * M_PI / 180.0;
  az_max_rad_ = az_max_deg * M_PI / 180.0;
  h_res_rad_ = h_resolution_deg * M_PI / 180.0;
  v_res_rad_ = v_resolution_deg * M_PI / 180.0;
  rosette_half_angle_rad_ = rosette_half_angle_deg * M_PI / 180.0;
  const double pitch_rad = mount_pitch_deg * M_PI / 180.0;
  mount_R_ = Eigen::AngleAxisf(
    static_cast<float>(pitch_rad), Eigen::Vector3f::UnitY()).toRotationMatrix();
  grid_radius_ = grid_radius_param <= 0.0 ?
    max_range_ : std::min(grid_radius_param, static_cast<double>(max_range_));
  configurePattern(points_per_second, rate_hz, v_min_deg, v_max_deg);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  lidar_offset_ << 0.0f, 0.0f, static_cast<float>(offset_z);

  processed_scan_pub_ = create_publisher<preprocess::msg::ProcessedScan>(
    "/mapping/processed_scan", rclcpp::SensorDataQoS());
  if (publish_separate_outputs_) {
    global_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/mapping/global_cloud", rclcpp::QoS(10));
    global_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/mapping/global_pose", rclcpp::QoS(10));
  }

  gz_node_.Subscribe(
    "/world/" + world_ + "/dynamic_pose/info", &PreprocessNode::poseCallback, this);

  process_timer_ = create_wall_timer(
    std::chrono::milliseconds(5), std::bind(&PreprocessNode::processPending, this));

  RCLCPP_INFO(
    get_logger(),
    "Virtual lidar for '%s': %zu boxes, %.1f Hz, range [%.2f, %.1f] m, noise %.3f m.",
    robot_name_.c_str(), boxes_.size(), rate_hz, min_range_, max_range_, range_noise_std_);
  if (scan_pattern_ == "rosette") {
    RCLCPP_INFO(
      get_logger(), "Scan: %zu rays/frame, pattern=rosette, half-angle %.1f deg",
      points_per_frame_, rosette_half_angle_rad_ * 180.0 / M_PI);
  } else if (scan_pattern_ == "mid360") {
    RCLCPP_INFO(
      get_logger(), "Scan: %zu rays/frame, pattern=mid360, %d channels, %.1f revs/frame",
      points_per_frame_, mid360_channels_, mid360_revs_per_frame_);
  } else {
    RCLCPP_INFO(
      get_logger(),
      "Scan: %zu rays/frame, vertical [%.1f, %.1f] deg, %.3f elevation cycles/frame",
      points_per_frame_, v_min_deg, v_max_deg, el_cycles_per_frame_);
  }
  RCLCPP_INFO(
    get_logger(), "Separate global cloud/pose topics: %s",
    publish_separate_outputs_ ? "enabled" : "disabled");
}

// ---------------------------------------------------------------------------
// World geometry and ray table
// ---------------------------------------------------------------------------
void PreprocessNode::loadBoxes(const std::string &path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open boxes_file '" + path + "'");
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    Box b;
    float v[15];
    if (!(ss >> b.name)) {
      continue;
    }
    for (float &x : v) {
      ss >> x;
    }
    if (ss.fail()) {
      RCLCPP_WARN(get_logger(), "Skipping malformed box line: %s", line.c_str());
      continue;
    }
    b.c = Eigen::Vector3f(v[0], v[1], v[2]);
    Eigen::Matrix3f R;
    R << v[3], v[4], v[5],
      v[6], v[7], v[8],
      v[9], v[10], v[11];
    b.Rt = R.transpose();
    b.h = Eigen::Vector3f(v[12], v[13], v[14]);
    boxes_.push_back(b);
  }
  if (boxes_.empty()) {
    throw std::runtime_error("no boxes loaded from '" + path + "'");
  }
}

void PreprocessNode::configurePattern(
  double points_per_second, double rate_hz, double v_min_deg, double v_max_deg)
{
  v_min_rad_ = v_min_deg * M_PI / 180.0;
  v_max_rad_ = v_max_deg * M_PI / 180.0;

  if (scan_pattern_ == "raster" && scan_mode_ == "lidar") {
    raster_n_el_ = static_cast<size_t>(std::floor(
      (v_max_rad_ - v_min_rad_) / v_res_rad_) + 1.0);
    raster_n_az_ = static_cast<size_t>(std::llround(
      (az_max_rad_ - az_min_rad_) / h_res_rad_));
    raster_n_az_ = std::max<size_t>(1, raster_n_az_);
    points_per_frame_ = raster_n_az_ * raster_n_el_;
  } else {
    points_per_frame_ = std::max<size_t>(
      1, static_cast<size_t>(std::llround(points_per_second / rate_hz)));

    // Equal horizontal/elevation spacing gives this many zigzag traverses per frame.
    const double vfov_deg = v_max_deg - v_min_deg;
    const double traverses = std::sqrt(
      static_cast<double>(points_per_frame_) * 360.0 / vfov_deg);
    // The irrational fraction shifts the pattern between frames.
    el_cycles_per_frame_ = std::floor(0.5 * traverses) + (std::sqrt(2.0) - 1.0);
  }
}

// ---------------------------------------------------------------------------
// Gazebo pose -> buffer (stamped with Gazebo's own sim time)
// ---------------------------------------------------------------------------
void PreprocessNode::poseCallback(const gz::msgs::Pose_V &msg)
{
  for (int i = 0; i < msg.pose_size(); ++i) {
    const auto &pose = msg.pose(i);
    if (pose.name() != robot_name_) {
      continue;
    }

    PoseSample s;
    s.t = msg.has_header() ?
      msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9 :
      this->now().seconds();      // fallback (approximate)
    s.p = Eigen::Vector3f(pose.position().x(), pose.position().y(), pose.position().z());
    s.q = Eigen::Quaternionf(
      pose.orientation().w(), pose.orientation().x(),
      pose.orientation().y(), pose.orientation().z());
    s.q.normalize();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!pose_buf_.empty() && s.t < pose_buf_.back().t - 1.0) {
        pose_buf_.clear();        // simulation restarted
      }
      if (pose_buf_.empty()) {
        origin_x_ = s.p.x();
        origin_y_ = s.p.y();
      }
      if (pose_buf_.empty() || s.t > pose_buf_.back().t) {
        pose_buf_.push_back(s);
      }
      while (!pose_buf_.empty() && pose_buf_.front().t < s.t - pose_buffer_s_) {
        pose_buf_.pop_front();
      }
    }
    if (s.t - last_tf_t_ >= tf_period_s_ || s.t < last_tf_t_) {
      publishTF(s);
      last_tf_t_ = s.t;
    }
    break;
  }
}

void PreprocessNode::advanceMission(double lx, double ly, double stamp)
{
  if (wps_.empty() || mission_complete_) {
    return;
  }
  const auto & w = wps_[next_wp_];
  if (std::hypot(lx - w.first, ly - w.second) > trigger_radius_) {
    return;
  }

  const int reached = static_cast<int>(next_wp_);
  if (!wall_removed_ && !remove_box_.empty() && reached == disappear_after_) {
    wall_removed_ = true;
    {
      gz::msgs::Entity req;
      req.set_name(remove_box_);
      req.set_type(gz::msgs::Entity::MODEL);
      gz::msgs::Boolean rep;
      bool ok = false;
      const bool executed =
        gz_node_.Request("/world/" + world_ + "/remove", req, 1000, rep, ok);
      if (!executed || !ok || !rep.data()) {
        RCLCPP_WARN(get_logger(), "Gazebo did not remove model '%s'.", remove_box_.c_str());
      }
    }
    RCLCPP_INFO(
      get_logger(), "Waypoint %d reached at t=%.3f: wall '%s' removed",
      reached, stamp, remove_box_.c_str());
    publishEvent("wall_removed waypoint=" + std::to_string(reached), stamp);
  }

  if (++next_wp_ >= wps_.size()) {
    mission_complete_ = true;
    RCLCPP_INFO(get_logger(), "Mission complete at t=%.3f (stop the bag now)", stamp);
    publishEvent("mission_complete", stamp);
  }
}

void PreprocessNode::publishEvent(const std::string & text, double stamp)
{
  std_msgs::msg::String m;
  m.data = text + " t=" + std::to_string(stamp);
  event_pub_->publish(m);
}

void PreprocessNode::publishTF(const PoseSample &s)
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = toStamp(s.t);
  tf.header.frame_id = "map";
  tf.child_frame_id = "base_link";
  tf.transform.translation.x = s.p.x();
  tf.transform.translation.y = s.p.y();
  tf.transform.translation.z = s.p.z();
  tf.transform.rotation.x = s.q.x();
  tf.transform.rotation.y = s.q.y();
  tf.transform.rotation.z = s.q.z();
  tf.transform.rotation.w = s.q.w();
  tf_broadcaster_->sendTransform(tf);
}

// ---------------------------------------------------------------------------
// Scan scheduling: stamps are exact multiples of the scan period in sim time
// ---------------------------------------------------------------------------
void PreprocessNode::scheduleScans()
{
  const double now = get_clock()->now().seconds();
  if (now < last_now_ - 1.0) {          // simulation restarted
    next_scan_k_ = -1;
    pending_.clear();
  }
  last_now_ = now;

  if (pose_buf_.empty()) {
    return;
  }
  if (now <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "No /clock received yet (sim time is 0).");
  }
  if (next_scan_k_ < 0) {
    next_scan_k_ = static_cast<int64_t>(std::ceil(pose_buf_.back().t / scan_period_s_));
  }
  while (static_cast<double>(next_scan_k_) * scan_period_s_ <= now) {
    pending_.push_back(
      {static_cast<double>(next_scan_k_) * scan_period_s_, std::chrono::steady_clock::now()});
    ++next_scan_k_;
  }
  while (pending_.size() > 50) {
    pending_.pop_front();
    ++n_dropped_;
  }
}

// Pose at time ts: interpolated between the two bracketing samples, or held (hold_pose_).
bool PreprocessNode::lookupPose(double ts, PoseSample &out, bool &held) const
{
  held = false;
  if (pose_buf_.empty() || ts < pose_buf_.front().t) {
    return false;
  }
  auto it = std::lower_bound(
    pose_buf_.begin(), pose_buf_.end(), ts,
    [](const PoseSample & s, double v) {return s.t < v;});

  if (it == pose_buf_.end()) {
    out = pose_buf_.back();
    held = true;
    return true;
  }
  if (it->t == ts || it == pose_buf_.begin()) {
    out = *it;
    return true;
  }
  if (hold_pose_) {
    out = *(it - 1);      // latest sample before the stamp
    return true;
  }

  const PoseSample & a = *(it - 1);
  const PoseSample & b = *it;
  const double gap = b.t - a.t;
  if (gap > max_interp_gap_s_) {
    out = a;              // Gazebo publishes only changed poses: robot stood still, then moved.
    return true;
  }
  const float alpha = static_cast<float>((ts - a.t) / gap);
  out.t = ts;
  out.p = a.p + alpha * (b.p - a.p);
  out.q = a.q.slerp(alpha, b.q);
  return true;
}

void PreprocessNode::processPending()
{
  struct Ready
  {
    double stamp;
    PoseSample pose;
    double origin_x;
    double origin_y;
  };
  std::vector<Ready> ready;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    scheduleScans();
    const auto now = std::chrono::steady_clock::now();
    while (!pending_.empty()) {
      const double stamp = pending_.front().stamp;
      const bool have_newer = !pose_buf_.empty() && pose_buf_.back().t >= stamp;
      const bool timed_out =
        std::chrono::duration<double>(now - pending_.front().created).count() > max_wait_s_;
      if (!have_newer && !timed_out) {
        break;    // wait for a pose at or after the scan stamp
      }
      PoseSample ps;
      bool held = false;
      if (lookupPose(stamp, ps, held)) {
        if (held) {
          ++n_held_;
        }
        ready.push_back({stamp, ps, origin_x_, origin_y_});
      } else {
        ++n_dropped_;
      }
      pending_.pop_front();
    }
  }

  for (auto & r : ready) {
    const Eigen::Vector3f & pos = r.pose.p;
    const Eigen::Quaternionf & q = r.pose.q;

    const auto output = castScan(r.stamp, pos, q);

    const Eigen::Vector3f sensor = pos + q * lidar_offset_;
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = output.header.stamp;
    pose.pose.position.x = sensor.x();
    pose.pose.position.y = sensor.y();
    pose.pose.position.z = sensor.z();
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();

    preprocess::msg::ProcessedScan processed;
    processed.header = output.header;
    processed.source_frame_id = source_frame_id_++;
    processed.cloud = output;
    processed.robot_pose = pose;
    processed.wall_removed = wall_removed_;
    processed.mission_complete = mission_complete_;
    processed_scan_pub_->publish(processed);
    if (publish_separate_outputs_) {
      global_cloud_pub_->publish(output);
      global_pose_pub_->publish(pose);
    }
    ++n_processed_;

    advanceMission(
      r.pose.p.x() - r.origin_x, r.pose.p.y() - r.origin_y, r.stamp);
  }

  if (!ready.empty()) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "scans: %lu processed, %lu held (pose older than scan), %lu dropped (no pose)",
      static_cast<unsigned long>(n_processed_), static_cast<unsigned long>(n_held_),
      static_cast<unsigned long>(n_dropped_));
  }
}

// ---------------------------------------------------------------------------
// Virtual lidar and grid sampling.
// ---------------------------------------------------------------------------
std::vector<PreprocessNode::ActiveBox> PreprocessNode::activeBoxes(
  const Eigen::Vector3f &origin) const
{
  std::vector<ActiveBox> active;
  active.reserve(boxes_.size());
  for (const auto &b : boxes_) {
    if (wall_removed_ && !remove_box_.empty() && b.name == remove_box_) {
      continue;
    }
    active.push_back({&b, b.Rt * (origin - b.c)});
  }
  return active;
}

bool PreprocessNode::nearestHit(
  const std::vector<ActiveBox> &active, const Eigen::Vector3f &d,
  float t_lo, float t_hi, float &t_out) const
{
  constexpr float kInf = std::numeric_limits<float>::infinity();
  float best = t_hi;
  bool hit = false;
  for (const auto &a : active) {
    const Eigen::Vector3f dd = a.b->Rt * d;
    float tmin = -kInf;
    float tmax = kInf;
    bool miss = false;
    for (int axis = 0; axis < 3; ++axis) {
      if (std::abs(dd[axis]) < 1e-9f) {
        if (std::abs(a.o[axis]) > a.b->h[axis]) {
          miss = true;
          break;
        }
      } else {
        float t1 = (-a.b->h[axis] - a.o[axis]) / dd[axis];
        float t2 = (a.b->h[axis] - a.o[axis]) / dd[axis];
        if (t1 > t2) {
          std::swap(t1, t2);
        }
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) {
          miss = true;
          break;
        }
      }
    }
    if (miss || tmax < t_lo) {
      continue;
    }
    if (tmin >= t_lo && tmin < best) {
      best = tmin;
      hit = true;
    }
  }
  t_out = best;
  return hit;
}

sensor_msgs::msg::PointCloud2 PreprocessNode::castScan(
  double stamp, const Eigen::Vector3f &pos, const Eigen::Quaternionf &q)
{
  if (scan_mode_ == "grid") {
    return castGrid(stamp, pos, q);
  }

  const Eigen::Matrix3f R = q.toRotationMatrix();
  const Eigen::Vector3f origin = pos + q * lidar_offset_;
  const std::vector<ActiveBox> active = activeBoxes(origin);

  const bool noisy = range_noise_std_ > 0.0;
  std::normal_distribution<float> noise(0.0f, static_cast<float>(range_noise_std_));
  std::normal_distribution<float> jitter(0.0f, static_cast<float>(jitter_rad_));
  const bool jittery = jitter_rad_ > 0.0;
  std::uniform_real_distribution<double> dropout(0.0, 1.0);

  pcl::PointCloud<pcl::PointXYZ> out;
  const double frame_k = stamp / scan_period_s_;
  const double vspan = v_max_rad_ - v_min_rad_;
  out.reserve(points_per_frame_);

  for (size_t n = 0; n < points_per_frame_; ++n) {
    Eigen::Vector3f dl;
    if (scan_pattern_ == "rosette") {
      const double u =
        (static_cast<double>(n) + 0.5) / static_cast<double>(points_per_frame_);
      const double ts = stamp + u * scan_period_s_;
      const double p1 = 2.0 * M_PI * std::fmod(rosette_f1_hz_ * ts, 1.0);
      const double p2 = 2.0 * M_PI * std::fmod(rosette_f2_hz_ * ts, 1.0);
      const double x = 0.5 * (std::cos(p1) + std::cos(p2));
      const double y = 0.5 * (std::sin(p1) + std::sin(p2));
      double theta = rosette_half_angle_rad_ * std::hypot(x, y);
      double psi = std::atan2(y, x);
      if (jittery) {
        theta += jitter(rng_);
        psi += jitter(rng_);
      }
      theta = std::clamp(theta, 0.0, M_PI);
      dl = Eigen::Vector3f(
        static_cast<float>(std::cos(theta)),
        static_cast<float>(std::sin(theta) * std::cos(psi)),
        static_cast<float>(std::sin(theta) * std::sin(psi)));
    } else {
      double az;
      double el;
      if (scan_pattern_ == "raster") {
        const size_t ia = n / raster_n_el_;
        const size_t ie = n % raster_n_el_;
        const double phase = std::fmod(frame_k * 0.6180339887, 1.0);
        az = az_min_rad_ + (static_cast<double>(ia) + phase) * h_res_rad_;
        el = v_min_rad_ + static_cast<double>(ie) * v_res_rad_;
      } else if (scan_pattern_ == "mid360") {
        const size_t nch = static_cast<size_t>(mid360_channels_);
        const size_t ch = n % nch;
        const double per_ch = std::max(1.0, static_cast<double>(points_per_frame_ / nch));
        const double u = (static_cast<double>(n / nch) + 0.5) / per_ch;
        const double band = vspan / static_cast<double>(nch);
        az = 2.0 * M_PI *
          (mid360_revs_per_frame_ * u + std::fmod(frame_k * 0.3819660113, 1.0));
        const double ph = mid360_el_cycles_ * u + frame_k * 0.6180339887;
        const double f = ph - std::floor(ph);
        const double tri = f < 0.5 ? 2.0 * f : 2.0 - 2.0 * f;
        el = v_min_rad_ + band * (static_cast<double>(ch) + tri) +
          mid360_ring_tilt_rad_ * std::sin(az);
        el = std::clamp(el, v_min_rad_, v_max_rad_);
      } else {
        const double u =
          (static_cast<double>(n) + 0.5) / static_cast<double>(points_per_frame_);
        const double t = frame_k + u;
        az = 2.0 * M_PI * (t - std::floor(t));
        const double c = el_cycles_per_frame_ * t;
        const double f = c - std::floor(c);
        const double tri = f < 0.5 ? 4.0 * f - 1.0 : 3.0 - 4.0 * f;
        el = v_min_rad_ + vspan * 0.5 * (tri + 1.0);
      }
      if (jittery) {
        az += jitter(rng_);
        el += jitter(rng_);
      }
      az = std::remainder(az, 2.0 * M_PI);
      if (az < az_min_rad_ || az > az_max_rad_) {
        continue;
      }

      dl = Eigen::Vector3f(
        static_cast<float>(std::cos(el) * std::cos(az)),
        static_cast<float>(std::cos(el) * std::sin(az)),
        static_cast<float>(std::sin(el)));
    }
    const Eigen::Vector3f d = R * (mount_R_ * dl);
    float best = max_range_;
    bool hit = nearestHit(active, d, min_range_, max_range_, best);
    if (!hit) {
      continue;
    }
    if (dropout_prob_ > 0.0 && dropout(rng_) < dropout_prob_) {
      continue;
    }
    float r = noisy ? best + noise(rng_) : best;
    if (range_quant_ > 0.0) {
      r = static_cast<float>(
        std::round(static_cast<double>(r) / range_quant_) * range_quant_);
    }
    const Eigen::Vector3f w = origin + d * r;
    out.emplace_back(w.x(), w.y(), w.z());
  }

  out.width = static_cast<uint32_t>(out.size());
  out.height = 1;
  out.is_dense = true;
  return toPointCloud(out, stamp);
}

sensor_msgs::msg::PointCloud2 PreprocessNode::castGrid(
  double stamp, const Eigen::Vector3f &pos, const Eigen::Quaternionf &q)
{
  const Eigen::Vector3f origin = pos + q * lidar_offset_;
  const Eigen::Matrix3f Rs = q.toRotationMatrix() * mount_R_;
  const std::vector<ActiveBox> active = activeBoxes(origin);
  const double frame_k = stamp / scan_period_s_;
  const double sym = grid_lattice_ == "hex" ? M_PI / 3.0 : M_PI / 2.0;

  double theta = 0.0;
  if (grid_spin_ == "golden") {
    const double frac = frame_k * 0.6180339887 -
      std::floor(frame_k * 0.6180339887);
    theta = frac * sym;
  } else if (grid_spin_ == "random") {
    std::uniform_real_distribution<double> angle(0.0, sym);
    theta = angle(rng_);
  }

  std::uniform_real_distribution<double> offset(0.0, grid_spacing_);
  const double ou = offset(rng_);
  const double ov = offset(rng_);
  std::uniform_real_distribution<double> jitter(
    -grid_jitter_ * grid_spacing_, grid_jitter_ * grid_spacing_);

  const bool noisy = range_noise_std_ > 0.0;
  std::normal_distribution<float> noise(0.0f, static_cast<float>(range_noise_std_));
  std::uniform_real_distribution<double> dropout(0.0, 1.0);

  const float s = static_cast<float>(grid_spacing_);
  Eigen::Vector2f a, b;
  if (grid_lattice_ == "hex") {
    a = Eigen::Vector2f(s, 0.0f);
    b = Eigen::Vector2f(0.5f * s, 0.5f * s * std::sqrt(3.0f));
  } else {
    a = Eigen::Vector2f(s, 0.0f);
    b = Eigen::Vector2f(0.0f, s);
  }
  const float ct = static_cast<float>(std::cos(theta));
  const float st = static_cast<float>(std::sin(theta));
  const Eigen::Matrix2f rot((Eigen::Matrix2f() <<
    ct, -st,
    st, ct).finished());
  a = rot * a;
  b = rot * b;
  const float det = a.x() * b.y() - a.y() * b.x();

  pcl::PointCloud<pcl::PointXYZ> out;
  out.reserve(20000);
  for (const auto &box : boxes_) {
    if (wall_removed_ && !remove_box_.empty() && box.name == remove_box_) {
      continue;
    }
    const Eigen::Matrix3f R = box.Rt.transpose();
    for (int axis = 0; axis < 3; ++axis) {
      const Eigen::Vector3f u = R.col((axis + 1) % 3);
      const Eigen::Vector3f v = R.col((axis + 2) % 3);
      const Eigen::Vector3f n = R.col(axis);
      const float hu = box.h[(axis + 1) % 3];
      const float hv = box.h[(axis + 2) % 3];

      for (int side = 0; side < 2; ++side) {
        const float sign = side == 0 ? -1.0f : 1.0f;
        const Eigen::Vector3f face_n = sign * n;
        const Eigen::Vector3f fc = box.c + sign * n * box.h[axis];
        if (face_n.dot(origin - fc) <= 0.0f) {
          continue;
        }

        const float plane_dist = std::abs(face_n.dot(origin - fc));
        if (plane_dist > static_cast<float>(grid_radius_)) {
          continue;
        }
        const float disc_radius = std::sqrt(
          static_cast<float>(grid_radius_) * static_cast<float>(grid_radius_) -
          plane_dist * plane_dist);
        const float bound_u = std::min(hu, disc_radius);
        const float bound_v = std::min(hv, disc_radius);
        if (bound_u <= 0.0f || bound_v <= 0.0f) {
          continue;
        }

        const Eigen::Vector2f corners[4] = {
          Eigen::Vector2f(-bound_u, -bound_v),
          Eigen::Vector2f(bound_u, -bound_v),
          Eigen::Vector2f(-bound_u, bound_v),
          Eigen::Vector2f(bound_u, bound_v)};
        const float margin = grid_jitter_ * s;
        int i_min = std::numeric_limits<int>::max();
        int i_max = std::numeric_limits<int>::lowest();
        int j_min = std::numeric_limits<int>::max();
        int j_max = std::numeric_limits<int>::lowest();
        for (const Eigen::Vector2f &corner : corners) {
          for (float extra_u : {-margin, margin}) {
            for (float extra_v : {-margin, margin}) {
              const Eigen::Vector2f p(
                corner.x() - static_cast<float>(ou) + extra_u,
                corner.y() - static_cast<float>(ov) + extra_v);
              const float ia = (p.x() * b.y() - p.y() * b.x()) / det;
              const float ib = (p.y() * a.x() - p.x() * a.y()) / det;
              i_min = std::min(i_min, static_cast<int>(std::floor(ia)));
              i_max = std::max(i_max, static_cast<int>(std::ceil(ia)));
              j_min = std::min(j_min, static_cast<int>(std::floor(ib)));
              j_max = std::max(j_max, static_cast<int>(std::ceil(ib)));
            }
          }
        }

        for (int i = i_min; i <= i_max; ++i) {
          for (int j = j_min; j <= j_max; ++j) {
            float pu = static_cast<float>(i) * a.x() +
              static_cast<float>(j) * b.x() + static_cast<float>(ou);
            float pv = static_cast<float>(i) * a.y() +
              static_cast<float>(j) * b.y() + static_cast<float>(ov);
            pu += static_cast<float>(jitter(rng_));
            pv += static_cast<float>(jitter(rng_));

            if (std::abs(pu) > hu || std::abs(pv) > hv) {
              continue;
            }
            if (pu * pu + pv * pv > disc_radius * disc_radius) {
              continue;
            }

            const Eigen::Vector3f P = fc + u * pu + v * pv;
            Eigen::Vector3f dn = P - origin;
            const float dist = dn.norm();
            if (dist < min_range_ || dist > static_cast<float>(grid_radius_)) {
              continue;
            }
            dn /= dist;
            const Eigen::Vector3f ds = Rs.transpose() * dn;
            const double az = std::atan2(static_cast<double>(ds.y()),
              static_cast<double>(ds.x()));
            const double el = std::asin(std::clamp(
              static_cast<double>(ds.z()), -1.0, 1.0));
            if (az < az_min_rad_ || az > az_max_rad_ ||
              el < v_min_rad_ || el > v_max_rad_)
            {
              continue;
            }
            float t_hit;
            if (nearestHit(active, dn, 0.0f, dist - 0.01f, t_hit)) {
              continue;
            }
            if (dropout_prob_ > 0.0 && dropout(rng_) < dropout_prob_) {
              continue;
            }
            float r = dist;
            if (noisy) {
              r += noise(rng_);
            }
            if (range_quant_ > 0.0) {
              r = static_cast<float>(
                std::round(static_cast<double>(r) / range_quant_) * range_quant_);
            }
            const Eigen::Vector3f w = origin + dn * r;
            out.emplace_back(w.x(), w.y(), w.z());
          }
        }
      }
    }
  }

  out.width = static_cast<uint32_t>(out.size());
  out.height = 1;
  out.is_dense = true;
  return toPointCloud(out, stamp);
}