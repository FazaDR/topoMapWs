#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "preprocess/msg/processed_scan.hpp"

class PreprocessNode : public rclcpp::Node
{
public:
  PreprocessNode();

private:
  // One Gazebo pose sample, stamped with Gazebo's sim time.
  struct PoseSample
  {
    double t{0.0};
    Eigen::Vector3f p{Eigen::Vector3f::Zero()};
    Eigen::Quaternionf q{Eigen::Quaternionf::Identity()};
  };

  // A scan that is due (stamp = exact multiple of the scan period) and waits for its pose.
  struct PendingScan
  {
    double stamp{0.0};
    std::chrono::steady_clock::time_point created;
  };

  // Oriented box from the world file. Rt = transpose of the box rotation (world -> box).
  struct Box
  {
    std::string name;
    Eigen::Vector3f c{Eigen::Vector3f::Zero()};
    Eigen::Matrix3f Rt{Eigen::Matrix3f::Identity()};
    Eigen::Vector3f h{Eigen::Vector3f::Zero()};
  };

  struct ActiveBox
  {
    const Box *b;
    Eigen::Vector3f o;
  };

  // ROS
  rclcpp::Publisher<preprocess::msg::ProcessedScan>::SharedPtr processed_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr global_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::TimerBase::SharedPtr process_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Gazebo
  gz::transport::Node gz_node_;

  // Parameters
  std::string robot_name_;
  std::string world_;
  Eigen::Vector3f lidar_offset_;
  double pose_buffer_s_{3.0};
  double max_wait_s_{0.25};
  double max_interp_gap_s_{0.1};
  double tf_period_s_{0.01};
  double last_tf_t_{-1e9};          // Gazebo thread only
  bool hold_pose_{false};
  bool publish_separate_outputs_{false};

  // Virtual lidar
  std::vector<Box> boxes_;
  size_t points_per_frame_{64000};
  double el_cycles_per_frame_{253.414213562373};
  double v_min_rad_{-0.7853981633974483};
  double v_max_rad_{0.7853981633974483};
  double jitter_rad_{0.0};
  double scan_period_s_{0.2};
  float min_range_{0.3f};
  float max_range_{20.0f};
  double range_noise_std_{0.0};
  std::string remove_box_;
  int disappear_after_{-1};
  double trigger_radius_{0.3};
  bool wall_removed_{false};                 // process timer thread only
  std::vector<std::pair<double, double>> wps_;
  size_t next_wp_{0};
  bool mission_complete_{false};
  std::mt19937 rng_;

  std::string scan_mode_;
  std::string scan_pattern_;
  std::string grid_lattice_;
  std::string grid_spin_;
  double az_min_rad_{-M_PI};
  double az_max_rad_{M_PI};
  double h_res_rad_{0.2 * M_PI / 180.0};
  double v_res_rad_{M_PI / 180.0};
  double range_quant_{0.0};
  double dropout_prob_{0.0};
  double grid_spacing_{0.15};
  double grid_radius_{20.0};
  double grid_jitter_{0.0};
  double rosette_f1_hz_{120.0};
  double rosette_f2_hz_{-194.164};
  double rosette_half_angle_rad_{135.0 * M_PI / 180.0};
  bool noise_enabled_{true};
  int mid360_channels_{4};
  double mid360_revs_per_frame_{6.0};
  double mid360_el_cycles_{1.0};
  double mid360_ring_tilt_rad_{0.0};
  Eigen::Matrix3f mount_R_{Eigen::Matrix3f::Identity()};
  size_t raster_n_az_{0};
  size_t raster_n_el_{0};

  // Scan scheduling (guarded by mutex_)
  int64_t next_scan_k_{-1};
  double last_now_{0.0};

  // Buffers (guarded by mutex_)
  std::mutex mutex_;
  std::deque<PoseSample> pose_buf_;
  std::deque<PendingScan> pending_;
  // Origin used to compare startup-local mission waypoints against world poses.
  double origin_x_{0.0};
  double origin_y_{0.0};

  // Stats and ids (timer thread only, except n_dropped_ under mutex_)
  uint64_t source_frame_id_{0};
  uint64_t n_processed_{0};
  uint64_t n_held_{0};
  uint64_t n_dropped_{0};

  // Callbacks
  void poseCallback(const gz::msgs::Pose_V &msg);
  void processPending();

  // Helpers
  void loadBoxes(const std::string &path);
  void configurePattern(
    double points_per_second, double rate_hz, double v_min_deg, double v_max_deg);
  void scheduleScans();                                            // call with mutex_ held
  bool lookupPose(double ts, PoseSample &out, bool &held) const;   // call with mutex_ held
  void publishTF(const PoseSample &s);
  void advanceMission(double lx, double ly, double stamp);
  void publishEvent(const std::string & text, double stamp);

  std::vector<ActiveBox> activeBoxes(const Eigen::Vector3f &origin) const;
  bool nearestHit(
    const std::vector<ActiveBox> &active, const Eigen::Vector3f &d,
    float t_lo, float t_hi, float &t_out) const;
  sensor_msgs::msg::PointCloud2 castScan(
    double stamp, const Eigen::Vector3f &pos, const Eigen::Quaternionf &q);
  sensor_msgs::msg::PointCloud2 castGrid(
    double stamp, const Eigen::Vector3f &pos, const Eigen::Quaternionf &q);
};