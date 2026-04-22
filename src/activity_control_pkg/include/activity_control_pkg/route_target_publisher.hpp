#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/UInt8.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace activity_control_pkg
{

struct Target
{
  double x_cm;
  double y_cm;
  double z_cm;
  double yaw_deg;
  bool is_takeover = false;
};

class RouteTargetPublisherNode
{
public:
  explicit RouteTargetPublisherNode(
    const ros::NodeHandle & nh = ros::NodeHandle(),
    const ros::NodeHandle & private_nh = ros::NodeHandle("~"));

  void addTarget(const Target & target);
  std::size_t currentIndex() const;
  std::size_t size() const;

private:
  void publishCurrent();
  void publishTarget(const Target & target, bool init_flag);

  bool getCurrentPose(double & x_cm, double & y_cm, double & z_cm, double & yaw_deg);
  bool isReached(const Target & target, double x_cm, double y_cm, double z_cm, double yaw_deg) const;
  bool hasFreshFineData(const ros::Time & now_time) const;
  bool hasFreshAprilTagCode(const ros::Time & now_time) const;

  void monitorTimerCallback(const ros::TimerEvent & event);
  void heightCallback(const std_msgs::Int16::ConstPtr & msg);
  void fineDataCallback(const std_msgs::Int32MultiArray::ConstPtr & msg);
  void aprilTagCodeCallback(const std_msgs::Int32::ConstPtr & msg);
  void enterVisualTakeover();
  void exitVisualTakeover();
  void advanceToNextTarget();
  void publishVisualTakeoverState(bool active);

  static double meterToCm(double value_m);
  static double radToDeg(double value_rad);
  double normalizeAngleDeg(double angle_deg) const;

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;

  ros::Publisher target_pub_;
  ros::Publisher active_controller_pub_;
  ros::Publisher visual_takeover_active_pub_;
  ros::Publisher visual_aligned_apriltag_code_pub_;
  ros::Publisher mission_complete_pub_;
  ros::Subscriber height_sub_;
  ros::Subscriber fine_data_sub_;
  ros::Subscriber apriltag_code_sub_;
  ros::Timer monitor_timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  mutable std::mutex mutex_;
  std::vector<Target> targets_;
  std::size_t current_idx_;

  bool has_height_;
  double current_height_cm_;

  double pos_tol_cm_;
  double yaw_tol_deg_;
  double height_tol_cm_;

  std::string map_frame_;
  std::string laser_link_frame_;
  std::string output_topic_;

  double visual_align_pixel_threshold_;
  int visual_align_required_frames_;
  double visual_takeover_timeout_sec_;
  double fine_data_stale_timeout_sec_;

  bool visual_takeover_active_;
  bool has_fine_data_;
  int fine_error_x_px_;
  int fine_error_y_px_;
  ros::Time last_fine_data_time_;

  bool has_apriltag_code_;
  int latest_apriltag_code_;
  ros::Time last_apriltag_code_time_;
  bool mission_complete_sent_;

  int aligned_frame_count_;
  ros::Time visual_takeover_start_time_;
};

class RouteTestNode
{
public:
  explicit RouteTestNode(
    const std::shared_ptr<RouteTargetPublisherNode> & route_node,
    const ros::NodeHandle & nh = ros::NodeHandle());

private:
  void addTimerCallback(const ros::TimerEvent & event);

  ros::NodeHandle nh_;
  std::shared_ptr<RouteTargetPublisherNode> route_node_;
  ros::Timer add_timer_;

  bool started_;
  int next_target_index_;
};

}  // namespace activity_control_pkg
