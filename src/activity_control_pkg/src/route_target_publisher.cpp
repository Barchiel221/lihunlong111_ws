#include "activity_control_pkg/route_target_publisher.hpp"

#include <angles/angles.h>

#include <clocale>
#include <cmath>
#include <cstdint>
#include <limits>

#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace activity_control_pkg
{

namespace
{
constexpr double kDefaultTimerPeriodSec = 0.05;
}  // namespace

RouteTargetPublisherNode::RouteTargetPublisherNode(
  const ros::NodeHandle & nh,
  const ros::NodeHandle & private_nh)
: nh_(nh),
  private_nh_(private_nh),
  tf_listener_(tf_buffer_),
  current_idx_(std::numeric_limits<std::size_t>::max()),
  has_height_(false),
  current_height_cm_(0.0),
  visual_align_pixel_threshold_(0.0),
  visual_align_required_frames_(0),
  visual_takeover_timeout_sec_(0.0),
  fine_data_stale_timeout_sec_(0.0),
  visual_takeover_active_(false),
  has_fine_data_(false),
  fine_error_x_px_(0),
  fine_error_y_px_(0),
  has_apriltag_code_(false),
  latest_apriltag_code_(-1),
  mission_complete_sent_(false),
  aligned_frame_count_(0)
{
  private_nh_.param("position_tolerance_cm", pos_tol_cm_, 9.0);
  private_nh_.param("yaw_tolerance_deg", yaw_tol_deg_, 5.0);
  private_nh_.param("height_tolerance_cm", height_tol_cm_, 12.0);
  private_nh_.param<std::string>("map_frame", map_frame_, "map");
  private_nh_.param<std::string>("laser_link_frame", laser_link_frame_, "laser_link");
  private_nh_.param<std::string>("output_topic", output_topic_, "/target_position");
  private_nh_.param("visual_align_pixel_threshold", visual_align_pixel_threshold_, 100.0);
  private_nh_.param("visual_align_required_frames", visual_align_required_frames_, 3);
  private_nh_.param("visual_takeover_timeout_sec", visual_takeover_timeout_sec_, 5.0);
  private_nh_.param("fine_data_stale_timeout_sec", fine_data_stale_timeout_sec_, 0.5);

  // Latching mirrors the ROS2 transient_local behavior for late subscribers.
  target_pub_ = nh_.advertise<std_msgs::Float32MultiArray>(output_topic_, 1, true);
  active_controller_pub_ = nh_.advertise<std_msgs::UInt8>("/active_controller", 1, true);
  visual_takeover_active_pub_ = nh_.advertise<std_msgs::Bool>("/visual_takeover_active", 1, true);
  visual_aligned_apriltag_code_pub_ =
    nh_.advertise<std_msgs::UInt8>("/visual_aligned_apriltag_code", 10);
  mission_complete_pub_ = nh_.advertise<std_msgs::Empty>("/mission_complete", 10);

  height_sub_ =
    nh_.subscribe("/height", 10, &RouteTargetPublisherNode::heightCallback, this);
  fine_data_sub_ =
    nh_.subscribe("/fine_data", 10, &RouteTargetPublisherNode::fineDataCallback, this);
  apriltag_code_sub_ =
    nh_.subscribe("/apriltag_code", 10, &RouteTargetPublisherNode::aprilTagCodeCallback, this);

  monitor_timer_ = nh_.createTimer(
    ros::Duration(kDefaultTimerPeriodSec),
    &RouteTargetPublisherNode::monitorTimerCallback,
    this);

  publishVisualTakeoverState(false);

  ROS_INFO(
    "RouteTargetPublisher initialized: map=%s laser_link=%s topic=%s",
    map_frame_.c_str(),
    laser_link_frame_.c_str(),
    output_topic_.c_str());
  ROS_INFO(
    "Tolerances: position=%.1fcm yaw=%.1fdeg height=%.1fcm",
    pos_tol_cm_,
    yaw_tol_deg_,
    height_tol_cm_);
  ROS_INFO(
    "Visual takeover: threshold=%.1fpx frames=%d timeout=%.1fs stale=%.1fs",
    visual_align_pixel_threshold_,
    visual_align_required_frames_,
    visual_takeover_timeout_sec_,
    fine_data_stale_timeout_sec_);
}

void RouteTargetPublisherNode::addTarget(const Target & target)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const bool was_empty = targets_.empty();
  const bool was_completed =
    current_idx_ != std::numeric_limits<std::size_t>::max() && current_idx_ >= targets_.size();
  targets_.push_back(target);
  if (was_empty || was_completed) {
    mission_complete_sent_ = false;
    current_idx_ = was_completed ? targets_.size() - 1 : 0;
    publishCurrent();
  }
}

std::size_t RouteTargetPublisherNode::currentIndex() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_idx_;
}

std::size_t RouteTargetPublisherNode::size() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return targets_.size();
}

void RouteTargetPublisherNode::publishCurrent()
{
  if (current_idx_ != std::numeric_limits<std::size_t>::max() && current_idx_ < targets_.size()) {
    publishTarget(targets_[current_idx_], current_idx_ == 0);
  }
}

void RouteTargetPublisherNode::publishTarget(const Target & target, bool init_flag)
{
  std_msgs::Float32MultiArray message;
  message.data.resize(4);
  message.data[0] = static_cast<float>(target.x_cm);
  message.data[1] = static_cast<float>(target.y_cm);
  message.data[2] = static_cast<float>(target.z_cm);
  message.data[3] = static_cast<float>(target.yaw_deg);
  target_pub_.publish(message);

  std_msgs::UInt8 active_msg;
  active_msg.data = 2;
  active_controller_pub_.publish(active_msg);

  ROS_INFO(
    "Published target: x=%.1fcm y=%.1fcm z=%.1fcm yaw=%.1fdeg takeover=%s%s",
    target.x_cm,
    target.y_cm,
    target.z_cm,
    target.yaw_deg,
    target.is_takeover ? "true" : "false",
    init_flag ? " (first)" : "");
}

void RouteTargetPublisherNode::heightCallback(const std_msgs::Int16::ConstPtr & msg)
{
  current_height_cm_ = static_cast<double>(msg->data);
  has_height_ = true;
}

void RouteTargetPublisherNode::fineDataCallback(const std_msgs::Int32MultiArray::ConstPtr & msg)
{
  if (msg->data.size() < 2) {
    ROS_WARN_THROTTLE(2.0, "/fine_data requires 2 values [x_px, y_px]");
    return;
  }

  fine_error_x_px_ = msg->data[0];
  fine_error_y_px_ = msg->data[1];
  has_fine_data_ = true;
  last_fine_data_time_ = ros::Time::now();
}

void RouteTargetPublisherNode::aprilTagCodeCallback(const std_msgs::Int32::ConstPtr & msg)
{
  latest_apriltag_code_ = msg->data;
  has_apriltag_code_ = true;
  last_apriltag_code_time_ = ros::Time::now();
}

bool RouteTargetPublisherNode::getCurrentPose(
  double & x_cm,
  double & y_cm,
  double & z_cm,
  double & yaw_deg)
{
  try {
    geometry_msgs::TransformStamped transform =
      tf_buffer_.lookupTransform(map_frame_, laser_link_frame_, ros::Time(0));
    x_cm = meterToCm(transform.transform.translation.x);
    y_cm = meterToCm(transform.transform.translation.y);
    z_cm = has_height_ ? current_height_cm_ : 0.0;

    tf2::Quaternion q;
    tf2::fromMsg(transform.transform.rotation, q);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    yaw_deg = radToDeg(yaw);
    return true;
  } catch (const tf2::TransformException & ex) {
    ROS_WARN_THROTTLE(
      2.0,
      "TF lookup failed (%s -> %s): %s",
      map_frame_.c_str(),
      laser_link_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool RouteTargetPublisherNode::isReached(
  const Target & target,
  double x_cm,
  double y_cm,
  double z_cm,
  double yaw_deg) const
{
  const double dx = target.x_cm - x_cm;
  const double dy = target.y_cm - y_cm;
  const double dxy = std::hypot(dx, dy);
  const double dz = target.z_cm - z_cm;
  const double dyaw = normalizeAngleDeg(target.yaw_deg - yaw_deg);

  const bool z_ok = std::fabs(dz) <= height_tol_cm_;
  const bool xy_ok = dxy <= pos_tol_cm_;
  const bool yaw_ok = std::fabs(dyaw) <= yaw_tol_deg_;

  if (target.z_cm > 20.0) {
    if (current_idx_ == 0) {
      return z_ok;
    }
    return z_ok && xy_ok;
  }

  return z_ok && xy_ok && yaw_ok;
}

bool RouteTargetPublisherNode::hasFreshFineData(const ros::Time & now_time) const
{
  if (!has_fine_data_ || last_fine_data_time_.isZero()) {
    return false;
  }
  return (now_time - last_fine_data_time_).toSec() <= fine_data_stale_timeout_sec_;
}

bool RouteTargetPublisherNode::hasFreshAprilTagCode(const ros::Time & now_time) const
{
  if (!has_apriltag_code_ || last_apriltag_code_time_.isZero()) {
    return false;
  }
  return (now_time - last_apriltag_code_time_).toSec() <= fine_data_stale_timeout_sec_;
}

void RouteTargetPublisherNode::enterVisualTakeover()
{
  visual_takeover_active_ = true;
  aligned_frame_count_ = 0;
  visual_takeover_start_time_ = ros::Time::now();
  publishVisualTakeoverState(true);
  ROS_INFO("Entered visual takeover for target %zu.", current_idx_);
}

void RouteTargetPublisherNode::exitVisualTakeover()
{
  visual_takeover_active_ = false;
  aligned_frame_count_ = 0;
  publishVisualTakeoverState(false);
}

void RouteTargetPublisherNode::advanceToNextTarget()
{
  ++current_idx_;
  if (current_idx_ < targets_.size()) {
    publishCurrent();
  } else {
    current_idx_ = targets_.size();
    if (!mission_complete_sent_) {
      std_msgs::Empty mission_complete_msg;
      mission_complete_pub_.publish(mission_complete_msg);
      mission_complete_sent_ = true;
    }
    std_msgs::UInt8 active_msg;
    active_msg.data = 3;
    active_controller_pub_.publish(active_msg);
    ROS_INFO("All targets completed.");
  }
}

void RouteTargetPublisherNode::publishVisualTakeoverState(bool active)
{
  std_msgs::Bool msg;
  msg.data = active;
  visual_takeover_active_pub_.publish(msg);
}

void RouteTargetPublisherNode::monitorTimerCallback(const ros::TimerEvent &)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (current_idx_ != std::numeric_limits<std::size_t>::max() && current_idx_ >= targets_.size()) {
    std_msgs::UInt8 active_msg;
    active_msg.data = 3;
    active_controller_pub_.publish(active_msg);
    if (visual_takeover_active_) {
      exitVisualTakeover();
    }
    ROS_INFO_THROTTLE(2.0, "All targets completed. Keeping stop signal active.");
    return;
  }

  if (current_idx_ == std::numeric_limits<std::size_t>::max()) {
    return;
  }

  double x_cm = 0.0;
  double y_cm = 0.0;
  double z_cm = 0.0;
  double yaw_deg = 0.0;
  if (!getCurrentPose(x_cm, y_cm, z_cm, yaw_deg)) {
    return;
  }

  const Target & target = targets_[current_idx_];
  const ros::Time now_time = ros::Time::now();

  if (visual_takeover_active_) {
    const double elapsed = (now_time - visual_takeover_start_time_).toSec();
    if (elapsed > visual_takeover_timeout_sec_) {
      ROS_WARN(
        "Visual takeover timed out for target %zu after %.1fs. Skipping.",
        current_idx_,
        elapsed);
      exitVisualTakeover();
      advanceToNextTarget();
      return;
    }

    if (!hasFreshFineData(now_time)) {
      aligned_frame_count_ = 0;
      ROS_WARN_THROTTLE(1.0, "Waiting for fresh /fine_data while visual takeover is active.");
      return;
    }

    const double pixel_radius = std::hypot(
      static_cast<double>(fine_error_x_px_),
      static_cast<double>(fine_error_y_px_));

    ROS_INFO_THROTTLE(
      1.0,
      "Visual takeover target %zu: x_px=%d y_px=%d radius=%.1f threshold=%.1f frames=%d/%d",
      current_idx_,
      fine_error_x_px_,
      fine_error_y_px_,
      pixel_radius,
      visual_align_pixel_threshold_,
      aligned_frame_count_,
      visual_align_required_frames_);

    if (pixel_radius < visual_align_pixel_threshold_) {
      ++aligned_frame_count_;
      if (aligned_frame_count_ >= visual_align_required_frames_) {
        if (hasFreshAprilTagCode(now_time) && latest_apriltag_code_ >= 0 && latest_apriltag_code_ <= 255) {
          std_msgs::UInt8 apriltag_msg;
          apriltag_msg.data = static_cast<uint8_t>(latest_apriltag_code_);
          visual_aligned_apriltag_code_pub_.publish(apriltag_msg);
          ROS_INFO(
            "Visual takeover succeeded for target %zu. Published aligned AprilTag code %u.",
            current_idx_,
            static_cast<unsigned>(apriltag_msg.data));
        } else {
          ROS_WARN(
            "Visual takeover succeeded for target %zu, but no fresh valid AprilTag code is available.",
            current_idx_);
        }

        exitVisualTakeover();
        advanceToNextTarget();
      }
    } else {
      aligned_frame_count_ = 0;
    }
    return;
  }

  ROS_INFO_THROTTLE(
    5.0,
    "Current target %zu: x=%.1f y=%.1f z=%.1f yaw=%.1f takeover=%s",
    current_idx_,
    target.x_cm,
    target.y_cm,
    target.z_cm,
    target.yaw_deg,
    target.is_takeover ? "true" : "false");

  if (isReached(target, x_cm, y_cm, z_cm, yaw_deg)) {
    if (target.is_takeover) {
      enterVisualTakeover();
      return;
    }

    ROS_INFO("Target %zu reached.", current_idx_);
    advanceToNextTarget();
  }
}

double RouteTargetPublisherNode::meterToCm(double value_m)
{
  return value_m * 100.0;
}

double RouteTargetPublisherNode::radToDeg(double value_rad)
{
  return value_rad * 180.0 / M_PI;
}

double RouteTargetPublisherNode::normalizeAngleDeg(double angle_deg) const
{
  const double normalized = angles::normalize_angle(angles::from_degrees(angle_deg));
  return angles::to_degrees(normalized);
}

RouteTestNode::RouteTestNode(
  const std::shared_ptr<RouteTargetPublisherNode> & route_node,
  const ros::NodeHandle & nh)
: nh_(nh),
  route_node_(route_node),
  started_(false),
  next_target_index_(1)
{
  std::setlocale(LC_ALL, "");

  add_timer_ = nh_.createTimer(
    ros::Duration(1.0),
    &RouteTestNode::addTimerCallback,
    this,
    false,
    false);

  ROS_INFO("Route test node started. Adding the first target.");

  const Target first{0.0, 0.0, 130.0, 0.0, false};
  route_node_->addTarget(first);

  const auto current = route_node_->currentIndex();
  ROS_INFO(
    "Added first target: x=%.1f y=%.1f z=%.1f yaw=%.1f | current=%zu",
    first.x_cm,
    first.y_cm,
    first.z_cm,
    first.yaw_deg,
    (current == std::numeric_limits<std::size_t>::max() ? 0 : current + 1));

  add_timer_.start();
  started_ = true;
}

void RouteTestNode::addTimerCallback(const ros::TimerEvent &)
{
  if (!started_) {
    return;
  }

  Target target{};
  switch (next_target_index_) {
    case 1:
      target = Target{100.0, 0.0, 130.0, 0.0, false};
      break;
    case 2:
      target = Target{100.0, 50.0, 130.0, 0.0, false};
      break;
    case 3:
      target = Target{100.0, 50.0, 40.0, 0.0, false};
      break;
    case 4:
      target = Target{100.0, 50.0, 130.0, 0.0, false};
      break;
    case 5:
      target = Target{100.0, 0.0, 130.0, 0.0, false};
      break;
    case 6:
      target = Target{0.0, 0.0, 130.0, 0.0, false};
      break;
    case 7:
      target = Target{0.0, 0.0, 0.0, 0.0, false};
      break;
    default:
      add_timer_.stop();
      ROS_INFO("All preset targets have been added.");
      return;
  }

  route_node_->addTarget(target);
  const auto current = route_node_->currentIndex();
  ROS_INFO(
    "Queued target idx=%d: x=%.1f y=%.1f z=%.1f yaw=%.1f takeover=%s | current=%zu",
    next_target_index_,
    target.x_cm,
    target.y_cm,
    target.z_cm,
    target.yaw_deg,
    target.is_takeover ? "true" : "false",
    (current == std::numeric_limits<std::size_t>::max() ? 0 : current + 1));

  ++next_target_index_;
}

}  // namespace activity_control_pkg
