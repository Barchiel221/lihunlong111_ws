#ifndef PID_CONTROL_PKG_PID_CONTROL_H
#define PID_CONTROL_PKG_PID_CONTROL_H

#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Float32MultiArray.h>

namespace pid_control_pkg {

class PidControl {
public:
  explicit PidControl(ros::NodeHandle& nh, ros::NodeHandle& pnh);
  ~PidControl();

  void spin();

private:
  // ROS
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber height_sub_;
  ros::Subscriber target_sub_;
  ros::Publisher cmd_pub_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string source_frame_ = "map";
  std::string target_frame_ = "laser_link";

  // State
  double x_ = 0.0;
  double y_ = 0.0;
  double z_ = 0.0;
  double yaw_ = 0.0;

  // Target
  double tx_ = 0.0;
  double ty_ = 0.0;
  double tz_ = 0.0;
  double tyaw_ = 0.0;

  // PID gains
  double kp_x_ = 1.0, ki_x_ = 0.0, kd_x_ = 0.0;
  double kp_y_ = 1.0, ki_y_ = 0.0, kd_y_ = 0.0;
  double kp_z_ = 1.0, ki_z_ = 0.0, kd_z_ = 0.0;
  double kp_yaw_ = 1.0, ki_yaw_ = 0.0, kd_yaw_ = 0.0;

  // Output saturation (m/s, rad/s) and integrator clamp
  double v_max_xy_ = 2.0;
  double v_max_z_ = 1.2;
  double v_max_yaw_ = 1.5;
  double i_max_xy_ = 1.0;
  double i_max_z_ = 0.8;
  double i_max_yaw_ = 1.0;

  // Position deadzone (m) — below this the error is clamped to 0 to stop integrator creep
  double pos_deadzone_ = 0.03;
  double yaw_deadzone_ = 0.02;

  // PID integrators and previous errors
  double ix_ = 0.0, iy_ = 0.0, iz_ = 0.0, iyaw_int_ = 0.0;
  double prev_ex_ = 0.0, prev_ey_ = 0.0, prev_ez_ = 0.0, prev_eyaw_ = 0.0;

  ros::Time last_time_;

  // Methods
  void heightCallback(const std_msgs::Int16::ConstPtr& msg);
  void targetCallback(const std_msgs::Float32MultiArray::ConstPtr& msg);

  void updateStateFromTF();
  void computeAndPublish();
};

} // namespace pid_control_pkg

#endif // PID_CONTROL_PKG_PID_CONTROL_H
