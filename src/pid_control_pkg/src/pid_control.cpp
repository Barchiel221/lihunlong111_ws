#include "pid_control_pkg/pid_control.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float32MultiArray.h>
#include <geometry_msgs/Twist.h>
#include <ros/console.h>
#include <algorithm>
#include <cmath>

namespace pid_control_pkg {

PidControl::PidControl(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : nh_(nh), pnh_(pnh), tf_listener_(tf_buffer_)
{
  // Params for frames (optional)
  pnh_.param<std::string>("source_frame", source_frame_, source_frame_);
  pnh_.param<std::string>("target_frame", target_frame_, target_frame_);

  // PID gains
  pnh_.param("kp_x", kp_x_, kp_x_);
  pnh_.param("ki_x", ki_x_, ki_x_);
  pnh_.param("kd_x", kd_x_, kd_x_);
  pnh_.param("kp_y", kp_y_, kp_y_);
  pnh_.param("ki_y", ki_y_, ki_y_);
  pnh_.param("kd_y", kd_y_, kd_y_);
  pnh_.param("kp_z", kp_z_, kp_z_);
  pnh_.param("ki_z", ki_z_, ki_z_);
  pnh_.param("kd_z", kd_z_, kd_z_);
  pnh_.param("kp_yaw", kp_yaw_, kp_yaw_);
  pnh_.param("ki_yaw", ki_yaw_, ki_yaw_);
  pnh_.param("kd_yaw", kd_yaw_, kd_yaw_);

  // Saturation / anti-windup / deadzone (overridable via rosparam)
  pnh_.param("v_max_xy", v_max_xy_, v_max_xy_);
  pnh_.param("v_max_z", v_max_z_, v_max_z_);
  pnh_.param("v_max_yaw", v_max_yaw_, v_max_yaw_);
  pnh_.param("i_max_xy", i_max_xy_, i_max_xy_);
  pnh_.param("i_max_z", i_max_z_, i_max_z_);
  pnh_.param("i_max_yaw", i_max_yaw_, i_max_yaw_);
  pnh_.param("pos_deadzone", pos_deadzone_, pos_deadzone_);
  pnh_.param("yaw_deadzone", yaw_deadzone_, yaw_deadzone_);

  // Subscribers and publisher
  height_sub_ = nh_.subscribe<std_msgs::Int16>("/height", 5, &PidControl::heightCallback, this);
  target_sub_ = nh_.subscribe<std_msgs::Float32MultiArray>("/target_position", 5, &PidControl::targetCallback, this);
  cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/velocity_map", 5);

  last_time_ = ros::Time::now();

  ROS_INFO("PidControl initialized: source_frame=%s target_frame=%s", source_frame_.c_str(), target_frame_.c_str());
}

PidControl::~PidControl() {}

void PidControl::spin()
{
  ros::Rate rate(20.0); // 20 Hz
  while (ros::ok()) {
    ros::spinOnce();
    updateStateFromTF();
    computeAndPublish();
    rate.sleep();
  }
}

void PidControl::heightCallback(const std_msgs::Int16::ConstPtr& msg)
{
  // /height from STM32 is in cm, convert to meters
  z_ = static_cast<double>(msg->data) / 100.0;
}

void PidControl::targetCallback(const std_msgs::Float32MultiArray::ConstPtr& msg)
{
  // Format from activity_control_pkg: [x_cm, y_cm, z_cm, yaw_deg]
  // Convert to internal units: meters and radians
  if (msg->data.size() < 4) {
    ROS_WARN_THROTTLE(2.0, "target_position requires 4 values [x_cm, y_cm, z_cm, yaw_deg]");
    return;
  }
  tx_ = msg->data[0] / 100.0;          // cm -> m
  ty_ = msg->data[1] / 100.0;          // cm -> m
  tz_ = msg->data[2] / 100.0;          // cm -> m
  tyaw_ = msg->data[3] * M_PI / 180.0; // deg -> rad
}

void PidControl::updateStateFromTF()
{
  // Try to lookup transform map -> laser_link
  try {
    geometry_msgs::TransformStamped t = tf_buffer_.lookupTransform(source_frame_, target_frame_, ros::Time(0), ros::Duration(0.05));
    x_ = t.transform.translation.x;
    y_ = t.transform.translation.y;

    // extract yaw from quaternion
    tf2::Quaternion q;
    tf2::fromMsg(t.transform.rotation, q);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_);
  } catch (const tf2::TransformException& ex) {
    ROS_DEBUG_THROTTLE(5.0, "TF lookup failed: %s", ex.what());
  }
}

static inline double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void PidControl::computeAndPublish()
{
  ros::Time now = ros::Time::now();
  double dt = (now - last_time_).toSec();
  if (dt <= 0.0 || dt > 0.5) dt = 1e-3;  // guard against stalls / first tick

  // errors
  double ex = tx_ - x_;
  double ey = ty_ - y_;
  double ez = tz_ - z_;
  double eyaw = tyaw_ - yaw_;

  // normalize yaw error to [-pi,pi]
  while (eyaw > M_PI) eyaw -= 2*M_PI;
  while (eyaw < -M_PI) eyaw += 2*M_PI;

  // position deadzone: stop integrator creep when already on target
  if (std::fabs(ex) < pos_deadzone_) ex = 0.0;
  if (std::fabs(ey) < pos_deadzone_) ey = 0.0;
  if (std::fabs(ez) < pos_deadzone_) ez = 0.0;
  if (std::fabs(eyaw) < yaw_deadzone_) eyaw = 0.0;

  // provisional P+D (used to decide whether to integrate — conditional integration)
  double dx = (ex - prev_ex_) / dt;
  double dy = (ey - prev_ey_) / dt;
  double dz = (ez - prev_ez_) / dt;
  double dyaw = (eyaw - prev_eyaw_) / dt;

  double ux_pd = kp_x_ * ex + kd_x_ * dx;
  double uy_pd = kp_y_ * ey + kd_y_ * dy;
  double uz_pd = kp_z_ * ez + kd_z_ * dz;
  double uyaw_pd = kp_yaw_ * eyaw + kd_yaw_ * dyaw;

  // integrate only when P+D is not already pushing output past the limit in the same direction
  auto cond_integrate = [](double &integ, double err, double dt, double pd, double vmax, double imax) {
    bool saturated_same_sign = (pd > vmax && err > 0.0) || (pd < -vmax && err < 0.0);
    if (!saturated_same_sign) integ += err * dt;
    integ = std::max(-imax, std::min(imax, integ));
  };
  cond_integrate(ix_, ex, dt, ux_pd, v_max_xy_, i_max_xy_);
  cond_integrate(iy_, ey, dt, uy_pd, v_max_xy_, i_max_xy_);
  cond_integrate(iz_, ez, dt, uz_pd, v_max_z_, i_max_z_);
  cond_integrate(iyaw_int_, eyaw, dt, uyaw_pd, v_max_yaw_, i_max_yaw_);

  // full PID outputs with saturation
  double ux = clampd(ux_pd + ki_x_ * ix_, -v_max_xy_, v_max_xy_);
  double uy = clampd(uy_pd + ki_y_ * iy_, -v_max_xy_, v_max_xy_);
  double uz = clampd(uz_pd + ki_z_ * iz_, -v_max_z_, v_max_z_);
  double uyaw = clampd(uyaw_pd + ki_yaw_ * iyaw_int_, -v_max_yaw_, v_max_yaw_);

  prev_ex_ = ex;
  prev_ey_ = ey;
  prev_ez_ = ez;
  prev_eyaw_ = eyaw;
  last_time_ = now;

  geometry_msgs::Twist cmd;
  cmd.linear.x = ux;
  cmd.linear.y = uy;
  cmd.linear.z = uz;
  cmd.angular.z = uyaw;

  cmd_pub_.publish(cmd);
}

} // namespace pid_control_pkg

int main(int argc, char** argv)
{
  ros::init(argc, argv, "pid_control_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  pid_control_pkg::PidControl node(nh, pnh);
  node.spin();

  return 0;
}
