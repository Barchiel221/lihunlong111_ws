#include <clocale>
#include <memory>

#include <ros/ros.h>

#include "activity_control_pkg/route_target_publisher.hpp"

int main(int argc, char ** argv)
{
  std::setlocale(LC_ALL, "");
  ros::init(argc, argv, "route_target_publisher");

  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  auto node = std::make_shared<activity_control_pkg::RouteTargetPublisherNode>(nh, private_nh);

  ros::spin();
  return 0;
}
