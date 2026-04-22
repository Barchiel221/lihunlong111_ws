#include <clocale>
#include <memory>

#include <ros/ros.h>

#include "activity_control_pkg/route_target_publisher.hpp"

int main(int argc, char ** argv)
{
  std::setlocale(LC_ALL, "");
  ros::init(argc, argv, "route_test_node");

  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  auto route_node =
    std::make_shared<activity_control_pkg::RouteTargetPublisherNode>(nh, private_nh);
  auto test_node =
    std::make_shared<activity_control_pkg::RouteTestNode>(route_node, nh);

  ros::MultiThreadedSpinner spinner(2);
  spinner.spin();
  return 0;
}
