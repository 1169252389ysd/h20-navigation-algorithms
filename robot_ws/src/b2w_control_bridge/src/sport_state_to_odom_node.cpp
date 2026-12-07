// b2w_nav/src/b2w_control_bridge/src/sport_state_to_odom_node.cpp
#include <rclcpp/rclcpp.hpp>

#include "b2w_control_bridge/sport_state_to_odom.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<b2w_control_bridge::SportStateToOdom>());
  rclcpp::shutdown();
  return 0;
}
