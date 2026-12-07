// b2w_custom_nav_ws/src/b2w_control_bridge/src/cmd_vel_to_sport_mode_node.cpp
#include "b2w_control_bridge/cmd_vel_to_sport_mode.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<b2w_control_bridge::CmdVelToSportMode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
