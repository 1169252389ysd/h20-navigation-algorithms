#ifndef DAOHANG_RVIZ_PANEL__OBSTACLE_BOX_TOOL_HPP_
#define DAOHANG_RVIZ_PANEL__OBSTACLE_BOX_TOOL_HPP_

#include <memory>

#include <OgreVector3.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <rviz_common/tool.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace daohang_rviz_panel
{

/// 框选工具：在地图上按住左键拖出一个矩形，松开即投放一块虚拟障碍。
///
/// 与 PublishPoint（单点）不同，本工具用「按下 → 拖拽 → 松开」得到一个矩形区域，
/// 松开时把两个对角点发到 `/scan_sim/add_box`（geometry_msgs/PolygonStamped）。
///
/// 屏幕坐标 → 3D：用相机射线与 z=0 地面求交。不用 ViewPicker::get3DPoint，
/// 因为后者要求像素上正好有可拾取的物体，拖到地图空白处会失败。
class ObstacleBoxTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  ObstacleBoxTool();
  ~ObstacleBoxTool() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;

private:
  bool screenToGround(rviz_common::ViewportMouseEvent & event, Ogre::Vector3 & out);
  void ensurePublishers();
  void publishPreview(const Ogre::Vector3 & a, const Ogre::Vector3 & b);
  void publishBox(const Ogre::Vector3 & a, const Ogre::Vector3 & b);
  void clearPreview();

  rviz_common::DisplayContext * context_ = nullptr;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr box_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr preview_pub_;

  bool dragging_ = false;
  Ogre::Vector3 start_;
};

}  // namespace daohang_rviz_panel

#endif  // DAOHANG_RVIZ_PANEL__OBSTACLE_BOX_TOOL_HPP_
