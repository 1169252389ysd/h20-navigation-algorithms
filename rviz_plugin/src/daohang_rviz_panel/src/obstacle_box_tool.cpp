#include "daohang_rviz_panel/obstacle_box_tool.hpp"

#include <cstdio>
#include <utility>

#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreViewport.h>

#include <geometry_msgs/msg/point32.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/viewport_mouse_event.hpp>

namespace daohang_rviz_panel
{

ObstacleBoxTool::ObstacleBoxTool()
{
  shortcut_key_ = 'b';
}

ObstacleBoxTool::~ObstacleBoxTool() = default;

void ObstacleBoxTool::onInitialize()
{
  // 注意：本函数在 ToolManager::load() 阶段被调用，那时 RViz 的 ROS 节点抽象
  // 可能还没接到 DisplayContext 上（lock() 会返回空）。所以这里【不碰节点】，
  // 发布者留到用户真正激活工具时惰性创建（见 ensurePublishers）。
}

void ObstacleBoxTool::ensurePublishers()
{
  if (box_pub_ && preview_pub_) {return;}
  if (!context_) {return;}

  auto node_abs = context_->getRosNodeAbstraction().lock();
  if (!node_abs) {return;}
  if (!node_) {node_ = node_abs->get_raw_node();}
  if (!node_) {return;}

  if (!box_pub_) {
    box_pub_ = node_->create_publisher<geometry_msgs::msg::PolygonStamped>(
      "/scan_sim/add_box", 10);
  }
  if (!preview_pub_) {
    preview_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "/scan_sim/box_preview", 10);
  }
}

void ObstacleBoxTool::activate()
{
  ensurePublishers();
  std::fprintf(stderr,
               "[ObstacleBoxTool] activate: context=%p node=%p box_pub=%p preview_pub=%p\n",
               static_cast<void *>(context_), static_cast<void *>(node_.get()),
               static_cast<void *>(box_pub_.get()),
               static_cast<void *>(preview_pub_.get()));
  dragging_ = false;
  clearPreview();
}

void ObstacleBoxTool::deactivate()
{
  dragging_ = false;
  clearPreview();
}

bool ObstacleBoxTool::screenToGround(
  rviz_common::ViewportMouseEvent & event, Ogre::Vector3 & out)
{
  if (!context_) {return false;}
  auto * vc = context_->getViewManager()->getCurrent();
  if (!vc) {return false;}
  Ogre::Camera * cam = vc->getCamera();
  if (!cam) {return false;}
  Ogre::Viewport * vp = cam->getViewport();
  if (!vp) {return false;}

  const float sx = static_cast<float>(event.x) /
    static_cast<float>(vp->getActualWidth());
  const float sy = static_cast<float>(event.y) /
    static_cast<float>(vp->getActualHeight());

  const Ogre::Ray ray = cam->getCameraToViewportRay(sx, sy);
  const Ogre::Plane ground(Ogre::Vector3::UNIT_Z, 0.0f);
  const std::pair<bool, Ogre::Real> hit = ray.intersects(ground);
  if (!hit.first) {return false;}

  out = ray.getPoint(hit.second);
  return true;
}

int ObstacleBoxTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  ensurePublishers();
  if (event.leftDown() || event.leftUp()) {
    std::fprintf(stderr,
                 "[ObstacleBoxTool] mouse down=%d up=%d x=%d y=%d dragging=%d\n",
                 event.leftDown() ? 1 : 0, event.leftUp() ? 1 : 0,
                 event.x, event.y, dragging_ ? 1 : 0);
  }
  int flags = 0;
  Ogre::Vector3 p;

  if (event.leftDown()) {
    if (screenToGround(event, p)) {
      start_ = p;
      dragging_ = true;
      flags |= Render;
    }
  } else if (dragging_ && event.type == QEvent::MouseMove) {
    if (screenToGround(event, p)) {
      publishPreview(start_, p);
      flags |= Render;
    }
  } else if (event.leftUp() && dragging_) {
    if (screenToGround(event, p)) {
      publishBox(start_, p);
    }
    dragging_ = false;
    clearPreview();
    flags |= Render;
  }

  return flags;
}

void ObstacleBoxTool::publishPreview(const Ogre::Vector3 & a, const Ogre::Vector3 & b)
{
  if (!preview_pub_) {return;}
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.header.stamp = node_->now();
  m.ns = "scan_sim_box_preview";
  m.id = 0;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.type = visualization_msgs::msg::Marker::CUBE;
  m.pose.position.x = (a.x + b.x) / 2.0;
  m.pose.position.y = (a.y + b.y) / 2.0;
  m.pose.position.z = 0.25;
  m.pose.orientation.w = 1.0;
  m.scale.x = std::abs(a.x - b.x);
  m.scale.y = std::abs(a.y - b.y);
  m.scale.z = 0.5;
  m.color.r = 1.0f;
  m.color.g = 0.6f;
  m.color.b = 0.0f;
  m.color.a = 0.35f;
  preview_pub_->publish(m);
}

void ObstacleBoxTool::publishBox(const Ogre::Vector3 & a, const Ogre::Vector3 & b)
{
  if (!box_pub_) {return;}
  geometry_msgs::msg::PolygonStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp = node_->now();

  // 只发两个对角点，scan_simulator 取包围盒即可（拖拽出来的必然是轴对齐矩形）
  geometry_msgs::msg::Point32 p1;
  p1.x = static_cast<float>(a.x);
  p1.y = static_cast<float>(a.y);
  p1.z = 0.0f;
  geometry_msgs::msg::Point32 p2;
  p2.x = static_cast<float>(b.x);
  p2.y = static_cast<float>(b.y);
  p2.z = 0.0f;
  msg.polygon.points.push_back(p1);
  msg.polygon.points.push_back(p2);

  box_pub_->publish(msg);
}

void ObstacleBoxTool::clearPreview()
{
  if (!preview_pub_) {return;}
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.header.stamp = node_->now();
  m.ns = "scan_sim_box_preview";
  m.id = 0;
  m.action = visualization_msgs::msg::Marker::DELETE;
  preview_pub_->publish(m);
}

}  // namespace daohang_rviz_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(daohang_rviz_panel::ObstacleBoxTool, rviz_common::Tool)
