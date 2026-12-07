#ifndef DAOHANG_RVIZ_PANEL__MISSION_PANEL_HPP_
#define DAOHANG_RVIZ_PANEL__MISSION_PANEL_HPP_

#include <chrono>
#include <mutex>
#include <string>

#include <QComboBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

namespace daohang_rviz_panel
{

/// 机舱导航任务控制面板：航点增删、路径存取、任务启停、坐标显示。
/// 通过 /mission/command 话题与 mission_manager 节点通信。
class MissionPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MissionPanel(QWidget * parent = nullptr);
  ~MissionPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onDeleteSelected();
  void onClearWaypoints();
  void onSavePath();
  void onLoadPath();
  void onDeletePath();
  void onStartMission();
  void onStopMission();
  void onClearTrail();
  void onResetRobot();
  void onClearPath();
  void onClearObstacles();
  void onSpawnPedestrian();
  void pollTopics();

private:
  void sendCommand(const std::string & cmd);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr clear_obs_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ped_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr wp_list_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr paths_sub_;

  // 回调在 ROS 线程，Qt 只能在 GUI 线程动 —— 用互斥量缓存，定时器里刷新
  std::mutex mtx_;
  std::string status_text_;
  std::string waypoint_text_;
  std::string paths_text_;

  QLabel * camera_label_;
  sensor_msgs::msg::Image::ConstSharedPtr camera_frame_;
  std::chrono::steady_clock::time_point camera_received_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
  QLabel * pose_label_;
  QLabel * state_label_;
  QListWidget * wp_list_;
  QComboBox * path_combo_;
  QLineEdit * path_edit_;
  QPushButton * btn_delete_;
  QPushButton * btn_clear_;
  QPushButton * btn_save_;
  QPushButton * btn_load_;
  QPushButton * btn_delete_path_;
  QPushButton * btn_start_;
  QPushButton * btn_stop_;
  QPushButton * btn_clear_trail_;
  QPushButton * btn_reset_;
  QPushButton * btn_clear_path_;
  QPushButton * btn_clear_obs_;
  QPushButton * btn_spawn_ped_;
  QTimer * poll_timer_;
  bool h20_mode_ = false;
};

}  // namespace daohang_rviz_panel

#endif  // DAOHANG_RVIZ_PANEL__MISSION_PANEL_HPP_
