#include "daohang_rviz_panel/mission_panel.hpp"

#include <algorithm>
#include <functional>
#include <sstream>
#include <vector>

#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPixmap>
#include <QVBoxLayout>

#include <rviz_common/display_context.hpp>

namespace daohang_rviz_panel
{

MissionPanel::MissionPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * root = new QVBoxLayout;

  // ---------- 状态 ----------
  auto * status_box = new QGroupBox("状态");
  auto * status_layout = new QVBoxLayout;
  pose_label_ = new QLabel("坐标: (--, --)");
  pose_label_->setStyleSheet("font-family: monospace; font-size: 13px;");
  state_label_ = new QLabel("任务: 空闲");
  state_label_->setWordWrap(true);
  status_layout->addWidget(pose_label_);
  status_layout->addWidget(state_label_);
  status_box->setLayout(status_layout);
  root->addWidget(status_box);

  camera_label_ = new QLabel("等待前摄图像");
  camera_label_->setAlignment(Qt::AlignCenter);
  camera_label_->setFixedHeight(162);
  camera_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  camera_label_->setStyleSheet("background: #202428; color: white;");
  camera_label_->hide();
  root->addWidget(camera_label_);

  // ---------- 航点 ----------
  auto * wp_box = new QGroupBox("航点");
  auto * wp_layout = new QVBoxLayout;
  wp_list_ = new QListWidget;
  wp_list_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  wp_list_->setMinimumHeight(110);
  wp_layout->addWidget(wp_list_);

  auto * hint = new QLabel("用工具栏「Publish Point」在地图上点击加点");
  hint->setWordWrap(true);
  hint->setStyleSheet("color: gray; font-size: 11px;");
  wp_layout->addWidget(hint);

  auto * wp_btn_row = new QHBoxLayout;
  btn_delete_ = new QPushButton("删除选中");
  btn_clear_ = new QPushButton("清空");
  wp_btn_row->addWidget(btn_delete_);
  wp_btn_row->addWidget(btn_clear_);
  wp_layout->addLayout(wp_btn_row);
  wp_box->setLayout(wp_layout);
  root->addWidget(wp_box);

  // ---------- 路径存取 ----------
  auto * path_box = new QGroupBox("路径");
  auto * path_layout = new QVBoxLayout;
  path_combo_ = new QComboBox;
  path_combo_->setEditable(false);
  path_layout->addWidget(path_combo_);

  auto * name_row = new QHBoxLayout;
  path_edit_ = new QLineEdit;
  path_edit_->setPlaceholderText("新路径名，如 path1");
  btn_save_ = new QPushButton("保存");
  name_row->addWidget(path_edit_);
  name_row->addWidget(btn_save_);
  path_layout->addLayout(name_row);

  auto * path_btn_row = new QHBoxLayout;
  btn_load_ = new QPushButton("载入选中");
  btn_delete_path_ = new QPushButton("删除选中");
  path_btn_row->addWidget(btn_load_);
  path_btn_row->addWidget(btn_delete_path_);
  path_layout->addLayout(path_btn_row);
  path_box->setLayout(path_layout);
  root->addWidget(path_box);

  // ---------- 任务 ----------
  auto * run_box = new QGroupBox("任务");
  auto * run_layout = new QGridLayout;
  btn_start_ = new QPushButton("▶ 开始任务");
  btn_stop_ = new QPushButton("■ 停止");
  btn_clear_trail_ = new QPushButton("清除实际轨迹");
  btn_reset_ = new QPushButton("重置位置");
  btn_clear_path_ = new QPushButton("清除规划路径");
  btn_clear_obs_ = new QPushButton("清空虚拟障碍");
  btn_spawn_ped_ = new QPushButton("投放行人");
  btn_start_->setStyleSheet("font-weight: bold;");
  btn_reset_->setToolTip("机器人卡住时，一键回到初始位置并清空轨迹");
  btn_clear_path_->setToolTip("清除图中绿色的完整规划路径");
  btn_clear_obs_->setToolTip("清空模拟激光中的全部虚拟障碍");
  btn_spawn_ped_->setToolTip(
    "在机器人正前方 3.5m 处放一个障碍，模拟突然出现的行人（进入局部和全局代价地图）");
  run_layout->addWidget(btn_start_, 0, 0, 1, 2);
  run_layout->addWidget(btn_stop_, 1, 0);
  run_layout->addWidget(btn_clear_trail_, 1, 1);
  run_layout->addWidget(btn_reset_, 2, 0);
  run_layout->addWidget(btn_clear_path_, 2, 1);
  run_layout->addWidget(btn_clear_obs_, 3, 0);
  run_layout->addWidget(btn_spawn_ped_, 3, 1);
  run_box->setLayout(run_layout);
  root->addWidget(run_box);

  root->addStretch();
  setLayout(root);

  // ---------- 信号 ----------
  connect(btn_delete_, &QPushButton::clicked, this, &MissionPanel::onDeleteSelected);
  connect(btn_clear_, &QPushButton::clicked, this, &MissionPanel::onClearWaypoints);
  connect(btn_save_, &QPushButton::clicked, this, &MissionPanel::onSavePath);
  connect(btn_load_, &QPushButton::clicked, this, &MissionPanel::onLoadPath);
  connect(btn_delete_path_, &QPushButton::clicked, this, &MissionPanel::onDeletePath);
  connect(btn_start_, &QPushButton::clicked, this, &MissionPanel::onStartMission);
  connect(btn_stop_, &QPushButton::clicked, this, &MissionPanel::onStopMission);
  connect(btn_clear_trail_, &QPushButton::clicked, this, &MissionPanel::onClearTrail);
  connect(btn_reset_, &QPushButton::clicked, this, &MissionPanel::onResetRobot);
  connect(btn_clear_path_, &QPushButton::clicked, this, &MissionPanel::onClearPath);
  connect(btn_clear_obs_, &QPushButton::clicked, this, &MissionPanel::onClearObstacles);
  connect(btn_spawn_ped_, &QPushButton::clicked, this, &MissionPanel::onSpawnPedestrian);
}

MissionPanel::~MissionPanel() = default;

void MissionPanel::onInitialize()
{
  auto node_abs = getDisplayContext()->getRosNodeAbstraction().lock();
  node_ = node_abs->get_raw_node();

  cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/mission/command", 10);
  clear_obs_pub_ = node_->create_publisher<std_msgs::msg::Empty>(
    "/scan_sim/clear_obstacles", 10);
  ped_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
    "/scan_sim/spawn_pedestrian", 10);

  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/mission/status", 10,
    [this](std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      status_text_ = msg->data;
    });

  // 航点列表和已存路径是 latch 发布的，订阅端也用 transient_local 才能收到历史值
  auto latched = rclcpp::QoS(1).reliable().transient_local();
  wp_list_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/mission/waypoint_list", latched,
    [this](std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      waypoint_text_ = msg->data;
    });
  paths_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/mission/paths", latched,
    [this](std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      paths_text_ = msg->data;
    });

  // GUI 线程定时刷新
  poll_timer_ = new QTimer(this);
  connect(poll_timer_, &QTimer::timeout, this, &MissionPanel::pollTopics);
  poll_timer_->start(200);
}

void MissionPanel::pollTopics()
{
  if (h20_mode_ && !camera_sub_) {
    camera_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
      "/b2w_camera/front/image", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        camera_frame_ = std::move(msg);
        camera_received_ = std::chrono::steady_clock::now();
      });
  }
  std::string status, wps, paths;
  sensor_msgs::msg::Image::ConstSharedPtr frame;
  std::chrono::steady_clock::time_point received;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    frame.swap(camera_frame_);
    received = camera_received_;
    status = status_text_;
    wps = waypoint_text_;
    paths = paths_text_;
  }

  if (h20_mode_) {
    if (frame && frame->encoding == "rgb8" && frame->width && frame->height &&
      frame->step >= 3ULL * frame->width && frame->data.size() >= size_t(frame->step) * frame->height)
    {
      QImage image(frame->data.data(), frame->width, frame->height, frame->step, QImage::Format_RGB888);
      camera_label_->setPixmap(QPixmap::fromImage(image.scaled(
        camera_label_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation)));
    } else if (std::chrono::steady_clock::now() - received > std::chrono::seconds(2)) {
      camera_label_->setText("等待前摄图像");
    }
  }
  // 状态行格式: "坐标 (  12.34,  56.78) 朝向  90.0° | 航点 3 | 任务 ... | 轨迹 N 点"
  if (!status.empty()) {
    auto bar = status.find('|');
    std::string head = (bar == std::string::npos) ? status : status.substr(0, bar);
    std::string tail = (bar == std::string::npos) ? "" : status.substr(bar + 1);
    pose_label_->setText(QString::fromStdString(head));
    state_label_->setText(QString::fromStdString(tail));
  }

  // 航点列表：一行一个，行号即索引
  std::vector<std::string> lines;
  {
    std::istringstream iss(wps);
    std::string line;
    while (std::getline(iss, line)) {
      if (!line.empty()) {lines.push_back(line);}
    }
  }
  if (static_cast<int>(lines.size()) != wp_list_->count()) {
    int keep = wp_list_->currentRow();
    wp_list_->clear();
    for (size_t i = 0; i < lines.size(); ++i) {
      wp_list_->addItem(QString("%1.  %2").arg(i + 1).arg(
        QString::fromStdString(lines[i])));
    }
    if (keep >= 0 && keep < wp_list_->count()) {wp_list_->setCurrentRow(keep);}
  }

  // 已存路径下拉框
  std::vector<std::string> names;
  {
    std::istringstream iss(paths);
    std::string line;
    while (std::getline(iss, line)) {
      if (!line.empty()) {names.push_back(line);}
    }
  }
  bool same = (static_cast<int>(names.size()) == path_combo_->count());
  if (same) {
    for (size_t i = 0; i < names.size(); ++i) {
      if (path_combo_->itemText(static_cast<int>(i)) !=
        QString::fromStdString(names[i]))
      {
        same = false;
        break;
      }
    }
  }
  if (!same) {
    QString cur = path_combo_->currentText();
    path_combo_->clear();
    for (const auto & n : names) {
      path_combo_->addItem(QString::fromStdString(n));
    }
    int idx = path_combo_->findText(cur);
    if (idx >= 0) {path_combo_->setCurrentIndex(idx);}
  }
}

void MissionPanel::sendCommand(const std::string & cmd)
{
  if (!cmd_pub_) {return;}
  std_msgs::msg::String msg;
  msg.data = cmd;
  cmd_pub_->publish(msg);
}

// ---------------- 槽函数 ----------------

void MissionPanel::onDeleteSelected()
{
  // 从后往前删，避免删掉一个后行号错位
  auto items = wp_list_->selectedItems();
  std::vector<int> rows;
  for (auto * it : items) {rows.push_back(wp_list_->row(it));}
  std::sort(rows.begin(), rows.end(), std::greater<int>());
  for (int r : rows) {
    sendCommand("delete " + std::to_string(r));
  }
}

void MissionPanel::onClearWaypoints()
{
  sendCommand("clear");
}

void MissionPanel::onSavePath()
{
  QString name = path_edit_->text().trimmed();
  if (name.isEmpty()) {name = path_combo_->currentText();}
  if (name.isEmpty()) {return;}
  sendCommand("save " + name.toStdString());
  path_edit_->clear();
}

void MissionPanel::onLoadPath()
{
  QString name = path_combo_->currentText();
  if (name.isEmpty()) {return;}
  sendCommand("load " + name.toStdString());
  path_edit_->setText(name);
}

void MissionPanel::onDeletePath()
{
  QString name = path_combo_->currentText();
  if (name.isEmpty()) {return;}
  sendCommand("delete_path " + name.toStdString());
}

void MissionPanel::onStartMission()
{
  QString name = path_combo_->currentText();
  if (!h20_mode_ && !name.isEmpty()) {
    sendCommand("start " + name.toStdString());
  } else {
    sendCommand("start");
  }
}

void MissionPanel::onStopMission()
{
  sendCommand("stop");
}

void MissionPanel::onClearTrail()
{
  sendCommand("record clear");
}

void MissionPanel::onResetRobot()
{
  sendCommand(h20_mode_ ? "relocalize" : "reset");
}

void MissionPanel::onClearPath()
{
  sendCommand("clear_path");
}

void MissionPanel::onClearObstacles()
{
  if (clear_obs_pub_) {
    clear_obs_pub_->publish(std_msgs::msg::Empty());
  }
}

void MissionPanel::onSpawnPedestrian()
{
  if (ped_pub_) {
    std_msgs::msg::Float32 m;
    m.data = 0.0f;   // 0 = 用 scan_simulator 的默认距离（3.5m）
    ped_pub_->publish(m);
  }
}

// ---------------- 配置持久化 ----------------

void MissionPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  config.mapGetBool("H20Mode", &h20_mode_);
  camera_label_->setVisible(h20_mode_);
  btn_reset_->setVisible(true);
  btn_clear_obs_->setVisible(!h20_mode_);
  btn_spawn_ped_->setVisible(!h20_mode_);
  if (h20_mode_) {
    btn_reset_->setText("重定位");
    btn_reset_->setToolTip("保持机器人停稳：取消任务、刷新H20通讯端点并重新定位。弹出终端后只需输入密码；完成后不会自动续跑。");
    btn_start_->setText("▶ 执行当前航点");
    btn_start_->setToolTip("按航点列表执行；已保存路径请先点击载入选中");
  }
  QString name;
  if (config.mapGetString("mission_name", &name)) {
    path_edit_->setText(name);
  }
}

void MissionPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("mission_name", path_edit_->text());
  config.mapSetValue("H20Mode", h20_mode_);
}

}  // namespace daohang_rviz_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(daohang_rviz_panel::MissionPanel, rviz_common::Panel)
