# h20-navigation-algorithms
基于B2W的建图定位导航算法开发

适用于 Ubuntu 22.04、ROS 2 Humble 和 Unitree B2W 接口。机载规划、局部控制与航点队列以 2026-12-07 核对的 H20 运行版本为基线。电脑端包含与它配套的 RViz 操作面板和重定位工具。使用者需提供自己的二维占用地图、设备地址及传感器外参。

## 算法入口

| 环节 | 输入与作用 | 源码 |
|---|---|---|
| 定位扫描和避障扫描 | 从点云分别生成定位用的二维扫描和按离地高度过滤的障碍扫描 | [点云处理](robot_ws/src/b2w_pointcloud_utils)、[定位启动](robot/route/localization_static.launch.py) |
| 重定位 | 在地图中搜索候选位置与朝向，比较多帧扫描贴合度、相似候选和机身静止状态，通过后发布初始位姿，歧义时支持 RViz 手动标注 | [匹配打分](scripts/h20_scan_match.py)、[自动初始化](scripts/h20_auto_localize.py)、[机载匹配](scripts/h20_onboard_localize.py)、[重定位操作](scripts/h20_relocalize.py) |
| 连续定位 | AMCL 用机身里程计预测、用扫描校正，在地图坐标系输出位姿；健康节点监测协方差与时效 | [AMCL 配置与健康监测](robot_ws/src/b2w_localization) |
| 全局和局部导航 | Nav2 Smac 规划，沿规划路径检查车身扫掠范围，自定义 DWB 插件处理朝向、候选弧线、窄道和到点控制 | [规划与任务](robot/route)、[局部控制器](robot_ws/src/b2w_terminal_dwb)、[运行参数](robot/route/nav2_live.yaml) |
| 机载任务及输出 | H20 保存已接受的多航点任务与进度，向导航器派发下一点；速度适配、门控和底盘桥接在机载端执行 | [任务队列](scripts/h20_onboard_queue.py)、[速度适配](robot/route/speed_adapter_core.py)、[保护](robot_ws/src/b2w_safety) |
| 操作电脑 | RViz 选点、提交任务、查看进度、请求重定位和录制。断开后，已提交队列由 H20 持有，能否继续取决于机载定位与控制状态 | [RViz 面板](rviz_plugin/src)、[队列客户端](scripts/h20_queue_client.py)、[操作入口](start_h20_rviz.sh) |

## 环境与构建

在已经安装 ROS 2 Humble 的 Ubuntu 机器上执行。依赖和打包的 Unitree 消息来源见[第三方说明](docs/third_party.md)。

```bash
bash deploy/install_dependencies.sh
bash deploy/build.sh robot       # H20
bash deploy/build.sh operator    # 操作电脑
# 单机离线构建两个角色可执行 bash deploy/build.sh all
```

H20 需要原厂雷达、机身运动反馈、IMU 和运动接口。默认的话题包括 `/rslidar_points`、`/sportmodestate`、`/dog_imu_raw` 和 `/api/sport/request`。传感器安装关系见 [URDF](robot_ws/src/b2w_description/urdf/b2w.urdf.xacro)。

## 使用自己的地图与设备配置

1. 在 H20 上准备地图 YAML 及其引用的栅格图，确保两者路径对应。地图坐标系用于所有航点。
2. H20 运行 `python3 deploy/configure_robot.py --interface 网卡名`，需要单播发现时可重复传 `--peer 地址` 添加本设备的 DDS 对端。DDS 接收缓冲设置见 [sysctl 配置](deploy/99-b2w-navigation.conf)。
3. 在操作电脑把 [operator.example.json](config/operator.example.json) 复制为 `config/operator.json`，填写自己的 SSH 主机、用户名、H20 上的仓库和地图绝对路径。首次 SSH 登录时核对主机指纹。
4. 构建后在操作电脑执行 `./start_h20_rviz.sh --check` 检查界面配置。H20 的离线预检先加载 ROS 和 `robot_ws/install/local_setup.bash`，再运行 `python3 deploy/preflight.py robot --map /absolute/path/map.yaml`。现场运行还需正确的 DDS 网络、传感器外参和设备控制权。
5. 操作电脑的 `./start_h20_rviz.sh --preview` 可连接 H20 并打开 RViz 预览；需操作员核对定位后再使用执行模式。仅查看代码或跑测试可使用下方离线命令。

## 离线检查

```bash
source /opt/ros/humble/setup.bash
source robot_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=103 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
bash robot/route/run_h20_checks.bash
/usr/bin/python3 -m pytest -q tests
ctest --test-dir robot_ws/build/b2w_terminal_dwb --output-on-failure
```

运行配置使用仓库相对路径定位 ROS 包、行为树和队列程序。操作电脑和 H20 上可使用不同的安装目录。机载端的实验目录、实际任务队列、设备凭据及现场数据均由使用者在本机单独管理。
