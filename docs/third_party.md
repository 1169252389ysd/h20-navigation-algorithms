# 第三方来源

`robot_ws/src/unitree_api` 和 `unitree_go` 来自 [Unitree 官方 unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)，固定提交 `668d1ec5a05d1c38d3306bdca7d59f2ba3581a88`。随包保留上游 LICENSE；未引入上游机器人示例或 CycloneDDS 私有构建。

Nav2、ROS 2、RViz 和 CycloneDDS 通过 Ubuntu/ROS 软件源安装，部署脚本记录实际版本。其源码和许可证由对应上游维护。

打包修改：两个 Unitree 包的 `.msg` 保持上游原样；CMake 仅移除未使用的 Connext DDS IDL 额外生成步骤和上游 lint 步骤，使用标准 rosidl 生成 CycloneDDS/Fast DDS 的 ROS 2 消息绑定。
