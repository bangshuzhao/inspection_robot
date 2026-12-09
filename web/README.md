# 巡检机器人 Web 系统

本机网页控制台用于启动机器人、建图、保存地图、编辑巡检路线和运行 Nav2 导航。项目沿用工作区已有的 ROS 2 launch 与驱动；ROS 网关桥接地图、定位、实时点云与速度指令，并调用 Nav2 Action。

## 启动环境

需要 Ubuntu 22.04、ROS 2 Humble、JDK 25、Maven、Node.js 22.12 或更新版本和 Redis。首次部署需先在 ROS 工作区安装驱动依赖并完成 `colcon build`，生成 `install/local_setup.bash`。`start.sh` 默认使用 `web/` 的上一级作为工作区。每次启动会安装前端锁文件中的构建依赖，构建 Vue 页面与 Spring Boot 服务，然后复用已就绪的 Redis；默认本机 Redis 未运行时会自动启动。

导航的局部、全局代价地图都使用 `spatio_temporal_voxel_layer`。在新机器上安装包清单中的运行依赖后再启动。Ubuntu 22.04 的 ROS 2 Humble 可用 `sudo apt install ros-humble-spatio-temporal-voxel-layer` 安装该插件及 OpenVDB 依赖。在加载工作区环境的终端中，用 `ros2 pkg prefix spatio_temporal_voxel_layer` 核对插件可见性。

```bash
cd /home/ubuntu/share/yuhesen/inspection_robot/web
ADMIN_PASSWORD='设置你的管理员密码' ./start.sh
```

在启动 ROS 的本机浏览器打开 `http://127.0.0.1:8080`。Web 服务只监听本机地址。

FW-mid 底盘使用 `can0`，波特率为 500000 bit/s。小车停稳、急停可用时，点击「启动整机」：Web 仅在接口未启用、波特率不对或总线停用时重新配置，然后用 `candump` 最多监听 3 秒。没有收到帧就提示检查底盘供电和 CAN 线，不启动 ROS 整机。收到帧后仍需等车轮里程计和传感器就绪，才能开始建图。系统运行期间不会自动重置 CAN。

机器人主机需要 `can-utils`（`sudo apt install can-utils`）。若 Web 的 Linux 运行账号还没有 CAN 配置权限，用 `sudo visudo -f /etc/sudoers.d/inspection-robot-can` 增加这条规则（运行账号不是 `ubuntu` 时替换用户名）：

```sudoers
ubuntu ALL=(root) NOPASSWD: /usr/sbin/ip link set can0 down, /usr/sbin/ip link set can0 up type can bitrate 500000
```

Web 以普通用户运行，不读取或保存 Linux 密码。可用 `ip -details -statistics link show can0` 查看接口，用 `timeout 5s candump can0` 手动查看总线。

如果 ROS 工作区放在其他位置：

```bash
ROBOT_WORKSPACE=/绝对路径/inspection_robot ./start.sh
```

## 日常操作

1. 管理员登录，在“运行工作台”点击“启动整机”，等待页面显示底盘与传感器就绪。
2. 点击“开始建图”，用方向按钮遥控小车移动，在地图区域观察 SLAM 地图和实时点云。
3. 输入地图名称并点击“保存地图”。YAML 和 PGM 会写入工作区的 `maps/`，YAML 的 `mapping_start_pose` 记录本轮 SLAM 的首个有效位姿 `[x, y, yaw]`，角度单位为弧度。
4. 将车放回建图起点并对准当时的朝向。选择地图，保持勾选“使用建图起点作为初始位姿”，点击“启动导航模式”。系统加载地图后向 AMCL 发布该位姿，等待定位确认。
5. 车不在建图起点、朝向不同或旧地图未记录起点时，使用手动定位：在地图上选择当前位置，填写朝向角，点击“发布位姿”。
6. 在“路线管理”添加停靠点，可拖动、排序、删除并修改朝向。紫色箭头表示每个点的到点朝向，蓝色虚线表示访问顺序。
7. 回到工作台选择路线，点击“开始导航”。系统逐点发送单个 Nav2 目标；每点须返回成功、车轮里程计确认停稳，且定位在目标 10 cm、朝向 0.15 rad 内，才发送下一个点。Nav2 在单点内部先做障碍重规划和恢复；仍失败时原点重试一次，第二次仍无法到点才跳过并记录漏点。取消、定位失效或停车未确认时立即停止续发。只有全部点确认才显示“全部到达”；跳点后显示“完成（有漏点）”。导航任务可以取消。

管理员拥有普通用户的全部功能，并额外管理整机、建图、地图保存和账号。

## 文件与数据

- `frontend/`：Vue 3 页面和地图画布。
- `backend/`：Spring Boot API、登录权限和进程管理。
- `ros/gateway.py`：单文件 `rclpy` 网关，监听本机 `127.0.0.1:8765`。
- `data/inspection_robot.db`：SQLite 用户、路线和导航记录。
- `data/logs/`：ROS launch 与网关输出。
- Redis：保存 Spring Session 登录会话和短期运行状态。
- 初次启动时设置 `ADMIN_PASSWORD` 创建管理员；已有自定义密码不会被覆盖；若账号仍使用旧初始密码，首次升级时需设置 `ADMIN_PASSWORD` 替换。
- 地图：保存在 ROS 工作区的 `maps/`。

管理员已设置自定义密码后，后续直接执行 `./start.sh`。升级到带会话版本检查的构建时，用户需重新登录一次。此后普通重启沿用有效会话；重置密码、变更角色或停用账号会使该账号的旧会话失效。Web 和脚本自建的 Redis 默认监听本机；如设置 `REDIS_HOST` 或 `REDIS_PORT`，请确保对应实例可用。

## 开发文档

- [可行性分析报告](docs/01-feasibility.md)
- [需求文档](docs/02-requirements.md)
- [概要设计文档](docs/03-overview-design.md)
- [详细设计文档](docs/04-detail-design.md)
- [v1.1.0 更新说明](docs/05-v1.1-update.md)
