# 巡检机器人 Web 系统

本机网页控制台用于启动机器人、建图、保存地图、编辑巡检路线和运行 Nav2 导航。项目沿用工作区已有的 ROS 2 launch 与驱动；ROS 网关只接收地图和定位，并调用 Nav2 Action。

## 启动环境

需要 Ubuntu 22.04、ROS 2 Humble、JDK 25、Maven、Node.js 22.12 或更新版本和 Redis。缺少 JDK、Maven 或 Redis 时运行 `sudo apt update && sudo apt install openjdk-25-jdk maven redis-server`。`start.sh` 会启动本机 Redis、构建 Vue 页面和 Spring Boot 服务。

```bash
cd /home/ubuntu/share/yuhesen/inspection_robot/web
./start.sh
```

浏览器打开 `http://localhost:8080`。局域网内其他电脑可使用运行 ROS 的电脑 IP 访问 `http://电脑IP:8080`。

初始管理员账号为 `admin`，默认密码为 `admin123`。启动前可设置自己的密码：

```bash
ADMIN_PASSWORD='your-password' ./start.sh
```

如果 ROS 工作区放在其他位置：

```bash
ROBOT_WORKSPACE=/绝对路径/inspection_robot ./start.sh
```

## 日常操作

1. 管理员登录，在“运行工作台”点击“启动整机”。
2. 点击“开始建图”，小车运行后在地图区域确认 SLAM 地图。
3. 输入地图名称并点击“保存地图”，YAML 和 PGM 会写入工作区的 `maps/`。
4. 选择保存的地图，点击“启动导航模式”。系统会结束 SLAM，再启动 Nav2 并加载该地图。
5. 在地图上选择初始位置，填写朝向角，点击“发布位姿”。
6. 管理员和普通用户都可在“路线管理”新建路线，在地图上添加点位，可拖动、排序、删除并修改朝向后保存。
7. 回到工作台选择路线，点击“开始导航”；导航任务可以取消。Nav2 返回成功后显示“到达成功”。

管理员拥有普通用户的全部功能，并额外管理整机、建图、地图保存和账号。

## 文件与数据

- `frontend/`：Vue 3 页面和地图画布。
- `backend/`：Spring Boot API、登录权限和进程管理。
- `ros/gateway.py`：单文件 `rclpy` 网关，监听本机 `127.0.0.1:8765`。
- `data/inspection_robot.db`：SQLite 用户、路线和导航记录。
- `data/logs/`：ROS launch 与网关输出。
- Redis：保存 Spring Session 登录会话和短期运行状态。
- 地图：保存在 ROS 工作区的 `maps/`。

首次创建的 SQLite 管理员密码以该次 `ADMIN_PASSWORD` 为准；后续修改环境变量不会覆盖已创建的管理员账号。Redis 仅在本机监听，不向局域网开放。

## 开发文档

- [可行性分析报告](docs/01-feasibility.md)
- [需求文档](docs/02-requirements.md)
- [概要设计文档](docs/03-overview-design.md)
- [详细设计文档](docs/04-detail-design.md)
