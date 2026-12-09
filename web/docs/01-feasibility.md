# 可行性分析报告

## 1. 项目目标

inspection_robot 已能通过 ROS 2 launch 启动整机、SLAM 和 Nav2。当前操作依赖命令行与 RViz。本项目在本机增加网页工作台，用地图编辑巡检路线，并查看机器人位置和导航结果。

## 2. 现有工程分析

工作区为 ROS 2 Humble，机器人相关功能由 `robot_bringup` 和各驱动包提供：

- `start_car.launch.py` 启动底盘、雷达、相机、IMU、模型和状态估计等节点。
- `mapping.launch.py` 启动 SLAM Toolbox。
- `navigation.launch.py` 启动 Nav2，并通过 `map` 参数加载地图。
- `config/slam.yaml` 和 `config/nav2.yaml` 分别保存建图与导航参数。
- 机器人模型、驱动和 Nav2 仍由 ROS 工作区编译，本项目只调用已有 launch 和 ROS 接口。

## 3. 技术可行性

采用 Vue 3、Spring Boot 4.2、Java 25、Redis、SQLite 和 Python `rclpy`。浏览器访问 Spring Boot；后端管理 ROS launch 进程、账号、路线和任务；ROS 网关读取地图与位姿，并发送导航 Action。

地图编辑直接使用 `OccupancyGrid` 的分辨率和原点换算地图坐标。路线点通过 Nav2 `NavigateThroughPoses` Action 逐点执行。建图、地图保存、定位和 Nav2 均沿用现有 ROS 包，工程边界清楚，技术链路可实现。

## 4. 部署与使用可行性

系统部署在运行 ROS 2 的 Ubuntu 电脑上。浏览器在运行 ROS 的同一台电脑访问；ROS、Web 后端和机器人驱动由同一台电脑管理，Web 服务只绑定本机地址。Redis 保存登录会话和短期运行状态，SQLite 保存账号、路线、任务和操作记录，地图文件保存在工作区 `maps/`。

Vue 页面由 Spring Boot 一起提供，启动后只需打开浏览器，无需单独部署前端服务。

## 5. 成本与项目边界

项目使用现有机器人、ROS 工作区和开源运行组件，首期不需要云服务器、外部认证平台或商业导航服务。主要工作是界面开发、ROS 接口联调和实际场景验收。

本系统负责网页操作和状态呈现，运动控制、安全避障与定位仍由底盘驱动及 ROS 2/Nav2 完成。首期不包含远程云控、自动故障诊断、用户自助注册和多机器人调度。

## 6. 可行性结论

按现有 ROS 2 工作区实现本地单机器人 Web 控制台具备技术和部署可行性。前后端工程已建立并完成构建；实车运行效果需在机器人电脑上启动 Redis 与 ROS 工作区后联调确认。

## 7. 验收依据

以《02-需求文档.md》的功能验收项为准：账号权限、整机启停、建图与地图保存、地图选择、路线编辑、Nav2 导航、位置显示和失败提示。
