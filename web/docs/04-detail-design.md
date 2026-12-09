# 详细设计文档

## 1. 工程目录

```text
web/
├── frontend/                 Vue 页面、API 客户端、地图画布
├── backend/
│   └── src/main/
│       ├── java/com/inspectionrobot/web/
│       │   ├── AuthController.java
│       │   ├── UserController.java / UserService.java
│       │   ├── RobotController.java
│       │   ├── RobotProcessService.java
│       │   ├── MapService.java
│       │   ├── RouteController.java / RouteService.java
│       │   └── RosGatewayClient.java
│       └── resources/         application.yml、schema.sql
├── ros/gateway.py             ROS 2 与后端之间的单文件网关
├── docs/                      项目设计与版本更新文档
├── data/                      SQLite、日志和 ROS 进程组记录
├── start.sh
└── README.md
```

## 2. 登录与授权

1. 前端请求 `/api/csrf` 获取 CSRF token。
2. 前端向 `/api/login` 提交账号和密码。
3. Spring Security 使用 `UserService` 查询 SQLite 用户并校验 BCrypt 密码。
4. 登录会话存入 Redis，有效期 12 小时。
5. 后续 API 根据角色限制操作：管理员接口使用 `hasRole('ADMIN')`，路线写接口允许 `USER` 和 `ADMIN`。

首次启动时通过环境变量 `ADMIN_PASSWORD` 创建 `admin` 账号；没有默认密码。管理员账号写入 SQLite，已有账号不会被环境变量覆盖。

## 3. 地图工作流

### 建图与保存

1. 管理员请求 `POST /api/system/start`，后端启动 `robot_bringup start_car.launch.py`。
2. 管理员请求 `POST /api/mapping/start`，后端启动 `robot_bringup mapping.launch.py`。
3. 网关订阅 `/map` 和 `/pose`；前端定时读取运行状态，并在地图更新时读取 `/api/robot/map`。
4. 管理员请求 `POST /api/maps/save`。后端调用 `nav2_map_server map_saver_cli`，把地图写入工作区 `maps/<name>.yaml` 和 `maps/<name>.pgm`。

### 地图选择与定位

1. `GET /api/maps` 扫描工作区的 YAML 地图。
2. 前端读取对应 PGM，并按照地图分辨率、原点和像素数据绘制。
3. 点击地图时，前端把画布坐标换算为 `map` 坐标。
4. 用户选定朝向后请求 `POST /api/robot/initialpose`，网关向 `/initialpose` 发布 `PoseWithCovarianceStamped`。
5. 导航阶段网关读取 `/amcl_pose`，并在画布中显示机器人位置。

## 4. 路线与导航

路线保存在 `route` 和 `route_point` 表。点位按 `seq` 排序，包含 `x`、`y`、`yaw`。编辑时可在画布拖动点位、用上下按钮排序、删除单点，或直接修改坐标和朝向角。

启动路线时：

1. 前端请求 `POST /api/navigation/start`，提交路线 ID。
2. 后端检查路线所属地图是否等于当前运行地图。
3. 后端将路线点传给 ROS 网关。
4. 网关创建 `NavigateThroughPoses.Goal`，把每个路线点转换为 `PoseStamped` 并发送给 `/navigate_through_poses`。
5. Nav2 Action 反馈剩余距离和最终状态；后端同步任务记录，前端显示状态。
6. 取消任务调用 `POST /api/navigation/{id}/cancel`，网关请求取消当前 Action。

Nav2 返回 `SUCCEEDED` 时页面显示“到达成功”；返回其他终态时显示失败或取消状态。失败状态同时提示人工检查定位、障碍物和底盘状态。

## 5. API 清单

| 方法 | 路径 | 功能 |
|---|---|---|
| GET | `/api/csrf` | 获取 CSRF token |
| POST | `/api/login` | 登录 |
| POST | `/api/logout` | 退出登录 |
| GET | `/api/me` | 当前用户和角色 |
| GET | `/api/runtime` | 整机、ROS、地图和任务运行状态 |
| POST | `/api/system/start`、`/api/system/stop` | 启停整机 |
| POST | `/api/mapping/start`、`/api/mapping/stop` | 启停建图 |
| GET | `/api/maps` | 地图列表 |
| GET | `/api/maps/{id}/image` | 读取地图 PGM |
| POST | `/api/maps/save` | 保存建图结果 |
| POST | `/api/navigation/prepare` | 选择地图并启动 Nav2 |
| POST | `/api/navigation/stop` | 退出导航模式 |
| POST | `/api/robot/initialpose` | 发布初始位姿 |
| POST | `/api/navigation/start` | 执行路线 |
| POST | `/api/navigation/{id}/cancel` | 取消路线任务 |
| GET | `/api/navigation/{id}` | 查询任务状态 |
| GET | `/api/navigation/tasks` | 查询最近 50 条导航记录 |
| GET/POST/PUT/DELETE | `/api/routes` | 查询和维护路线 |
| GET/POST/PUT | `/api/users` | 管理账号 |

## 6. 数据表

- `app_user`：用户名、密码摘要、角色、启用状态。
- `map_catalog`：从地图 YAML 读取的文件路径、分辨率和原点信息。
- `route`：路线名称、地图、创建者和时间。
- `route_point`：路线点的顺序、坐标与朝向。
- `navigation_task`：网关任务 ID、路线、地图、发起人、状态和结果。
- `operation_log`：账号、整机、地图和路线操作记录。

数据库文件默认为 `web/data/inspection_robot.db`。可通过 `ROBOT_DATA_DIR` 改变数据目录。

## 7. 运行状态与日志

`GET /api/runtime` 汇总进程状态和 ROS 网关状态，并将快照写入 Redis 的 `robot:runtime`，有效期 5 秒。前端每 1.2 秒刷新工作台。

运行日志位于 `web/data/logs/`：

- `car.log`：整机 launch。
- `mapping.log`：SLAM launch。
- `navigation.log`：Nav2 launch。
- `map-saver.log`：地图保存过程。
- `ros-gateway.log`：ROS 网关。

## 8. 启动与停止

运行环境：Ubuntu 22.04、ROS 2 Humble、JDK 25、Maven、Node.js 22.12+ 和 Redis。

```bash
cd /home/ubuntu/share/yuhesen/inspection_robot/web
./start.sh
```

`start.sh` 会加载 ROS 环境，检查本机 Redis；服务未运行时启动 Redis，然后按锁文件安装前端依赖，构建前端与后端并运行 Spring Boot。Web 服务绑定 `127.0.0.1:8080`。

退出 Web 服务使用 `Ctrl+C`。后端退出时先结束 SLAM/Nav2 launch，再发布并确认零速度，最后结束底盘与 ROS 网关进程组。各进程组的唯一标记保存在 `data/ros-process-groups`，Web 异常退出后再次启动会回收记录内仍存活的进程组。整机也可以在网页中由管理员关闭。

## 9. 验收步骤

1. 使用管理员账号登录，检查工作台显示在线状态。
2. 启动整机，启动建图，观察实时地图与机器人位置。
3. 保存地图，确认工作区生成 YAML 和 PGM。
4. 选择该地图并启动导航模式，设置初始位姿。
5. 使用管理员和普通用户分别创建路线，在地图上添加停靠点并保存。
6. 启动路线，检查 Nav2 执行状态、剩余距离和到达结果；执行取消操作。
7. 确认管理员和普通用户都能新建、编辑、删除路线；确认普通用户不能启动整机。


## 10. v1.1 状态、点云与遥控

`GET /api/runtime` 汇总 ROS 网关状态与 launch 生命周期。整机就绪要求底盘、雷达、IMU、相机等关键驱动节点在线，且底盘里程计和雷达点云持续更新；建图状态要求 `slam_toolbox`、SLAM 位姿和地图数据可用；导航状态要求底盘就绪且 Nav2 导航 Action Server 可响应。

初始位姿发布后，网关等待时间戳更新的 `/amcl_pose`。切换导航地图时清除上一轮定位确认。导航 API 在服务端和 ROS 网关各检查一次底盘、Nav2 与定位状态。

点云按消息时间戳用 TF 变换到 `map`，叠加在主页地图。网关把变换后的点投到 `OccupancyGrid`，以周围一格内存在占用值不低于 50 的栅格作为命中，返回 `matchScore`。该比例只显示地图一致性，不回写机器人位姿。

管理员建图页面通过 `POST /api/robot/cmd_vel` 进行按住式遥控；后端仅在建图模式接受非零速度，松开按钮发布零速度。停止 Nav2 或 SLAM 时，后端先等待对应 launch 进程组退出，再发布并确认零速度；整机关闭时随后停止底盘进程组，并更新任务终态。
