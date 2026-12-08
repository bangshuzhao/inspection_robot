# 概要设计文档

## 1. 设计目标

用少量清楚的模块把现有 ROS 机器人能力接入网页。驱动、SLAM 和 Nav2 保持在原 ROS 包中；Web 工程负责页面、业务数据和进程调用。

## 2. 系统结构

```mermaid
flowchart LR
  U[浏览器 Vue 3] -->|HTTP /api| B[Spring Boot 4.2]
  B --> D[(SQLite)]
  B --> R[(Redis)]
  B -->|启动 launch / 管理进程| L[ROS 2 launch]
  B -->|HTTP 127.0.0.1:8765| G[Python rclpy 网关]
  G <-->|ROS Topics 与 Action| N[ROS 2 / Nav2 / SLAM]
  L --> N
  L --> H[底盘与传感器驱动]
  M[工作区 maps/*.yaml、*.pgm] --> B
```

## 3. 模块职责

### 前端 `frontend/`

Vue 3 单页应用，包含登录、工作台、实时地图、建图与导航控制、路线编辑、任务记录和账号管理。路线点可拖动、排序、删除并修改坐标和朝向。地图画布把 ROS 占用栅格与机器人位姿绘制到同一坐标空间。

### 后端 `backend/`

Spring Boot 提供 REST API、登录授权、SQLite 数据访问和 ROS 进程管理。后端将前端请求转换为工作区 launch 命令或 ROS 网关 HTTP 请求。

### ROS 网关 `ros/gateway.py`

单文件 `rclpy` 节点订阅地图与定位，发布初始位姿，并管理 `NavigateThroughPoses` Action。HTTP 服务仅监听本机回环地址，供 Spring Boot 调用。

### 数据存储

- SQLite：用户、地图目录、路线、路线点、导航任务、操作记录。
- Redis：Spring Session 登录会话和 5 秒有效的运行状态快照。
- ROS 工作区：地图 YAML/PGM。
- Web `data/logs/`：各 launch 和 ROS 网关输出。

## 4. 技术选型

| 层 | 技术 |
|---|---|
| 页面 | Vue 3、Vite |
| API 与安全 | Java 25、Spring Boot 4.2、Spring Security |
| 登录会话 | Spring Session Redis |
| 业务存储 | SQLite、Spring JDBC |
| ROS 接入 | ROS 2 Humble、Python `rclpy` |
| 导航接口 | Nav2 `NavigateThroughPoses` |

## 5. 主要状态

整机状态由后端管理的 launch 进程确定：

```text
STOPPED --启动整机--> READY
READY --开始建图--> MAPPING
READY --选择地图并启动导航--> NAVIGATION
MAPPING --启动导航--> NAVIGATION
NAVIGATION --退出导航--> READY
任意运行状态 --关闭整机--> STOPPED
```

导航任务状态由 ROS Action 更新：

```text
SUBMITTED -> RUNNING -> SUCCEEDED
                    -> FAILED
                    -> CANCELING -> CANCELED
```

## 6. 核心数据关系

```mermaid
erDiagram
  ROUTE ||--o{ ROUTE_POINT : contains
  ROUTE ||--o{ NAVIGATION_TASK : runs
  APP_USER ||--o{ ROUTE : creates
  APP_USER ||--o{ NAVIGATION_TASK : starts
```

地图文件独立保存在工作区。路线和任务通过地图名关联到对应地图。

## 7. 安全设计

- 用户密码以 BCrypt 摘要保存。
- Redis 保存 HTTP 登录会话，使用 CSRF token 保护修改请求。
- 接口按 `ADMIN`、`USER` 角色限制整机、地图与路线操作。
- ROS 网关只监听 `127.0.0.1`，不直接开放给浏览器或局域网。

## 8. 部署结构

Web 后端、本机 Redis、ROS 网关和机器人 ROS 节点部署在同一台 Ubuntu 电脑。Spring Boot 同时提供编译后的 Vue 静态页面。浏览器访问 `http://电脑IP:8080`。

启动入口为 `web/start.sh`。它加载 ROS Humble 和工作区环境，启动 Redis，构建 Vue 与 Spring Boot，并运行服务。
