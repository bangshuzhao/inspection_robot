# 实车传感器资料与外参

整理日期：2026-12-04。这里是资料副本和配置快照，不是新的ROS驱动包；原文件保留未动。

## 目录

| 位置 | 内容 |
| --- | --- |
| [extrinsics.yaml](extrinsics.yaml) | 当前模型的TF边、四元数、相对底盘位姿、高差、IMU时间补偿和外参来源状态 |
| `c32/` | C32 V3.1.2用户手册、视场示意及3D页面 |
| `h30/` | 完整H30厂家资料：用户手册、通信协议、ROS SDK、工具、原理图、机械模型及例程 |
| `astra/docs/` | Astra Mini S中英文规格书、本机识别索引 |
| `astra/OpenNI_SDK/` | 原OpenNI SDK副本，接口文档在`Doc/` |
| `astra/installation/` | 安装、联合视场、盲区图、内嵌安装候选及相机重建STEP |
| `astra/capture.json` | 历史采样摘要，含CameraInfo的K、D和图像编码等原始记录 |
| `astra/静止验收_20261130.json` | 历史静止数据链检查，不是当前运动验收 |
| `fw_mid/` | FW-mid V2.2.5与V2.3.3手册 |
| `fw_mid/cad/` | 历史FW-mid/C32/H30重建装配、尺寸图与限制说明 |
| `calibration/current/` | 当前配置原样快照：车体URDF/DAE、robotcar实车配置、robot雷达过滤配置、相机参数、udev规则 |
| `calibration/c32_base/` | 当前雷达安装值的run01来源及平面诊断 |
| `calibration/c32_imu_run04/` | run04候选外参、拟合JSON、结果图 |
| `calibration/c32_astra_joint/` | 相机02/03联合候选、投影图、残差诊断与原始结论 |

`COLCON_IGNORE`用于排除厂家SDK内的ROS示例，避免colcon扫描出重复包。
未复制build/install/log、仿真工程、导航录像或旧标定大包。

## 外参读法

所有平移以米、RPY以弧度表示，四元数顺序为`[x,y,z,w]`。
对`parent -> child`，公式为`p_parent = R @ p_child + t`，即child原点在parent中的位姿；不是把parent点变到child的逆变换。
旋转顺序为`Rz(yaw) @ Ry(pitch) @ Rx(roll)`，车体轴为前X、左Y、上Z。

TF主链：

```text
base_footprint
└── base_link
    ├── laser_link
    │   ├── imu_link
    │   └── camera_link -> 相机驱动内部TF
    └── laser_scan（虚拟扫描坐标）
```

- 当前`robot`运行使用的雷达和自过滤配置仍在`../src/lslidar_driver/params/lslidar_cx.yaml`。
- 本目录里的`real.yaml`等文件是归档快照，不会自动被launch加载。整理资料没有迁移或启动IMU、相机、底盘驱动。
- IMU时间戳补偿来自旧`robotcar`配置：`imu_stamp_offset_sec=-0.0083`，是软件补偿，不是PTP硬同步；目前未在只有雷达的`robot`链路运行。
- `camera_link`不是相机光学坐标系。内部RGB/深度TF由Astra驱动负责，不重复发布。原始CameraInfo摘要未记录自身frame/分辨率时，不从其他图像猜填。
- URDF是原样快照，mesh仍使用原`fw_mid_bringup`包URI；这里不是可直接启动的新模型包。STEP、网页和安装图属于历史重建/候选，不据此改TF。

## 参数状态：正在使用不等于已经通过标定验收

- 底盘到雷达：当前URDF与`robot`过滤器一致，但原run01文件明确写了未通过对齐验收。
- 雷达到IMU：当前URDF采用run04候选，原记录为`stationary_preview`及`diagnostic_fit_review_before_use`；高差和模型留出范围均保留在汇总中，没有填零。
- 雷达到相机：当前URDF采用02/03联合候选，原记录为`stationary_preview`，诊断说明未通过正式部署验收。
- `base_footprint -> base_link`的0.12m来自现有模型，本次没有重新实测。

## 原始资料来源

以下相对路径的共同根目录为`/home/ubuntu/share/yuhesen/`：

| 归档内容 | 原始位置 |
| --- | --- |
| C32手册 | `1. 镭神智能_C32_用户手册_V3.1.2_20221024.pdf` |
| H30完整资料 | `WHEELTEC_H30惯导产品资料_20250515/` |
| 相机规格书与SDK | `小车补充/astra_ws/docs/`、`小车补充/astra_ws/references/OpenNI_SDK/` |
| 安装与视场图 | `小车补充/`、`小车补充/Astra_Mini_S_内嵌安装候选/` |
| 相机历史记录/重建 | `robotcar/picture/`、`robotcar/picture/local_data/`、`robotcar/picture/cad/` |
| 底盘手册与CAD | 根目录FW-mid手册、`FW-mid_源码分析/manuals/`、`FW-mid_CAD/` |
| 当前模型、参数与规则 | `robotcar/src/fw_mid_bringup/`、`robot/src/lslidar_driver/params/` |
| 标定候选 | `robotcar/relativeCalibration/legacy_bringup/config/` |
| run01诊断 | `robotcar/relativeCalibration/local/run01/` |
| run04及相机联合诊断 | `robotcar/relativeCalibration/local/field_review/` |

各子目录中的历史说明原样保留；其旧启动命令、相对链接和历史结论不能当成`robot`当前操作步骤。
