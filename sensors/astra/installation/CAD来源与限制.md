# FW-mid 真机彩色 CAD

- `FW-mid_run01.step`：带零件名和颜色的整车装配；相机使用 02/03 联合候选固定在重新布置的前横梁上，电源位于框架内。底盘原点为 `base_axle_center`，单位 mm；+X 朝车头、+Y 朝车左、+Z 朝上。
- `Astra_Mini_S_photo_reconstruction.step`：相机单件，原点设在裸模组的 CAD 基准中心，+X 朝光学面，不是 ROS 光学坐标系。
- 从 `../外参测量工作台.html` 切换整车、C32、H30、相机装车、相机正面和背面。工作台使用本地 PNG 预览，STEP 本体在 CAD 软件中旋转查看。实物对照照片只在本机保留。

## 模型依据及限制

| 零件 | 几何来源 | 安装依据 |
| --- | --- | --- |
| FW-mid | 厂家 ROS 2 描述包中的 STL，按配套 URDF 变换后转换成原始三角面 STEP | 地面原点上移至轴高 120 mm |
| C32 | 手册尺寸 + 照片重建；窗口中部为扫描参考点的机械代理 | `sensor_extrinsics.lidar_run01_preview.yaml`，未通过标定验收 |
| H30 | 原厂金属壳体 STEP | 照片估计壳体中心为 `[-20, +220, +350]` mm，按现场确认朝向车头 |
| Astra Mini S | 奥比中光 V1.1 工程图 + 908/909 实拍轮廓与分色 | 02/03 联合候选；横梁安装关系参照 939–941 |
| 型材、电源、接线盒 | 按 928/939/940/941 重建可见型材、左侧分隔立柱、角码、电源面板、接线盒和线束 | 尺寸与线束路径是模型估计，未量隐藏件 |

相机的结构图入口在[奥比中光下载中心](https://www.orbbec.com.cn/index/Download2025/info.html?cate=121&id=1)，未从该入口取得可验证的 Mini S 原厂 STEP。建模基准来自[奥比中光 V1.1 工程图（经销商托管）](https://cdn-reichelt.de/documents/datenblatt/C300/ORBBEC_ASTRA_MINI_S.pdf)：本体名义尺寸 80 × 20 × 20 mm，带耳总宽 84.9 mm，耳孔中心距 81.7 mm，两端光学件中心距 55 mm。机上散热块、镜头外观、PCB 器件和出线是实拍重建，不是生产图。小 RGB 镜头玻璃前表面中心是本模型的光学原点代理，不代表厂家内部光心的机械尺寸。

## 重新生成（当前工作区）

依赖 NumPy、PyYAML、VTK 和 `cadquery-ocp`；本机生成时使用 VTK 9.3.1、OCP 7.8.1.1.post1。脚本还引用 `robotcar` 同级 `FW-mid_CAD/` 下的 `build_fw_mid_cad.py` 和 `WHEELTEC_H30_metal_original.stp`。在依赖已安装的 Python 环境中从 `robotcar/` 运行：

```bash
python3 picture/cad/build_assembly.py
```

生成成功后一起替换整车 STEP、各视角图片和 `tf_scene.js`。不能只更新 TF 数据而保留旧模型。CAD 构建不写 ROS 参数，不发布 TF。本机的 CAD 依赖位于 `/home/ubuntu/share/jixiebifangzhen/tmp/cad-libs`；如果普通 Python 无法导入 OCP，可在上述命令前加 `PYTHONPATH=/home/ubuntu/share/jixiebifangzhen/tmp/cad-libs`，并用 `/usr/bin/python3`。

## TF 预览与 ROS 发布

动态 3D、静态 TF 和 STEP 都使用同一条 `base_axle_center → laser_link → camera_link → camera_color_frame → camera_color_optical_frame` 链。当前 RGB 镜头参考点约 `[324.73, 35.34, 558.44] mm`；其扫描原点到镜头的模型距离约 `420.5 mm`。底盘 → 雷达仍为 run01 预览，H30 为照片估计的壳体中心。

按 939–941 重建前部型材架。前立柱随前横梁前移，上、下纵梁及侧梁跟随衔接；相机两侧安装耳经短转接块和银色背板接到前横梁，电源不参与固定。电源沿用照片的黑色圆角外壳、橙色通风区、提手和前面板，独立落在框架内的甲板托盘。当前横梁外侧平面 X≈296.94 mm，电源面板 X≈244.94 mm；该 X 差值不等于最小净空。模型尺寸、承载能力和加工公差没有现场验证。

按截图修订电源舱：移除车右（−Y）的中段纵向侧梁，并去掉车尾两处上层外伸短梁及对应端盖；保留车左（+Y）的中段侧梁和分隔立柱、两侧主立柱、下层纵梁、前相机横梁和电源底托。相机、电源和传感器的装配位姿不变。工作台的「右后侧 · 电源舱」可对照这版结构。

ROS 仅新增 `laser_link → camera_link`；Astra 驱动继续拥有下游内部边。ROS 和网页使用同一份 [`c32_astra_joint_preview.yaml`](../../relativeCalibration/legacy_bringup/config/c32_astra_joint_preview.yaml)。换相机、改名或切换相机内部 TF 模式后要重新核对，不能照搬。该候选用于静止检查，不接 Nav2/SLAM；不要与另一个发布 `camera_link` 父边的 launch 并用。

在驱动已运行且没有重复发布的前提下，另开终端从仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch relativeCalibration/legacy_bringup/launch/c32_astra_joint_preview.launch.py
```

核对：`ros2 run tf2_ros tf2_echo camera_color_optical_frame laser_link`。其平移应为 `[0.013933, -0.312121, -0.281499] m`。RViz 可选 `laser_link` 为 Fixed Frame。

以后更改雷达或相机外参后，重新运行 `python3 picture/cad/build_assembly.py` 并刷新工作台。若直接改了联合 YAML 中的 `rgb_optical_from_laser` 而未同步换算 `laser_to_camera_link`，脚本会报错并保留上一版输出，不会把互相矛盾的数据画进同一个模型。

## 动态 3D 与测距

打开工作台的「动态 3D / 测距」，浏览器支持 WebGL 2 时可直接离线使用，不依赖 CDN、ROS 或服务器。

- 拖动旋转、滚轮缩放、Shift+拖动平移。视角按钮提供 RGB 近景、俯视、左视和右后侧电源舱。
- 试调 RGB 相对当前候选的六个增量。XYZ 用底盘轴（mm）；RPY 为围绕 RGB 光学原点的底盘固定轴旋转（°）。这些增量只保留在当前页面，不写 YAML、不发布 TF；「清零试调」恢复 02/03 候选与横梁贴合的装配。试调只移动相机、轴和相机上的测距点，不会改框架及电源。
- 「点选测距」取视线击中的最近模型表面，当作 A、B；可从下拉框选 C32、RGB、H30、底盘轴高中心或地面参考点；默认显示 C32 到 RGB 的距离。读数含三维直线长度、底盘轴分量、水平距离、高差和端点坐标。相机端点会随试调的模组位置移动。点中表面所得值是模型近似，不是现场计量。

`build_assembly.py` 从同一批实体生成 `cad_mesh.js`、STEP、静态截图及 TF 场景；更新正式预览配置后仍用一次构建同步整套资产。

## 历史预览：C32–H30 run03

前版工作台「IMU 实录外参」展示候选 RPY、四元数、水平偏移和原始验证图。动态 3D 默认打开「H30 候选」，静态 TF 在 `laser_link → imu_link` 分支显示同一组旋转和水平偏移。紫色实线从 C32 指向水平投影，紫色虚线表示竖向位置未定；绘图用 run01 雷达姿态接到 CAD，沿虚线把姿态标记画在壳体附近。STEP 的实体、H30 壳体测距点和 ROS 发布不变。这个标记不是一个可测距、可发布的三维位置。底盘条件姿态只在结果区单独列出。

历史资产可从仓库根目录用 `/usr/bin/python3 picture/cad/export_imu_preview.py` 刷新归档数据和验证图（当前页面默认使用 run04）。脚本默认读取 `relativeCalibration/local/field_review/c32_imu_motion_03/`，也可传入另一个包含 `partial_extrinsics.json` 和 `partial_extrinsics.png` 的结果目录；只接受 H30 高差与底盘平移为空的部分候选。不读取或复制 bag。

## 当前预览：C32–H30 run04

工作台默认用 run04 的 `laser_link → imu_link` 完整候选，run03 部分候选保留为历史记录。点击「C32–H30 高差」可同时看到雷达原点、H30 原点和棕色尺寸线；标出的 `ΔH` 是雷达水平化系的 H30 减 C32，既不是原始雷达 Z，也不是 CAD 底盘 Z。双箭头的端点来自候选，不从照片壳体中心取值。测距选择中壳体中心与 run04 原点分别列出；实体 STEP 仍按照片贴装，不能用未经验证的底盘组合位姿挪动实体。

`/usr/bin/python3 picture/cad/export_imu_run04.py` 从 run04 报告同时更新网页源数据、验证图和 [`c32_imu_run04_preview.yaml`](../../relativeCalibration/legacy_bringup/config/c32_imu_run04_preview.yaml)。这是归档预览配置，直接从文件读取；不改当前实车 URDF。数据导出不启动 ROS。

车辆静止且确认没有其它 `imu_link` 发布者后，才能显式启动单边预览：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch relativeCalibration/legacy_bringup/launch/c32_imu_run04_preview.launch.py allow_approximate:=true
# 另一个已加载相同 ROS 环境的终端：
ros2 run tf2_ros tf2_echo laser_link imu_link
```

该预览不启动传感器或底盘、不改时间戳，不发布 `base_link → imu_link`；不要和已发布 `imu_link` 的照片外参、实测外参或机器人模型重复发布。不能把此候选当成已验收的导航配置。
