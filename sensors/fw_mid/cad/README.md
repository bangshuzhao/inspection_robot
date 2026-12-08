# FW-mid＋C32＋H30 实体 CAD

`FW-mid_C32_H30_assembly.step` 是彩色 STEP AP214 实体装配，单位为毫米。零件按底盘、型材框架、电源箱、C32 减震组件和 H30 分组。默认使用不带笔记本的实车布局，外接线缆省略。

## 参考与尺寸

- `reference/FW-mid_cable_removed.png` 是先对原照做局部蒙版去线得到的建模参考。原照中线缆遮挡的局部有补绘痕迹，尺寸判断同时用原照中可见的轮廓和用户补发的局部图。
- 左右上纵梁黑端盖的前缘都在 X = −200 mm，与各自立柱的前外侧面齐平。下方两根纵梁连端盖相对立柱前伸 144 mm。上述坐标和长度是模型值。
- 轴距 400 mm、轮距 420 mm、轮胎直径 240 mm 来自 FW-mid 用户手册。C32 壳体名义尺寸为直径 120 mm、高 110 mm，取自本地 C32 手册。外形总包络为 679 × 553 × 960 mm。
- H30 使用 `5.机械模型文件/WHEELTEC_H30传感器（金属外壳）.stp` 的原厂外壳和盖板实体，保留安装耳和螺孔。`WHEELTEC_H30_metal_original.stp` 是原件副本。H30 的外壳正面朝上，两侧带螺孔的安装耳贴在白色顶板上。接口朝向和安装位置按照片估计。雷达旁的 CAN 转 USB 盒和底盘顶板上的黑色小盒已从装配移除。顶板保留黄色贴纸。
- 40 mm 型材截面、梁长、电源箱、支架连接件和底盘壳体倒角为照片重建值。CAD 胎面用回转截面表达，细胎纹与电源箱面板文字用简化几何表示。未实测的数据应在用于加工前核对。

`FW-mid_CAD_views.dxf` 是从 STEP 提取的正面、侧面和俯视线稿，绘制比例为 1:1，单位毫米。`FW-mid_CAD_views.pdf` 便于直接浏览。

## 重新生成

`build_fw_mid_cad.py` 用 Open CASCADE 生成实体。需要 Python 和 `cadquery-ocp-novtk`，安装后可运行 `python3 build_fw_mid_cad.py`。如需另存带笔记本的粗略装配，可使用 `--laptop --output FW-mid_with_laptop.step`。
