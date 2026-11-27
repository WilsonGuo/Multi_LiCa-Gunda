# Multi-LiCa 分阶段配置与启动说明

## 1. 文件结构

```text
config/
├── params_comm.yaml    # 公共参数
├── params_init.yaml    # 粗标定专用参数
└── params_calib.yaml   # 精标定专用参数

launch/
├── calibration_init.launch.py   # 粗标定入口
└── calibration_calib.launch.py  # 精标定入口
```

启动文件按以下顺序加载参数：

```text
公共参数 → 模式参数
```

如果两个文件包含同名参数，后加载的模式参数生效。

## 2. 公共参数

编辑：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/config/params_comm.yaml
```

该文件用于配置：

- 点云 Topic；
- 主雷达 Frame ID；
- 每轮采集帧数；
- 输出目录；
- GICP/RANSAC 公共算法参数；
- TF、PCD、可视化和基座设置。

一般不需要在粗标定和精标定之间修改该文件。

## 3. 粗标定

编辑：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/config/params_init.yaml
```

填写手工测量的初始外参：

```yaml
runs_count: 1
livox_frame_183: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
livox_frame_145: [-0.160, -0.175, -0.055, 0.0, 0.0, 180.0]
max_corresp_dist: 1.0
results_file: results_init.txt
```

启动：

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 launch multi_lidar_calibrator calibration_init.launch.py
```

粗标定结果：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/output/results_init.txt
```

## 4. 精标定

从 `results_init.txt` 读取：

```text
calibrated xyz
calibrated rpy
```

将这六个数填写到：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/config/params_calib.yaml
```

例如：

```yaml
runs_count: 3
livox_frame_183: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
livox_frame_145: [粗标定x, 粗标定y, 粗标定z, 粗标定roll, 粗标定pitch, 粗标定yaw]
max_corresp_dist: 0.3
results_file: results_calib.txt
```

启动：

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 launch multi_lidar_calibrator calibration_calib.launch.py
```

程序自动执行 `runs_count` 指定次数，最后只输出平均外参和质量统计：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/output/results_calib.txt
```

## 5. 自定义参数文件

粗标定启动文件支持覆盖默认路径：

```bash
ros2 launch multi_lidar_calibrator calibration_init.launch.py \
  common_params_file:=/path/to/params_comm.yaml \
  init_params_file:=/path/to/params_init.yaml
```

精标定启动文件支持覆盖默认路径：

```bash
ros2 launch multi_lidar_calibrator calibration_calib.launch.py \
  common_params_file:=/path/to/params_comm.yaml \
  calib_params_file:=/path/to/params_calib.yaml
```

## 6. 注意事项

- 粗标定必须使用 `runs_count: 1`。
- 精标定可以使用 `runs_count: 3` 或其他正整数。
- 精标定前必须把本次粗标定结果写入 `params_calib.yaml`。
- 两个标定阶段都要求雷达和环境保持静止。
- 不要同时启动粗标定和精标定节点。
- `params.yaml` 和 `calibration.launch.py` 仅保留用于兼容旧流程；新流程应使用拆分后的文件。

## 7. 查看标定后的点云效果

精标定完成后，从以下文件读取最终平均值：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/output/results_calib.txt
```

把其中的 `calibrated xyz` 和 `calibrated rpy` 填入：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/config/params_verify.yaml
```

格式：

```yaml
verification:
  parent_frame_id: livox_frame_183
  child_frame_id: livox_frame_145
  transform: [x, y, z, roll_deg, pitch_deg, yaw_deg]
```

先启动双雷达驱动，再启动验证界面：

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 launch multi_lidar_calibrator calibration_verify.launch.py
```

该启动文件会：

1. 将角度从度自动转换为弧度；
2. 发布 `livox_frame_183 → livox_frame_145` 静态 TF；
3. 启动 RViz2；
4. 将 `livox_frame_183` 设置为 Fixed Frame；
5. 用绿色显示 MID-360S（183）；
6. 用红色显示 MID-360（145）；
7. 显示 TF 坐标轴和名称。

结束查看时，在启动终端按 `Ctrl+C`，静态 TF 和 RViz2 会同时退出。
