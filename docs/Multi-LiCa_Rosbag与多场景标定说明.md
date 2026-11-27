# Multi-LiCa Rosbag 与多场景标定说明

## 1. 统一入口

单 bag 是多场景标定的特例，两者统一使用：

```text
calibration_multiscene.launch.py
config/params_bag_calibration.yaml
```

- 只发现 1 个 bag：执行单场景标定。
- 发现多个 bag：按目录名自然排序依次标定，输出跨场景平均外参。

两种情况都会先在代表性 bag 上自动粗标一次，再把粗标结果作为全部场景的精标初值。

旧的单 bag 入口和内置录包入口已删除。

## 2. 准备数据包

用户自行录制 ROS 2 bag，然后将各场景数据包放入 `bag_directory` 指定的目录。建议使用带序号的英文目录名：

```text
/home/wilson/ros2_ws/bags/calibration/
├── 01_office/
├── 02_hall/
└── 03_outdoor/
```

每个场景建议录制 20～30 秒，且雷达与环境保持静止。放入目录后可检查：

```bash
ros2 bag info /home/wilson/ros2_ws/bags/calibration/01_office
```

每个 bag 必须包含：

```text
/livox/lidar_192_168_1_183
/livox/lidar_192_168_1_145
```

## 3. 配置

编辑 `/home/wilson/ros2_ws/src/Multi_LiCa/config/params_bag_calibration.yaml`：

```yaml
bag_calibration:
  bag_directory: /home/wilson/ros2_ws/bags/calibration/
  common_params_file: params_comm.yaml
  init_params_file: params_init.yaml
  calibration_params_file: params_calib.yaml
  update_verify_params: true
  verify_params_file: /home/wilson/ros2_ws/src/Multi_LiCa/config/params_verify.yaml
  initial_scene: auto
  init_frame_count: 30
  init_runs: 1
  init_min_fitness: 0.2
  init_max_translation_correction: 1.0
  init_max_rotation_correction_deg: 60.0
  frame_count: 30
  runs_per_scene: 3
  calib_max_translation_from_init: 0.5
  calib_max_rotation_from_init_deg: 30.0
  reject_outliers: true
  outlier_translation_threshold: 0.25
  outlier_rotation_threshold_deg: 10.0
  playback_rate: 1.0
  startup_delay: 2.0
  scene_timeout: 300.0
  continue_on_scene_failure: false
  topics:
    - /livox/lidar_192_168_1_183
    - /livox/lidar_192_168_1_145
  output_dir: /home/wilson/ros2_ws/src/Multi_LiCa/output/bag_calibration/
  results_file: results_bag_calibration.txt
```

bag 名称和各自路径不需要写入 YAML。`params_init.yaml` 保存手工测量初值和粗标参数；`params_calib.yaml` 只保存精标算法参数。粗标结果由程序在内存中传给精标，不会修改 YAML，也无需手工复制。

## 4. 启动

回放 bag 时不要启动真实雷达驱动，避免 Topic 出现两个发布者。

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash
ros2 launch multi_lidar_calibrator calibration_multiscene.launch.py
```

根目录自身若包含 `metadata.yaml`，则直接当作唯一场景；否则扫描它的一级子目录。

执行顺序：

1. `initial_scene: auto` 选择自然排序后的第一个 bag，也可填写指定场景目录名。
2. 使用 `params_init.yaml` 中的人工初值完成粗标。
3. 检查粗标 Fitness，以及粗标相对人工初值的修正量。
4. 将粗标结果自动覆盖为每个场景的精标初值。
5. 检查各场景精标结果与粗标的偏差。
6. 成功场景不少于 3 个时可自动剔除超出阈值的离群场景，然后输出最终平均外参。

## 5. 检查与输出

每个 bag 启动前自动检查 `metadata.yaml`、两个必需 Topic，以及每路消息数不少于 `frame_count × runs_per_scene`。

最终结果：

```text
/home/wilson/ros2_ws/src/Multi_LiCa/output/bag_calibration/results_bag_calibration.txt
```

中间结果：

```text
output/bag_calibration/initial/01_office/results.txt
output/bag_calibration/initial/01_office/calibration.log
output/bag_calibration/scenes/01_office/results.txt
output/bag_calibration/scenes/01_office/calibration.log
```

单场景时，最终值就是该场景内多次标定的平均值；多场景时，平移求平均，旋转使用四元数方法求平均。最终外参仍应使用独立场景和 RViz 验证。

当 `update_verify_params: true` 时，只有在整个流程成功并产生有限的最终平均外参后，才会自动更新源码目录中 `params_verify.yaml` 的 `verification.transform`。更新采用临时文件原子替换，原配置保存为 `params_verify.yaml.bak`。默认 Launch 使用的安装空间副本也会同步更新，因此不需要重新编译就可以直接运行：

```bash
ros2 launch multi_lidar_calibrator calibration_verify.launch.py
```

## 6. 在线标定

在线标定不受影响，继续使用：

```bash
ros2 launch multi_lidar_calibrator calibration_init.launch.py
ros2 launch multi_lidar_calibrator calibration_calib.launch.py
```
