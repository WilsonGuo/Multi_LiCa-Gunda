# Multi-LiCa 双雷达标定操作说明

## 1. 适用范围

本文档用于以下双雷达组合的静态外参标定：

| 设备 | IP | ROS Frame ID | 角色 |
|---|---|---|---|
| MID-360S | `192.168.1.183` | `livox_frame_183` | 主雷达/目标坐标系 |
| MID-360 | `192.168.1.145` | `livox_frame_145` | 待标定雷达 |

标定结果的方向为：

```text
livox_frame_145 → livox_frame_183
```

外参格式为：

```text
[x(m), y(m), z(m), roll(°), pitch(°), yaw(°)]
```

## 2. 标定流程概览

1. 固定雷达并准备静态标定场景。
2. 启动双雷达驱动并检查 Topic、Frame ID 和频率。
3. 使用手工测量外参和 `max_corresp_dist: 1.0` 完成粗标定。
4. 将粗标定结果写回配置，并将 `max_corresp_dist` 收紧到 `0.3`。
5. 将 `runs_count` 设置为指定次数（例如 `3`），启动一次自动精标定。
6. 程序自动完成多轮独立采集和标定，并输出平移与旋转的平均结果。
7. 将平均外参写回配置，并使用独立场景验证。

> 多轮精标定共用同一组粗标定初值。程序不会把上一轮精标定结果作为下一轮的初值。

## 3. 标定前准备

### 3.1 场景要求

- 两台雷达和安装支架必须完全固定。
- 标定期间不要触碰雷达或支架。
- 雷达建议预热 5～10 分钟。
- 环境中尽量不要有行人、车辆或摆动物体。
- 两台雷达应看到足够的共同区域。
- 场景应包含地面、墙面、墙角、立柱、路沿、停放车辆等多种三维结构。
- 不建议在只有地面或单一墙面的场景中标定。

### 3.2 终端环境

不要在 Conda `base` 环境中运行 ROS 2：

```bash
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash
```

## 4. 启动并检查双雷达

### 4.1 启动无 RViz 驱动

终端 1：

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 launch livox_ros_driver2 \
  mixed_MID360_MID360s_headless_launch.py
```

保持此终端运行。

### 4.2 检查发布者数量

另开终端：

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 topic info /livox/lidar_192_168_1_183
ros2 topic info /livox/lidar_192_168_1_145
```

两路均应显示：

```text
Publisher count: 1
```

如果为 `0`，说明驱动或雷达连接异常；如果大于 `1`，说明重复启动了驱动，应先关闭多余进程。

### 4.3 检查 Frame ID

```bash
ros2 topic echo /livox/lidar_192_168_1_183 \
  sensor_msgs/msg/PointCloud2 --once --field header.frame_id

ros2 topic echo /livox/lidar_192_168_1_145 \
  sensor_msgs/msg/PointCloud2 --once --field header.frame_id
```

预期结果：

```text
livox_frame_183
livox_frame_145
```

### 4.4 检查频率

```bash
ros2 topic hz /livox/lidar_192_168_1_183
ros2 topic hz /livox/lidar_192_168_1_145
```

两路均应接近 `10 Hz`。

## 5. 粗标定

### 5.1 设置参数

编辑配置文件：

```bash
nano /home/wilson/ros2_ws/src/Multi_LiCa/config/params.yaml
```

关键参数设置如下：

```yaml
/**:
  ros__parameters:
    frame_count: 30
    runs_count: 1

    lidar_topics:
      - /livox/lidar_192_168_1_183
      - /livox/lidar_192_168_1_145

    read_tf_from_table: true
    table_degrees: true
    visualize: false
    read_pcds_from_file: false

    # 主雷达
    livox_frame_183: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # 手工测量的初始值：后0.160 m、右0.175 m、低0.055 m、朝向相反
    livox_frame_145: [-0.160, -0.175, -0.055, 0.0, 0.0, 180.0]

    target_frame_id: livox_frame_183
    calibrate_target: false
    calibrate_to_base: false

    output_dir: /home/wilson/ros2_ws/src/Multi_LiCa/output/

    max_corresp_dist: 1.0
    voxel_size: 0.05
    remove_ground_flag: false
    fitness_score_threshold: 0.2
```

### 5.2 运行粗标定

```bash
source /opt/ros/humble/setup.bash
source /home/wilson/ros2_ws/install/setup.bash

ros2 run multi_lidar_calibrator multi_lidar_calibrator \
  --ros-args \
  --params-file /home/wilson/ros2_ws/src/Multi_LiCa/config/params.yaml
```

程序采集每路 30 帧点云，完成标定后自动退出。

### 5.3 查看并保存粗标定结果

```bash
cat /home/wilson/ros2_ws/src/Multi_LiCa/output/results.txt
```

重点记录：

```text
calibrated xyz
calibrated rpy
fitness
inlier_rmse
```

保存本次结果，避免下一次运行覆盖：

```bash
cd /home/wilson/ros2_ws/src/Multi_LiCa/output

cp results.txt results_coarse.txt
cp stitched_initial.pcd stitched_initial_coarse.pcd
cp stitched_transformed.pcd stitched_transformed_coarse.pcd
```

## 6. 精标定准备

将粗标定输出的完整外参写回 `params.yaml`：

```yaml
livox_frame_145:
  [粗标定x, 粗标定y, 粗标定z,
   粗标定roll, 粗标定pitch, 粗标定yaw]
```

同时收紧对应点搜索距离：

```yaml
max_corresp_dist: 0.3
```

设置自动精标定次数：

```yaml
frame_count: 30
runs_count: 3
voxel_size: 0.05
remove_ground_flag: false
```

`runs_count` 可以设置为 `2`、`3`、`5` 等正整数。粗标定必须保持为 `1`；只有精标定阶段设置为大于 `1`。

## 7. 自动执行多次精标定

只需启动一次：

```bash
ros2 run multi_lidar_calibrator multi_lidar_calibrator \
  --ros-args \
  --params-file /home/wilson/ros2_ws/src/Multi_LiCa/config/params.yaml
```

程序将自动完成：

1. 采集第 1 轮的两路点云并标定；
2. 清空本轮输入数据；
3. 使用相同粗标定初值采集下一轮点云；
4. 重复执行到 `runs_count` 指定次数；
5. 对所有成功结果的平移求算术平均；
6. 使用四元数方法平均旋转，正确处理 `±180°` 边界；
7. 对 Fitness 和 RMSE 计算平均值与标准差；
8. 只把最终平均外参写入 `results.txt`；
9. 使用平均外参生成最终的 `stitched_transformed.pcd`。

终端中会显示每轮完成进度，但不会把每轮外参写入结果文件。

## 8. 查看并保存平均结果

```bash
cat /home/wilson/ros2_ws/src/Multi_LiCa/output/results.txt
```

结果文件格式包括：

```text
averaged calibration info (3 runs)
calibrated xyz
calibrated rpy
fitness mean / std
inlier_rmse mean / std
calibrated transformation matrix
```

建议另存本次最终结果：

```bash
cd /home/wilson/ros2_ws/src/Multi_LiCa/output
cp results.txt results_refined_average.txt
cp stitched_initial.pcd stitched_initial_refined_average.pcd
cp stitched_transformed.pcd stitched_transformed_refined_average.pcd
```

## 9. 结果记录表

| 结果 | x (m) | y (m) | z (m) | roll (°) | pitch (°) | yaw (°) | Fitness 均值 | RMSE 均值 (m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 自动精标定平均值 |  |  |  |  |  |  |  |  |

## 10. 结果验收

程序会输出 Fitness 和 RMSE 的标准差。标准差越小，说明多轮结果越稳定。建议：

- Fitness 平均值高于配置中的 `fitness_score_threshold`；
- Fitness 标准差较小；
- RMSE 平均值满足项目精度要求；
- RMSE 标准差较小；
- 自动标定没有报告某一轮失败。

如果程序报告某轮失败，或质量指标波动明显，不应采用平均结果。应检查：

1. 两台雷达的共同视野是否充足；
2. 标定期间是否有动态物体经过；
3. 雷达或支架是否移动；
4. 初始位姿方向是否填写正确；
5. 场景是否只有地面或单一平面；
6. 两路 Topic 是否来自唯一的驱动进程。

### 10.1 写回最终结果

```yaml
# 最终外参：livox_frame_145 → livox_frame_183
livox_frame_145:
  [最终x, 最终y, 最终z, 最终roll, 最终pitch, 最终yaw]
```

## 11. 独立场景验证

多轮平均结果和较小的质量指标波动仅表示标定具有重复性。最终外参还应使用另一组静态场景验证：

- 墙面不应出现明显双层；
- 立柱和墙角边缘应基本重合；
- 地面高度应一致；
- 远距离结构不应明显分叉；
- 动态物体产生的双影不能直接用于判断外参精度。

通过独立场景验证后，才能将该外参用于正式点云融合。

## 12. 输出文件位置

```text
/home/wilson/ros2_ws/src/Multi_LiCa/output/
```

默认输出：

```text
results.txt
stitched_initial.pcd
stitched_transformed.pcd
```

每次运行都会覆盖默认输出，因此必须在下一次标定前复制并重命名。

## 13. 结束标定

标定和结果保存完成后，在双雷达驱动终端按：

```text
Ctrl+C
```

确认驱动已停止：

```bash
ros2 node list
```

列表中不应再出现：

```text
/livox_lidar_publisher
```
