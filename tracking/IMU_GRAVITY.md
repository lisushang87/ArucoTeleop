# IMU 重力对齐（可选）
  
本模块移植自 [aruco_lite 原实现](https://github.com/lisushang87/aruco_lite/blob/d85eaefb14b3cba1d75c3b27bbc2a649a1f312f6/imu_get.py)，原实现的 [tracker2.py](https://github.com/lisushang87/aruco_lite/blob/d85eaefb14b3cba1d75c3b27bbc2a649a1f312f6/tracker2.py#L422-L425) 对六棱柱的位置和旋转应用相同的补偿矩阵。这里将它接入现有 ROS 2 TF 坐标链，默认关闭，不改变原始图像、六棱柱检测或者现有 SDK/遥操作输出。无需第二次打开相机。

## Linux / ROS 2 Humble / D435i

### 1. 相机原点，水平姿态坐标（对应旧 camera_imu 模式）

```bash
bash start_tracking.bash gravity_alignment:=camera
# 另开终端：
bash start_coordinates.bash --ros-args -p camera_frame:=camera_gravity_aligned
```

原始 /tracking/hex_prism_1/pose 等仍在相机光学坐标系。/teleop/left/pose 和 /teleop/right/pose 由原坐标节点按来源时间查询 TF，输出 camera_gravity_aligned。该新坐标系仍以相机为原点、Y 向下，补偿 roll/pitch，不消除相机的平移或 yaw。

### 2. 移动场景：RTAB-Map 里程计原点 + IMU 重力对齐

```bash
bash start_tracking.bash gravity_alignment:=odom
# 另开终端，相机保持静止，等待 RTAB 定位和 IMU 初始对齐：
bash start_rtabmap.bash
# 另开终端：
bash start_coordinates.bash --ros-args -p movement_enabled:=true -p world_frame:=odom_gravity_aligned
```

IMU 向量先用对应时刻的 TF 旋转到 odom 参考系。节点在一段稳定数据中估计重力方向后锁定 odom_gravity_aligned，相同 odom 原点，Z 向上；RTAB-Map 仍提供实时相机位姿和移动补偿。移动时不逐帧旋转整个历史世界坐标。初始化请静止；里程计重启/参考系变化后同时重启重力节点并重新初始化。未初始化、IMU/TF 不可用时，不应将不存在的新坐标系假装成有效输出。

## 实现和注意点

- 同一 RealSense 驱动仅在选择 gravity_alignment 时启用 accel/gyro，订阅 sensor_msgs/Imu 的 accel/sample。默认 -1 将静止时的比力转换为向下重力（[D435i 官方坐标说明](https://github.com/realsenseai/librealsense/blob/master/doc/d435i.md#sensor-origin-and-coordinate-system)）；实际设备和驱动须检查符号，可传 gravity_accel_sign:=1.0。
- 对加速度数据进行低通滤波（alpha=0.01），拒绝非有限、零或远离重力模长的测量；在 camera 模式沿用旧实现先修正 Pitch 再修正 Roll 的旋转顺序，相机与 IMU 坐标不同则查询已有外参 TF。这里没有估计新的 camera–IMU 外参。平移和航向由原来的定位负责。
- 陀螺仪流已启用，但**本重力对齐算法不进行陀螺仪积分，也不更改 RTAB-Map 内部的惯性融合**。动态加速度仍可能影响重力估计，模长门限不保证完全消除运动加速度。这是旧实现的独立重力对齐功能的移植，不宣称已经精确复现论文中的所有 VIO 实验。
- 原数据记录仍保存原始手位姿和 /tf、/tf_static；原 LeRobot 导出字段仍是 camera 坐标位姿，不会悄悄改变已有数据集语义。如需导出水平坐标轨迹，应按时间解析记录的 TF 后增加显式字段。
- 静止相机检查实际重力方向、TF 树和坐标，再对固定目标缓慢倾转相机。仅看观测；不要启用机器人控制。

```bash
ros2 topic echo /camera/camera/accel/sample --once
ros2 run tf2_ros tf2_echo camera_color_optical_frame camera_gravity_aligned
ros2 topic echo /teleop/left/pose --once
ros2 topic echo /teleop/status --once
# 无相机/ROS 的数值回归：
python3 -m unittest discover -s tests -p 'test_imu_gravity.py'
```

本测试检查数学旋转、TF 逆变换约定、滤波、拒绝异常值以及相机启动参数的兼容性，不替代实机测试。
