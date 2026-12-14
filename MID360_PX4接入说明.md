# MID360 外部定位接入 PX4

本指南说明如何在 ROS1 Noetic 中，将 MID360 的 FAST-LIO 位姿经 MAVROS 送入 PX4，并验证外部位置、高度和航向融合。

适用环境：Ubuntu 20.04、ROS Noetic、Livox ROS Driver2、PX4 1.15.x 和 MAVROS 1.x。配置以 MID360 提供外部定位为基础，不使用 GPS、光流或独立下视测距；飞控内置气压计可按高度方案选择启用或关闭。

## 1. 数据链路与文件

```text
MID360 → FAST-LIO → /Odometry + /fast_lio/gravity
                 → fastlio_to_mavros
                 → /mavros/vision_pose/pose_cov
                 → MAVROS → PX4 EKF
```

转发节点将 FAST-LIO 位姿转换为 MAVROS 接收的带协方差位姿，并利用重力方向建立竖直轴向上的局部参考系。

| 文件 | 用途 |
| --- | --- |
| [config/mid360.yaml](config/mid360.yaml) | 雷达、IMU、建图与点云保存配置 |
| [config/mavros_bridge.yaml](config/mavros_bridge.yaml) | 转发话题、安装方向、局部航向、测量噪声和时间检查配置 |
| [launch/mapping_mid360.launch](launch/mapping_mid360.launch) | 启动 FAST-LIO，可通过 `mavros_bridge` 参数同时启动转发 |
| [launch/fastlio_mavros_bridge.launch](launch/fastlio_mavros_bridge.launch) | 单独启动转发节点 |

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | MID360 点云输入 |
| `/livox/imu` | `sensor_msgs/Imu` | MID360 IMU 输入 |
| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO 位姿，`camera_init` → `body` |
| `/fast_lio/gravity` | `geometry_msgs/Vector3Stamped` | FAST-LIO 在 `camera_init` 中估计的重力向量 |
| `/mavros/vision_pose/pose_cov` | `geometry_msgs/PoseWithCovarianceStamped` | 送往 PX4 的外部位姿 |
| `/mavros/local_position/odom` | `nav_msgs/Odometry` | PX4 经 MAVROS 返回的局部里程计 |

## 2. 环境准备与编译

系统需安装 ROS Noetic、MAVROS 及其 extras 插件、Python 3、NumPy、ROS `tf`，并完成 Livox SDK2 与 `livox_ros_driver2` 的安装。

以下命令采用这些工作空间路径：

```text
~/ws_livox/src/livox_ros_driver2
~/fastlio_ws/src/FAST_LIO
```

按实际目录替换路径，在 NX 上编译：

```bash
source /opt/ros/noetic/setup.bash
source ~/ws_livox/devel/setup.bash
cd ~/fastlio_ws
catkin_make -j2
source ~/fastlio_ws/devel/setup.bash
```

运行命令的每个终端均需加载环境：

```bash
source /opt/ros/noetic/setup.bash
source ~/ws_livox/devel/setup.bash
source ~/fastlio_ws/devel/setup.bash
```

## 3. 安装方向与位置偏置

默认配置要求 MID360 的 X 轴朝机头、Z 轴朝上。ROS 机体坐标采用 FLU：X 向前、Y 向左、Z 向上。

在 `config/mavros_bridge.yaml` 中，`imu_in_body_rpy_deg` 表示 MID360 IMU 在机体 FLU 坐标系中的安装姿态，顺序为 `[roll, pitch, yaw]`，单位为度。同向安装使用：

```yaml
imu_in_body_rpy_deg: [0.0, 0.0, 0.0]
```

转发位置以 MID360 内置 IMU 原点表示。将该 IMU 相对机体参考原点的安装位置填入 PX4 的 `EKF2_EV_POS_X`、`EKF2_EV_POS_Y`、`EKF2_EV_POS_Z`。这些参数采用 PX4 的 FRD 坐标：X 向前、Y 向右、Z 向下，单位为米。

例如，传感器位于参考点前方 0.10 m、上方 0.05 m，对应 `[0.10, 0.00, -0.05]`。实际数值由安装尺寸确定。

`mapping/extrinsic_T` 和 `mapping/extrinsic_R` 描述雷达与其内置 IMU 之间的外参；`EKF2_EV_POS_*` 描述外部定位传感器与机体参考点之间的偏置，两组外参应分别配置。转发节点不扣除安装平移，由 PX4 进行偏置补偿。

## 4. PX4 融合参数

在 QGroundControl 的参数页面设置下表，并重启飞控使配置生效。

| 参数 | 设置值 | 用途 |
| --- | --- | --- |
| `EKF2_GPS_CTRL` | `0` | 关闭 GNSS 融合 |
| `EKF2_EV_CTRL` | `11` | 融合外部水平位置、高度和航向 |
| `EKF2_OF_CTRL` | `Disabled / 0` | 关闭光流融合 |
| `EKF2_HGT_REF` | `Vision / 3` | 以外部定位作为高度参考 |
| `EKF2_RNG_CTRL` | `Disabled / 0` | 关闭独立测距融合 |
| `EKF2_EV_QMIN` | `0` | 所用位姿消息不提供质量评分，关闭可选的评分门槛 |

`EKF2_EV_CTRL=11` 等于 `1 + 2 + 8`，分别启用水平位置、高度和航向。转发节点提供位姿，未提供外部速度，因此该配置不启用外部速度融合。

### 高度观测方案

`EKF2_HGT_REF=Vision` 选择高度参考，并不会自动关闭其他高度观测。根据使用目的明确选择气压计配置：

| 高度方案 | `EKF2_HGT_REF` | `EKF2_BARO_CTRL` |
| --- | --- | --- |
| 仅使用外部高度观测，结合飞控 IMU 传播 | `Vision / 3` | `Disabled / 0` |
| 以外部高度为参考，同时使用气压计辅助 | `Vision / 3` | `Enabled / 1` |

飞控内置气压计也属于高度观测来源，不需要额外外接设备。选择第一种方案可单独验证外部高度接入；选择第二种方案时，应同时检查气压计与外部高度的融合状态。

## 5. 启动流程

### 启动 MID360 驱动

```bash
roslaunch livox_ros_driver2 msg_MID360s.launch
```

检查驱动输出类型：

```bash
rostopic type /livox/lidar
rostopic type /livox/imu
```

预期分别为 `livox_ros_driver2/CustomMsg` 和 `sensor_msgs/Imu`。

### 启动 MAVROS

MAVROS 的 `fcu_url` 应与飞控连接方式一致。通过 MAVLink Router 将飞控数据转发到本机 UDP 15500 端口时，使用：

```bash
roslaunch mavros px4.launch
```

检查连接：

```bash
rostopic echo -n 1 /mavros/state
```

`connected` 应为 `True`。

### 启动 FAST-LIO 与转发

#### 分布启动

保持设备静止完成初始化。分步启动便于检查算法输出，再启用外部定位输入。

在一个终端启动算法：

```bash
roslaunch fast_lio mapping_mid360.launch mavros_bridge:=false
```

检查里程计与重力输出，等待其稳定：

```bash
rostopic echo -n 1 /Odometry
rostopic echo -n 1 /fast_lio/gravity
```

在另一个终端启动转发：

```bash
roslaunch fast_lio fastlio_mavros_bridge.launch
```

#### 同时启动

也可用一个命令同时启动算法与转发：

```bash
roslaunch fast_lio mapping_mid360.launch mavros_bridge:=true
```

分步启动与组合启动二选一，转发节点只运行一份。添加 `rviz:=false` 可关闭 RViz。FAST-LIO 重启时，转发节点也应重新启动，使参考原点与坐标变换对应同一次算法运行。

## 6. 转发配置

参数位于 `config/mavros_bridge.yaml`，在转发节点启动时读取。编辑 YAML 后需重启转发节点。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `odom_topic` | `/Odometry` | FAST-LIO 位姿输入 |
| `gravity_topic` | `/fast_lio/gravity` | 重力方向输入 |
| `output_topic` | `/mavros/vision_pose/pose_cov` | MAVROS 位姿接收话题 |
| `input_frame` | `camera_init` | 输入世界坐标系名称 |
| `input_child_frame` | `body` | 输入 IMU 机体坐标系名称 |
| `output_frame` | `odom` | 输出局部世界坐标系名称 |
| `imu_in_body_rpy_deg` | `[0, 0, 0]` | IMU 在机体 FLU 中的安装姿态，单位为度 |
| `world_yaw_deg` | `0` | 输出局部参考系的水平旋转角，单位为度 |
| `zero_position_at_start` | `true` | 以首个有效位姿的位置作为输出原点 |
| `position_stddev_m` | `[0.2, 0.2, 0.2]` | X、Y、Z 的观测标准差，单位为米 |
| `attitude_stddev_deg` | `[5, 5, 5]` | 三个姿态角的观测标准差，单位为度 |
| `max_delay_s` | `0.5` | 消息相对 ROS 时钟允许的最大延迟，单位为秒 |
| `future_tolerance_s` | `0.05` | 消息时间允许超前 ROS 时钟的容差，单位为秒 |

位置与姿态标准差用于生成输出协方差，是需要根据传感器与运行数据校准的噪声设定，不代表已知的实际定位精度。

### 坐标与初始化

FAST-LIO 的 `camera_init` 不保证 Z 轴竖直。转发节点利用首个有效重力估计，将重力方向对齐输出坐标系的负 Z；该旋转与位置原点在一次节点运行中保持固定，因此启动时应保持设备静止并检查初始化稳定性。

输出采用 Z 向上的局部世界坐标。`world_yaw_deg=0` 表示不额外旋转局部航向，不代表已完成地理正北标定。MAVROS 负责 ROS 与 PX4 的 ENU/FLU、NED/FRD 轴向转换。

### 时间与频率

转发节点保留测量的 `header.stamp`，转发频率由有效输入消息频率决定。例如输入为 10 Hz，输出也约为 10 Hz。重复、过期、明显超前、坐标系不符或包含非有限值的消息会被丢弃。

输入停止时，节点停止输出；输入时间倒退时，节点提示重启。检查 ROS 与飞控的时间同步，并使用下面的融合诊断确认 PX4 是否持续接收与采用观测。

PX4 外部定位文档建议提供 30–50 Hz 的消息。提高输出信息频率需要相应的状态估计或 IMU 传播，单纯重复旧位姿不能增加测量信息。

## 7. 接收与融合验证

### ROS 侧

```bash
rostopic info /mavros/vision_pose/pose_cov
rostopic hz /mavros/vision_pose/pose_cov
rostopic echo -n 1 /mavros/vision_pose/pose_cov
```

发布者应包含 `/fastlio_to_mavros`，订阅者应包含 `/mavros`。检查位姿有限、时间戳持续更新、输出频率与输入一致。

可以读取参数核对配置：

```bash
rosservice call /mavros/param/get "param_id: 'EKF2_HGT_REF'"
```

仅在 `success: True` 时使用返回值。`success: False` 表示参数读取失败，返回字段中的零值不能作为实际配置。

### PX4 侧

在 QGroundControl 的 MAVLink Console 中读取：

```text
listener vehicle_visual_odometry -n 1
listener estimator_status_flags -n 1
listener estimator_aid_src_ev_pos -n 3
listener estimator_aid_src_ev_hgt -n 3
listener estimator_aid_src_ev_yaw -n 3
```

- `vehicle_visual_odometry`：确认收到外部位姿，检查时间、位置和姿态是否持续更新。
- `estimator_status_flags`：检查 `cs_ev_pos`、`cs_ev_hgt`、`cs_ev_yaw`，结合 `reject_hor_pos`、`reject_ver_pos`、`reject_yaw` 判断融合状态。
- 各个 `estimator_aid_src_ev_*`：检查 `time_last_fuse` 是否持续更新、`fused` 是否表明样本成功融合，以及 `innovation_rejected` 是否持续为真。

启用气压计辅助时，还可读取：

```text
listener estimator_aid_src_baro_hgt -n 3
```

ROS 话题存在、MAVROS 已订阅或融合参数已开启，都需要进一步结合这些诊断确认观测是否真正参与融合。

## 8. 录包与位置比较

将算法输出、实际转发输入与飞控输出录入同一个 bag，便于按测量时间戳对齐：

```bash
mkdir -p ~/rosbags
rosbag record -O ~/rosbags/lio_px4_$(date +%Y%m%d_%H%M%S).bag \
  /Odometry /fast_lio/gravity \
  /mavros/vision_pose/pose_cov /mavros/local_position/odom \
  /mavros/estimator_status /mavros/state
```

在`.bashrc`中已经加入如下配置
```
alias bagrecord='rosbag record -O ~/rosbags/lio_px4_$(date +%Y%m%d_%H%M%S).bag \
  /Odometry /fast_lio/gravity \
  /mavros/vision_pose/pose_cov /mavros/local_position/odom \
  /mavros/estimator_status /mavros/state'
```
可以直接使用
```
bagrecord
```
一条命令同时录制所有列出的消息，按 `Ctrl+C` 结束。分析气压计影响时，可追加 `/mavros/imu/static_pressure` 与 `/mavros/altitude`。

比较高度时，以 `/mavros/vision_pose/pose_cov` 中实际送往飞控的高度为输入参照，再比较 `/mavros/local_position/odom`。原始 `/Odometry` 使用不同的竖直轴，直接相减其 Z 值可能包含坐标投影差异；还应处理参考原点与安装偏置。

PX4 融合 FAST-LIO 观测时，两路位置的一致性用于验证接入和跟随效果，不能作为独立真值评估 FAST-LIO 的绝对精度。

## 9. 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 转发节点等待重力 | 检查 `/fast_lio/gravity` 的发布者、时间戳和向量值，并确认 FAST-LIO 已完成初始化且有有效点云 |
| 转发话题没有 MAVROS 订阅者 | 检查 MAVROS 是否运行，位姿插件是否启用，以及 `vision_pose/tf/listen` 是否为 `false` |
| MAVROS 显示未连接 | 检查串口设备、波特率、UDP 转发地址和飞控目标系统编号 |
| 遥测能收到，但参数请求失败 | 检查双向 MAVLink 通信与目标系统编号；以参数服务的 `success` 字段判断读取是否成功 |
| 消息因时间问题被丢弃 | 检查 ROS 时钟、消息测量时间与 MAVROS 时间同步；时间倒退后重启算法与转发节点 |
| 位姿已发送，PX4 未持续融合 | 检查实际飞控参数、外部观测到达频率、质量门槛、创新拒绝与融合超时状态 |
| 高度曲线不一致 | 比较实际转发位姿与飞控输出，核对高度参考、气压计方案、安装偏置及外部高度融合诊断 |

## 参考资料

- [PX4 1.15 外部定位接入](https://docs.px4.io/v1.15/en/ros/external_position_estimation)
- [PX4 1.15 高度源与参考](https://docs.px4.io/v1.15/en/advanced_config/tuning_the_ecl_ekf#height)
- [PX4 1.15 参数定义](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#EKF2_EV_CTRL)
- [MAVROS 外部位姿插件](https://github.com/mavlink/mavros/blob/1.20.1/mavros_extras/src/plugins/vision_pose_estimate.cpp)
