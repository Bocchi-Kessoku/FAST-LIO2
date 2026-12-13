# MID360 + FAST-LIO 接入 PX4（ROS1 Noetic / MAVROS）

这份接法用于当前这套设备：只有 MID360 提供外部定位，没有 GPS、光流或独立下视测距；MID360 的 X 朝机头、Z 朝上。后续 RTK 松耦合需要另外设计参考系与融合方式。

## 这次补上的链路

```text
MID360 → FAST-LIO → /Odometry + /fast_lio/gravity
                 → fastlio_to_mavros.py
                 → /mavros/vision_pose/pose_cov
                 → MAVROS → PX4 的外部定位融合
```

原来运行算法与 MAVROS，只会同时得到两套位置输出。MAVROS 不会自动订阅 FAST-LIO 的 `/Odometry`。

- `src/laserMapping.cpp`：新增 `/fast_lio/gravity`，和里程计使用相同时间戳，向量在 `camera_init` 中表达。还将里程计的发布移到协方差赋值之后，避免发送上一帧的协方差。
- `scripts/fastlio_to_mavros.py`：读取位姿和重力，对齐竖直轴、转换安装方向，再发布带协方差的位姿。
- `config/mavros_bridge.yaml`：转发节点的参数，启动时读取；改完需要重启节点。
- `launch/fastlio_mavros_bridge.launch`：只启动转发节点，方便算法已经运行时单独使用。
- `launch/mapping_mid360.launch`：增加 `mavros_bridge` 开关，默认 `false`。单独建图仍可使用原来的启动命令。

## 飞控参数：当前纯雷达方案

在 QGroundControl 中设置下表，然后重启飞控。桥接节点本身不会通过服务修改飞控参数。

| 参数 | 当前值 | 这套方案的值 | 作用 |
| --- | --- | --- | --- |
| `EKF2_GPS_CTRL` | 7 | **0** | 当前没有 GPS，关闭 GNSS 融合 |
| `EKF2_EV_CTRL` | 11 | **11** | 融合外部水平位置、高度、航向；不融合未提供的外部速度 |
| `EKF2_OF_CTRL` | Disabled | **Disabled / 0** | 当前没有光流 |
| `EKF2_HGT_REF` | Range sensor | **Vision / 3** | 高度参考改为外部定位 |
| `EKF2_RNG_CTRL` | 尚未查询 | **Disabled / 0** | 当前没有独立测距输入 |
| `EKF2_EV_QMIN` | 尚未查询 | **0** | 当前位姿消息不提供质量评分，关闭可选的质量分数门槛 |

飞控内置气压计可以作为辅助高度观测；这里没有要求为了接通链路而关闭它。上表中的参数是否开启与观测是否真的参与融合，是两件事。需要结合后面的接收与融合状态检查。

`EKF2_EV_POS_X`、`EKF2_EV_POS_Y`、`EKF2_EV_POS_Z` 应填 MID360 内置 IMU 相对机体参考原点的安装位置。PX4 使用 FRD：X 向前、Y 向右、Z 向下，单位米。例如传感器在参考点前方 0.1 m、上方 0.05 m，对应 `[0.1, 0, -0.05]`；这只是符号示例，不是本机测量值。

本节点输出位置仍是 MID360 IMU 原点，没有重复扣除这组安装偏置。`config/mid360.yaml` 的 `mapping/extrinsic_T` 是雷达与其内置 IMU 之间的外参，不能复制为“雷达到飞控”的安装偏置。

## 编译与启动

在 NX 上：

```bash
source /opt/ros/noetic/setup.bash
source ~/ws_livox/devel/setup.bash
cd ~/fastlio_ws
catkin_make -j2
source devel/setup.bash
```

按原来的方式启动驱动和 MAVROS。驱动继续使用发布 `livox_ros_driver2/CustomMsg` 的 `msg_MID360s.launch`，MAVROS 继续使用此前录包时的连接与波特率。

再启动带位置转发的 FAST-LIO：

```bash
roslaunch fast_lio mapping_mid360.launch mavros_bridge:=true
```

如不需要 RViz：

```bash
roslaunch fast_lio mapping_mid360.launch mavros_bridge:=true rviz:=false
```

如果算法已经运行，而且是新增了重力输出后的版本，可以只启动转发：

```bash
roslaunch fast_lio fastlio_mavros_bridge.launch
```

两种方式选一种，避免同时运行两个转发节点。每次重新启动 FAST-LIO，也一起重新启动转发节点，使它们使用同一段定位过程的参考原点。

## 坐标、时间与频率

FAST-LIO 的 `camera_init` 不保证初始 Z 轴恰好竖直：初始化代码估计了重力向量，并没有强制将初始旋转对齐地面。本节点把算法估计的重力方向旋转到输出坐标系的负 Z，再对位姿应用同一个固定旋转。这个变换在一次节点运行期间保持不变。

输出的水平参考方向是局部定义，当前 `world_yaw_deg=0`，不代表标定过的地理正北。当前启用外部航向融合并关闭 GPS，PX4 可以使用该外部参考方向。输出遵守 ROS 的 FLU / ENU 轴向约定，MAVROS 负责转换成 PX4 的 FRD / NED；不要再手工交换 X/Y 或翻转 Z。

`imu_in_body_rpy_deg=[0,0,0]` 对应本机已确认的同向安装。若以后改变安装方向，修改该参数；它表示 IMU 坐标轴在机体 FLU 坐标系中的姿态。该节点转换机体姿态，但位置仍以传感器原点表示，安装平移交由 `EKF2_EV_POS_*` 处理。

输出位姿保留输入的 `header.stamp`。超时、明显超前、重复时间戳、错误坐标系以及非有限值会被丢弃；输入时间倒退后停止转发，并提示重新启动。输入停止后不会用当前时间重复发送旧位姿。

当前 `/Odometry` 大约 10 Hz，转发也约 10 Hz。PX4 文档建议外部定位消息以 30–50 Hz 发送。本节点保留真实测量频率，不能通过重复相同位姿并伪造新时间戳来达到该建议频率。**接通话题后必须验证本机 PX4 的实际融合状态；当前这个转发节点不等于完成了高频定位或飞行验证。** 如确实需要更高频率，应另做基于 IMU 的状态传播，并验证其时间同步和噪声模型。

`position_stddev_m` 与 `attitude_stddev_deg` 是明确的初始测量噪声假设，分别生成输出协方差的对角元素，不是从首尾差推断出来的定位精度。参数可以修改；没有直接照搬 FAST-LIO 内部非常小的滤波协方差。

## 怎么判断接通了

先看 ROS 侧：

```bash
rostopic info /mavros/vision_pose/pose_cov
rostopic hz /mavros/vision_pose/pose_cov
rostopic echo -n 1 /mavros/vision_pose/pose_cov
```

发布者应包含 `/fastlio_to_mavros`，订阅者应包含 `/mavros`。没有输出时先看节点提示：是否还在等重力、时间戳是否过期、坐标系是否一致。旧版算法没有 `/fast_lio/gravity`，需要使用这次重新编译的版本。

ROS 话题有订阅者只证明 ROS 这段链路存在。QGroundControl 的 MAVLink Inspector 中，`LOCAL_POSITION_NED` 应随实际移动变化；`ESTIMATOR_STATUS.flags` 或飞控 ULog 中的 EKF 状态用于确认定位是否有效。

若要确认外部观测确实参与融合，可在 PX4 MAVLink Console 中只读查看：

```text
listener vehicle_visual_odometry -n 1
listener estimator_status_flags -n 1
listener estimator_aid_src_ev_pos -n 3
```

第一个话题应收到持续更新的外部观测。第二个话题检查 `cs_ev_pos`、`cs_ev_hgt`、`cs_ev_yaw`，并结合 `reject_hor_pos`、`reject_ver_pos`、`reject_yaw` 判断是否在持续拒绝观测。`cs_ev_pos` 和 `cs_ev_yaw` 表示融合控制状态，不能仅凭它们认定观测已经成功融合。

第三个话题的 `time_last_fuse` 应持续更新，`fused` 表示相应样本是否成功融合，`innovation_rejected` 表示该观测是否被拒绝。可同时确认 `cs_gps` 符合当前无 GPS 方案。

重录时放进同一个 bag，避免两份记录开始时间不同：

```bash
rosbag record -O lio_px4_check.bag \
  /Odometry /fast_lio/gravity \
  /mavros/vision_pose/pose_cov /mavros/local_position/odom \
  /mavros/estimator_status /mavros/state
```

比较时仍要处理时间戳、世界坐标方向、原点与传感器安装偏置。PX4 此时融合了同一套 FAST-LIO 观测，两套位置的一致性用于检查接入效果，不能当作独立真值评估 FAST-LIO 精度。

## 验证命令

在工作空间环境中运行数学测试：

```bash
cd ~/fastlio_ws/src/FAST_LIO
python3 -m unittest discover -s test -p test_fastlio_pose_math.py -v
```

ROS 接线测试使用专用的 `/fastlio_bridge_test/*` 话题，不向 MAVROS 的真实外部定位输入发数据：

```bash
rostest fast_lio fastlio_mavros_bridge.test
```

测试覆盖重力对齐、安装旋转、原点变换、原始时间戳、协方差、无效与超时样本，以及停流后不重复发送旧位姿。

本轮已在 NX 上完成 `catkin_make -j2`（退出码 0）、6 项数学测试与 1 项 ROS 接线测试，均通过。ROS 测试使用独立 master 和专用话题。尚未在真实 PX4 上验证本次转发的融合效果，飞控参数也尚未由本轮工具修改。

NX 本轮源码备份与验证日志：`/home/nvidia/.cache/codex/fastlio-mavros-20261213-duypqnz1/`。

## 参考

- [PX4 1.15 外部定位接入](https://docs.px4.io/v1.15/en/ros/external_position_estimation)
- [PX4 1.15 参数定义](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#EKF2_EV_CTRL)
- [MAVROS 1.20.1 外部位姿插件](https://github.com/mavlink/mavros/blob/1.20.1/mavros_extras/src/plugins/vision_pose_estimate.cpp)
- [PX4 1.15 外部位置观测融合状态字段](https://github.com/PX4/PX4-Autopilot/blob/v1.15.0/msg/EstimatorAidSource2d.msg)
