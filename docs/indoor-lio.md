# ROS 2 室内 LIO 校正

基线为上游 ROS2 分支的 `cc3c9e8`。本分支将室内仿真中的 LIO 校正逻辑移植为可独立启停的 C++ 节点。原来的 `mapping.launch.py` 继续只运行上游定位链路。新增节点消费 FAST-LIO2 的位姿与配准点云，并从同一 IMU 流做短时预测。它不向上游滤波器、协方差或 ikd-Tree 写入状态，也不使用轮速、控制指令、仿真真值或预置地图。

## 构建和回归

按仓库 README 安装 ROS 2 Humble、PCL、Eigen 和 livox_ros_driver2 消息依赖，初始化 include/ikd-Tree 子模块。在 ROS 工作区根目录执行以下命令。若依赖包在其他工作区，先加载相应的 setup.bash。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to fast_lio --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select fast_lio --return-code-on-test-failure
colcon test-result --verbose
ros2 launch fast_lio indoor.launch.py
```

示例配置 [indoor_sim.yaml](../config/indoor_sim.yaml) 假定雷达与 IMU 共轴、共址。它只适用于已经转换为 PointCloud2 的数据。XYZ、intensity 和 time 为 FLOAT32，ring 为 UINT16。time 是相对帧头的秒数，ring 为 0 至 31 的曝光组编号。原始厂商数据需要先转换。仿真按 10 Hz 点云、200 Hz IMU 设计，速度门限按低速室内步行设置。

请复制示例并在本地填写自己的话题、真实雷达到 IMU 的旋转和平移、IMU 离地高度及噪声参数。IMU 与点云需处于同一时间轴，角速度单位为 rad/s，比力单位为 m/s²。静止且水平时比力应接近正向 9.81 m/s²。应保留静止初始化阶段。使用已标定的配置启动实验选项时，可执行

```bash
ros2 launch fast_lio indoor.launch.py config:=/absolute/path/to/rig.yaml \
  use_imu_prior:=true use_ground:=true level_from_lidar:=true
```

使用 `/**` 参数作用域以便两个节点都能读到 common.imu_topic 和 mapping.extrinsic_R。已有 FAST-LIO2 进程时，只需运行 `ros2 run fast_lio indoor_lio --ros-args --params-file /absolute/path/to/rig.yaml`，避免多个节点发布同名话题。不要同时启用其他发布相同校正话题的仿真桥。

## 接口与开关

| 话题 | 用途 |
| --- | --- |
| /Odometry、/cloud_registered | 按完全相同的帧尾时间和相同的 frame_id 配对。上游须启用 scan_publish_en。 |
| /imu/data | 可由 common.imu_topic 指定。按时间戳积分。 |
| /planar/odometry、/planar/cloud | 同一刚体修正后的 6 自由度位姿和点云。默认输出帧为 lio_local，保留帧尾时间和点云其他字段。 |
| /lio/imu_prediction | 每个有效 IMU 样本的短时预测，超过最近激光校正 250 ms 或 IMU 间隔超过 25 ms 即停止，等待重新锚定。 |
| /lio/matches | 每次校正使用的局部点到线匹配数，类型为 Int32，首帧建图为 0。 |

- 默认做局部点到线配准并输出独立预测。use_imu_prior 控制是否把惯性先验用于激光帧间运动，默认关闭。两条输出共享传感器，不能作为独立测量再次融合。
- use_ground 默认关闭。打开时用重叠地面回波估计相对高程。imu_height 为 IMU 静止时的离地高度，单位米。近平面的小倾角修正设有限幅，保留明显坡度。
- level_from_lidar 默认关闭。只有已知雷达启动时水平且外参正确时才应打开。此选项用雷达到 IMU 旋转的逆来统一初始坐标系。输出坐标系通过 output_frame 指定，节点不会自动发布 TF。
- 新输出未估计协方差，零值代表未填写，不能当成零噪声。扫描校正里程计不提供角速度。局部栅格覆盖起点附近约 ±40 m，超界不建立新地图。换场、回放跳时或时钟回退时需重启两个节点。

## 修改点与评估方法

1. [motion.hpp](../src/indoor/motion.hpp) 缓存 IMU 并从校正时间重放剩余区间。对重复、乱序、缺失和过期数据分别做检查。
2. [refiner.hpp](../src/indoor/refiner.hpp) 用帧间预测与原始增量的差进行连续加权。运动先验异常时回退，匹配少于 35 且原始增量合理时沿用原始增量，避免弱匹配时积累未验证的惯性速度。
3. [matcher.hpp](../src/indoor/matcher.hpp) 按历史回波质心拟合局部直线，迭代修正水平位置和航向。单次修正超过 0.10 m 或 0.035 rad 时舍弃该次拟合。
4. [elevation.hpp](../src/indoor/elevation.hpp) 提供近地拟合与重叠区域的中值高程估计。[node.cpp](../src/indoor/node.cpp) 负责精确配对、输入布局检查和消息发布。
5. [回归用例](../test/indoor_test.cpp) 覆盖延迟校正、预测过期、异常位移、运动中启动加稀疏观测、坡度与高程。回放时只重发传感器输入，不能同时回放录制的估计输出。

精度评估需使用共同时间区间和统一起点对齐，分别报告原始位姿、校正位姿、IMU 预测的 RMSE、P95、峰值与弱匹配时段。先跑原始输出与默认局部配准，再分别开启运动先验和高程校正。短片段能检查通信、时间配对与数值稳定性，无法替代包含静止启动和返回起点的全程精度验证。
