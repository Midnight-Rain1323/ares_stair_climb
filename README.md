# ares_stair_climb

基于传感器的 ARES BR 机器人上层平台（L2）攀爬控制器。

这是一个**独立的个人 ROS 2 包**：只通过仿真已有的 `/ares/br/...` 话题与仿真交互，
不新增任何话题或服务，也不依赖仿真仓库（`ares_sim2027_mujoco` 等）的代码。
仿真仓库本身不包含在本仓库内，见其主页。

## 功能（上层灰色 L2 平台，严格串行）

前提：机器人已由外部流程（斜坡调平 + 定位）沿红色斜坡 `ramp_red` 爬到**黄色中转台
`transfer_red`（0.6 m）**并停稳，车头朝西（yaw ≈ π）。场地几何：L1 平台 0.6 m，
中央灰色 L2 平台 0.9 m（高差 0.30 m，平台 3×3 m）。

1. `ENTRY_EAST` / `ENTRY_NORTH` —— 向东穿过 L1 西侧围墙缺口（世界 x≈-2.30），再向北到 L2 西面的接近通道（世界 y≈0）。
2. `ALIGN` —— 原地转到 yaw = +π/2：车头朝北，**右侧朝东**（朝向 L2 西立面）。
3. `APPROACH` —— 向东横移；右侧 BT08M 光束（下标 7、8）检测到 L2 立面后先停。
4. `LIFT` —— 四条腿同步抬升底盘（`lift_height`，为升降腿行程上限附近）。
5. `RIGHT` —— 收右腿（joint1+joint4）使右轮升到 L2 台阶面高度，**同时**以
   `step4_speed` 缓慢向台阶蠕动，让平台尽早承接右侧。
6. `CROSS` —— 继续东移，直到**左侧光电门**越过 L2 边缘。L2 平台足够深（3 m），
   可以比原来的下层台阶更多地开上平台，再动左轮，避免左轮悬空时的大幅侧倾。
7. `LEFT` / `FINAL` —— 收左腿（joint2+joint3）后完成最后一段东移：左光电门触发后
   再多走 `final_margin`，确保左轮真正落在 L2 平台上。

腿指令以 `leg_rate` 限速斜坡逼近（位置伺服 kp 很大，阶跃指令会把车弹起来）。
通过 odom 姿态监测倾角，横滚/俯仰超 `max_tilt` 即中止（ABORT）。

## 话题接口

只使用下表列出的既有话题：

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | `/ares/br/bt08m/distance` | `std_msgs/Float32MultiArray` |
| 订阅 | `/ares/br/photogate` | `std_msgs/UInt8MultiArray` |
| 订阅 | `/ares/br/d435i/imu` | `sensor_msgs/Imu` |
| 订阅 | `/ares/br/chassis/odom` | `nav_msgs/Odometry` |
| 订阅 | `/ares/br/joint/states` | `sensor_msgs/JointState` |
| 发布 | `/ares/br/chassis/vel` | `std_msgs/Float32MultiArray` |
| 发布 | `/ares/br/joint{1..4}/cmd_pos` | `std_msgs/Float64` |

## 参数

运行时参数的**唯一事实来源**是 `config/stair_climb.yaml`（`fsm.py` 的 `FsmParams`
默认值与之保持一致，有单测校验）：

- 进入段：`entry_x / entry_y / lane_y / entry_yaw / approach_yaw / waypoint_tol / yaw_tol / entry_speed / rotate_speed`
- 接近与横移：`bt08m_approach_threshold / climb_speed / step4_speed / final_margin`
- 台阶与抬升：`lift_height / step_height / leg_tol / leg_rate`
- 安全：`max_tilt / move_timeout`

修改 YAML 后重启控制器即生效，无需重新编译。

## 接口依赖与互斥

本包对仿真侧有以下行为前提（均由仿真仓库提供，不在本仓库内）：

- 升降腿力限：仿真启动时把 joint1–4 的力上限设为 ±200 N（仿真侧 `lift.yaml` 配置，
  唯一事实来源在仿真侧）。
- 腿锁：仿真在收到 `joint1–4/cmd_pos` 时自动释放对应 `drive_leg_lock_*` 腿锁。
- 底盘速度话题：默认 `/ares/br/chassis/vel`；若仿真以坡道调平模式
  （`ramp_level:=true`）启动，则启动本控制器时需带
  `chassis_vel_topic:=/ares/br/chassis/level_vel`（仿真此时只监听该门控话题）。
- **互斥**：不要与坡道调平控制器（`ares_ramp_control`）同时运行——两者都会发布
  `joint1–4` 的 `cmd_pos` 和底盘速度，会互相冲突。

## 编译与运行

本包是标准 ament_python 包，放入包含仿真包的工作区统一构建（ROS 2 Humble）：

```bash
cd <你的工作区>
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

运行顺序：

1. 启动仿真（若走「斜坡 → 黄色中转台」全流程，用 `ramp_level:=true` 启动仿真并先完成斜坡段，然后在启动本控制器前停掉调平节点）。
2. 机器人停到黄色中转台、车头朝西后，启动本控制器：

```bash
ros2 launch ares_stair_climb stair_climb.launch.py [chassis_vel_topic:=/ares/br/chassis/level_vel]
```

重跑：Ctrl+C 停控制器 → `ros2 service call /sim/reset std_srvs/srv/Trigger` →
重新定位并启动控制器。

## 测试

```bash
python3 -m pytest test -q
```
