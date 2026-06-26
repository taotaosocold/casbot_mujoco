# CasBot Mujoco

`casbot_mujoco` 是基于 MuJoCo 3.4.0 和 ROS2 Humble 开发的 CasBot 25DOF 人形机器人仿真器。仿真器通过 ROS2 `sensor_msgs::JointState` 消息与外部控制器通信，支持 PD 位置控制，实现仿真到实物的无缝切换。

## 目录结构

- `simulate/`: C++ 仿真器源码（三线程架构：物理线程 + ROS2 Bridge + 渲染线程）
- `casbot_robots/`: CasBot 机器人 MJCF 模型文件
  - `casbot25/`: 25DOF 模型（legs × 12 + head × 2 + waist × 1 + arms × 10）
- `CMakeLists.txt`: 顶层构建脚本
- `package.xml`: ROS2 包描述文件

## 电机顺序（25DOF）

匹配实机 EtherCAT 总线顺序（legs → head → waist → arms）：

```
0-5:   leg_l1~l6_joint        左腿 6DOF
6-11:  leg_r1~r6_joint        右腿 6DOF
12-13: head_yaw/pitch_joint   头部 2DOF
14:    waist_yaw_joint        腰部 1DOF
15-19: left arm 5DOF          左臂 (shoulder_pitch/roll/yaw, elbow_pitch, wrist_yaw)
20-24: right arm 5DOF         右臂 (同上)
```

## ROS2 通信

仿真器作为 `rclcpp::Node` 运行，通过以下四个 topic 与外部控制器通信：

| Topic | 方向(仿真侧) | 类型 | 频率 |
|-------|-------------|------|------|
| `/motion/joint_cmd` | 接收 | sensor_msgs::JointState | 1000Hz |
| `/motion/joint_state` | 发布 | sensor_msgs::JointState | 1000Hz |
| `/motion/imu` | 发布 | sensor_msgs::Imu | 1000Hz |
| `/motion/cmd_vel` | 发布 | geometry_msgs::Twist | 1000Hz |

### PD 控制

仿真器收到 `/motion/joint_cmd` 后执行 PD 位置控制：

```
ctrl[i] = effort + kp * (position - q_actual) + kd * (velocity - dq_actual)
```

Kp/Kd 通过 ROS2 参数配置，可运行时通过 `ros2 param set` 动态调整：

```bash
# 查看所有 PD 参数
ros2 param list /casbot_bridge

# 修改左腿膝关节 Kp
ros2 param set /casbot_bridge kp.leg_l1_joint 400.0
```

## 安装

### 1. 系统依赖

```bash
sudo apt install libyaml-cpp-dev libboost-all-dev libglfw3-dev
```

### 2. MuJoCo 3.4.0

MuJoCo 3.4.0 已编译在 `/home/casbot/Desktop/mujoco-3.4.0/build/`，项目通过符号链接引用：

```
simulate/mujoco/include -> /home/casbot/Desktop/mujoco-3.4.0/include
simulate/mujoco/lib     -> /home/casbot/Desktop/mujoco-3.4.0/build/lib
simulate/mujoco/simulate -> /home/casbot/Desktop/mujoco-3.4.0/simulate
```

### 3. ROS2 Humble

```bash
# 添加 ROS2 仓库
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装
sudo apt update
sudo apt install ros-humble-ros-base ros-humble-rclcpp ros-humble-sensor-msgs ros-humble-geometry-msgs
```

### 4. 编译 casbot_mujoco

```bash
cd /home/casbot/Desktop/casbot_mujoco
mkdir -p build && cd build
source /opt/ros/humble/setup.bash
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

### 5. 运行

```bash
source /opt/ros/humble/setup.bash
./casbot_mujoco -r casbot25 -s scene.xml
```

启动后可以看到加载了 CasBot 25DOF 人形机器人的 MuJoCo 仿真窗口。

在另一个终端中，发送关节指令测试：

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub /motion/joint_cmd sensor_msgs/msg/JointState "{name: ['leg_l1_joint'], position: [0.5]}" -1
```

查看仿真器发布的关节状态：

```bash
ros2 topic echo /motion/joint_state
```

## 仿真配置

配置文件位于 `simulate/config.yaml`：

```yaml
# 仿真器加载的机器人名称
robot: "casbot25"

# 机器人场景文件（相对于 casbot_robots/[robot]/）
robot_scene: "scene.xml"

# ROS2 DDS domain id
domain_id: 1
# 网卡名称，仿真建议使用本地回环
interface: "lo"

# 游戏手柄模拟
use_joystick: 0          # 1 启用
joystick_type: "xbox"    # 支持 "xbox" 和 "switch"
joystick_device: "/dev/input/js0"
joystick_bits: 16

# 是否输出机器人连杆、关节、传感器信息
print_scene_information: 1

# 是否使用虚拟挂带（用于人形机器人初始吊起）
enable_elastic_band: 0
```

## 命令行参数

| 参数 | 说明 | 示例 |
|------|------|------|
| `-h`, `--help` | 显示帮助信息 | `./casbot_mujoco -h` |
| `-r`, `--robot` | 机器人名称 | `-r casbot25` |
| `-s`, `--scene` | 场景文件 | `-s scene.xml` |
| `-i`, `--domain_id` | DDS domain id | `-i 1` |
| `-n`, `--network` | 网卡名称 | `-n lo` |

## 架构

```
┌──────────────────────────────────────────────────┐
│                    main.cc                       │
│                                                  │
│  ┌──────────────┐  ┌──────────────┐  ┌────────┐ │
│  │ PhysicsThread │  │ BridgeThread │  │ Render │ │
│  │              │  │              │  │ Thread │ │
│  │ mj_step()    │  │ CasbotBridge │  │ GLFW   │ │
│  │ wall-clock   │  │ rclcpp::Node │  │        │ │
│  │ sync         │  │ 1000Hz timer │  │        │ │
│  └──────┬───────┘  └──────┬───────┘  └────────┘ │
│         │                 │                      │
│    mjData->ctrl    mjData->sensordata             │
│         │                 │                      │
│         └────────┬────────┘                      │
│              mjModel/mjData                       │
│              (shared memory)                      │
└──────────────────────────────────────────────────┘
```

## 游戏手柄

设置 `use_joystick: 1` 后，仿真器会读取 `/dev/input/js*` 手柄设备。支持 Xbox 和 Switch 两种布局。手柄按键/摇杆映射可在 `simulate/src/physics_joystick.h` 的 `XBoxJoystick` / `SwitchJoystick` 类中修改。

## 虚拟挂带

用于人形机器人的初始吊挂调试。设置 `enable_elastic_band: 1` 启用。加载机器人后：

| 按键 | 功能 |
|------|------|
| `9` | 启用/松开挂带 |
| `7` 或 `↑` | 下放机器人（伸长挂带） |
| `8` 或 `↓` | 吊起机器人（缩短挂带） |
| `Backspace` | 重置仿真 |

## 相关链接

- [MuJoCo 文档](https://mujoco.readthedocs.io/en/stable/overview.html)
- [ROS2 Humble 文档](https://docs.ros.org/en/humble/)
- [sensor_msgs/JointState](https://docs.ros2.org/latest/api/sensor_msgs/msg/JointState.html)
