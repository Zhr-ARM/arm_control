# 真实硬件接入 ros2_control 架构分析

> 项目路径：`/home/zhr/Desktop/ros2_project/arm_control`
> 分析日期：2026-05-26

---

## 一、总体架构概览

项目将**达妙 DM-J4340 无刷电机**（4个）通过 **USB-CAN 适配器** 接入 ROS2 的 `ros2_control` 框架，同时通过 **USB 继电器模块** 控制气动吸盘。整体分为 **6 层**：

```
┌──────────────────────────────────────────────────────────────────┐
│                    第 6 层：应用层                                │
│   box_motion_node / moveit_plan_service / target_to_moveit       │
├──────────────────────────────────────────────────────────────────┤
│                    第 5 层：控制器层                              │
│   JointTrajectoryController + JointStateBroadcaster              │
│   (controller_manager 以 100Hz 管理)                              │
├──────────────────────────────────────────────────────────────────┤
│                    第 4 层：硬件抽象层                             │
│   ArmSystemHardware : hardware_interface::SystemInterface        │
│   (read/write 循环，插件形式加载)                                  │
├──────────────────────────────────────────────────────────────────┤
│                    第 3 层：协议层                                 │
│   dm_j4340_protocol.hpp → CAN 帧编解码、控制模式切换               │
│   (MIT / 位置速度 / 速度 / 力位混合 四种控制模式)                   │
├──────────────────────────────────────────────────────────────────┤
│                    第 2 层：传输层                                 │
│   usbcan_serial.hpp → USB-CAN 适配器串口收发                      │
│   (30字节发送帧 / 16字节接收帧，CRC8校验)                          │
├──────────────────────────────────────────────────────────────────┤
│                    第 1 层：物理硬件                               │
│   DM-J4340 电机 ×4 ← CAN 总线 ← USB-CAN 适配器 ← /dev/ttyACM0    │
│   气动吸盘 + 气阀 ← USB 继电器×2 ← /dev/ttyUSB0, /dev/ttyUSB1     │
└──────────────────────────────────────────────────────────────────┘
```

---

## 二、第 1 层：物理硬件

### 2.1 机械臂关节与电机对应关系

| 关节名 | 类型 | 电机 CAN ID | 限位 (rad) | 说明 |
|--------|------|------------|------------|------|
| `base_yaw_joint` | revolute | **1** | [-3.14, 3.14] | 底座旋转（绕 Z 轴） |
| `shoulder_pitch_joint` | revolute | **2** | [-0.42, 3.58] | 大臂俯仰 |
| `elbow_pitch_joint` | revolute | **3** | [0.0, 3.14] | 小臂俯仰 |
| `wrist_pitch_joint` | revolute | **4** | [-3.14, 0.3] | 手腕俯仰 |

电机为**达妙 DM-J4340 直流无刷伺服电机**，每个电机有独立的 CAN ID（1~4），全部挂载在同一 CAN 总线上。

### 2.2 连接拓扑

```
[上位机 PC]
    ├── USB 端口 1 → /dev/ttyACM0 → USB-CAN 适配器 → CAN_H/CAN_L → DM-J4340 电机×4
    ├── USB 端口 2 → /dev/ttyUSB0 → USB 继电器模块 1 → 吸盘电磁阀
    └── USB 端口 3 → /dev/ttyUSB1 → USB 继电器模块 2 → 气阀
```

**关键硬件清单：**

| 硬件 | 接口 | Linux 设备 | 参数 |
|------|------|-----------|------|
| 达妙 USB-CAN 适配器 | USB 串口 | `/dev/ttyACM0` | 921600 bps, 8N1 |
| DM-J4340 电机 ×4 | CAN 2.0B | CAN ID 1~4 | — |
| USB 继电器模块 1 | USB 串口 | `/dev/ttyUSB0` | 9600 bps, 吸盘控制 |
| USB 继电器模块 2 | USB 串口 | `/dev/ttyUSB1` | 9600 bps, 气阀控制 |

---

## 三、第 2 层：传输层 — USB-CAN 串口适配器

### 3.1 文件

`src/arm_control/include/dm_j4340_motor_driver/usbcan_serial.hpp`

### 3.2 串口配置

```cpp
void open(const std::string &port, int baudrate) {
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    // raw mode: 无行缓冲、无回显、无信号处理
    cfmakeraw(&options);
    // 8 数据位, 无校验, 1 停止位, 无硬件流控
    options.c_cflag |= CLOCAL | CREAD | CS8;
    options.c_cflag &= ~PARENB;   // 无校验
    options.c_cflag &= ~CSTOPB;   // 1 位停止
    options.c_cflag &= ~CRTSCTS;  // 无硬件流控
    // 非阻塞: VMIN=0, VTIME=0
}
```

关键点：
- **非阻塞模式** (`O_NONBLOCK`)：不会在无数据时卡死 `read()` 循环
- **`VMIN=0, VTIME=0`**：有数据就立即返回，无数据立即返回 0，保证实时性
- **波特率 921600**：高速串口，满足多电机高频反馈需求

### 3.3 适配器帧格式（发送帧 30 字节）

```
Byte 0:     0x55        (帧头 1)
Byte 1:     0xAA        (帧头 2)
Byte 2:     0x1E        (帧长 = 30)
Byte 3:     command     (0x03 = 普通 CAN 转发, 0x11 = 反馈帧)
Byte 4-7:   send_times  (重复发送次数, uint32 LE)
Byte 8-11:  send_interval_100us (发送间隔, uint32 LE)
Byte 12:    is_extended (0=标准帧, 1=扩展帧)
Byte 13-16: can_id      (CAN ID, uint32 LE)
Byte 17:    is_remote   (0=数据帧, 1=远程帧)
Byte 18:    dlc         (数据长度 0~8)
Byte 19-20: reserved
Byte 21-28: data[8]     (CAN 数据区)
Byte 29:    CRC8        (异或校验)
```

### 3.4 接收与解析

接收端通过 `read_frame()` 轮询 16 字节的 CAN 接收包，使用 `select()` 系统调用实现超时等待，避免忙等。收到数据后按帧格式提取 `can_id`、`data`、`dlc`、`command` 等字段，供上层协议层解析。

```cpp
bool read_frame(UsbCanFrame &frame, int timeout_ms) {
    // 先尝试从缓存解析一帧
    if (try_parse_frame(frame)) return true;
    // 用 select() 等待串口数据，超时则返回 false
    while (timeout_ms >= 0) {
        fd_set read_set; FD_SET(fd_, &read_set);
        select(fd_+1, &read_set, nullptr, nullptr, &timeout);
        // ...读取字节追加到 rx_buffer_，尝试解析
    }
}
```

### 3.5 关键设计决策

| 决策 | 原因 |
|------|------|
| 非阻塞 + select() | 既保证 `read()` 不阻塞整个控制循环，又避免忙等消耗 CPU |
| CRC8 校验 | 保证串口传输数据的完整性 |
| 发送帧支持重复发送 | 提高 CAN 总线通信可靠性，可配置重发次数和间隔 |
| 接收缓存 + 帧解析分离 | 串口字节流可能不完整，缓存后逐步解析完整帧 |

---

## 四、第 3 层：协议层 — DM-J4340 CAN 协议

### 4.1 文件

`src/arm_control/include/dm_j4340_motor_driver/dm_j4340_protocol.hpp`

### 4.2 CAN ID 分配规则

| 用途 | CAN ID 计算公式 | 说明 |
|------|----------------|------|
| MIT 模式控制帧 | `motor_id` | 直接使用电机 ID |
| 位置-速度模式控制帧 | `motor_id + 0x100` | 电机 ID + 256 |
| 速度模式控制帧 | `motor_id + 0x200` | 电机 ID + 512 |
| 力位混合模式控制帧 | `motor_id + 0x300` | 电机 ID + 768 |
| 寄存器读写 | `0x7FF` | 固定的寄存器访问 CAN ID |

### 4.3 四种控制模式

| 模式 | 枚举值 | 控制量 | 使用场景 |
|------|--------|--------|---------|
| **MIT** (阻抗控制) | 1 | 位置 + 速度 + Kp + Kd + 力矩 | 柔顺控制 |
| **PositionVelocity** (位置速度) | 2 | 目标位置(float) + 速度限制(float) | **本项目主用** |
| **Velocity** (速度) | 3 | 目标速度(float) | 纯速度控制 |
| **ForcePosition** (力位混合) | 4 | 位置(float) + 速度限制 + 电流限制 | 带力矩限制的位置控制 |

### 4.4 位置速度模式控制帧（本项目主用）

```cpp
inline std::array<uint8_t, 8> make_position_velocity_command(
    float position,   // 目标位置 (rad)
    float velocity    // 速度限制 (rad/s)
) {
    std::array<uint8_t, 8> data{};
    std::memcpy(data.data(), &position, sizeof(position));      // bytes 0-3
    std::memcpy(data.data() + 4, &velocity, sizeof(velocity));  // bytes 4-7
    return data;
}
```

### 4.5 反馈帧解析

电机主动上报或查询返回的反馈帧格式（16 位量化）：

```cpp
struct MotorFeedback {
    uint16_t motor_id;
    uint8_t  error_code;       // 高 4 位：错误码
    double   position;         // 16 位定点 → 浮点还原
    double   velocity;         // 12 位定点 → 浮点还原
    double   torque;           // 12 位定点 → 浮点还原
    uint8_t  mos_temperature;  // MOS 管温度
    uint8_t  rotor_temperature;// 转子温度
};
```

量化还原公式（以位置为例）：
$$
\text{position} = \frac{\text{raw\_value}}{2^{16} - 1} \times (p_{\text{max}} - p_{\text{min}}) + p_{\text{min}}
$$

默认量程：位置 ±12.5 rad，速度 ±8.0 rad/s，力矩 ±28.0 N·m

### 4.6 特殊命令

| 命令 | CAN 数据区 (byte 7) | 说明 |
|------|---------------------|------|
| 电机使能 | `0xFC` | 上电使能，发送到 `CAN ID = motor_id` |
| 电机失能 | `0xFD` | 断电释放，发送到 `CAN ID = motor_id` |
| 保存零点 | `0xFE` | 当前位置记为 0，发送到 `CAN ID = motor_id` |
| 清除错误 | `0xFB` | 清除电机错误状态 |
| 刷新反馈 | `0xCC` (`byte 2`) | 请求电机立即上报状态，发送到 `CAN ID = 0x7FF` |
| 读寄存器 | `0x33` (`byte 2`) | 读取电机参数寄存器，发送到 `CAN ID = 0x7FF` |
| 写寄存器 | `0x55` (`byte 2`) | 写入电机参数寄存器，发送到 `CAN ID = 0x7FF` |

### 4.7 寄存器表（部分）

| 寄存器 | 地址 | 类型 | 说明 |
|--------|------|------|------|
| `CTRL_MODE` | 0x0A | uint32 | 控制模式选择 |
| `MST_ID` | 0x07 | uint32 | 电机 CAN ID |
| `ACC` / `DEC` | 0x04 / 0x05 | float | 加减速度 |
| `MAX_SPD` | 0x06 | float | 最大速度 |
| `PMAX` / `VMAX` / `TMAX` | 0x15/0x16/0x17 | float | 位置/速度/力矩上限 |

---

## 五、第 4 层：硬件抽象层 — ArmSystemHardware

### 5.1 文件

- 头文件：`src/arm_control/include/arm_control/arm_system_hardware.hpp`
- 实现：`src/arm_control/src/arm_system_hardware.cpp`
- 插件注册：`src/arm_control/arm_hardware_plugins.xml`

### 5.2 类继承关系

```
hardware_interface::SystemInterface          ← ros2_control 基类
        ↑
arm_control::ArmSystemHardware               ← 自定义硬件插件
```

通过 `PLUGINLIB_EXPORT_CLASS` 宏注册为 pluginlib 插件，ros2_control 框架通过插件名 `arm_control/ArmSystemHardware` 动态加载。

### 5.3 插件注册文件

```xml
<!-- arm_hardware_plugins.xml -->
<library path="arm_system_hardware">
  <class name="arm_control/ArmSystemHardware"
         type="arm_control::ArmSystemHardware"
         base_class_type="hardware_interface::SystemInterface">
  </class>
</library>
```

CMakeLists.txt 中通过以下命令导出：
```cmake
pluginlib_export_plugin_description_file(
  hardware_interface
  arm_hardware_plugins.xml
)
```

### 5.4 生命周期详解

ros2_control 框架按以下顺序调用硬件接口的生命周期方法：

```
on_init() → on_configure() → on_activate() → [ read()/write() 循环 ] → on_deactivate() → on_cleanup() → on_shutdown()
```

#### Step 1: `on_init()` — 参数解析

从 URDF 的 `<ros2_control>` 标签中读取所有配置参数：

```cpp
// 硬件级参数
serial_port_        = "/dev/ttyACM0"       // 来自 <hardware><param>
serial_baudrate_    = 921600
timeout_ms_         = 10
retry_count_        = 3
control_mode_       = PositionVelocity     // 来自 control_mode 参数
enable_on_activate_ = true                 // 激活时自动使能电机
save_zero_on_activate_ = true              // 激活时保存当前为零点
home_on_deactivate_ = true                 // 停用时回零
home_on_shutdown_   = true                 // 关机时回零
disable_on_deactivate_ = true              // 停用时失能电机
// ...

// 关节级参数（每个 joint 独立）
for each joint:
    motor_id        // 电机 CAN ID
    direction       // 旋转方向 (±1.0)
    zero_offset     // 零点偏移
    gear_ratio      // 减速比
    velocity_limit  // 速度限制
    lower_limit / upper_limit  // 软件限位
```

#### Step 2: `on_configure()` — 打开串口 + 检测电机

```cpp
// 1. 打开 USB-CAN 串口（最多重试 10 次，间隔 300ms）
bus_.open(serial_port_, serial_baudrate_);
bus_.discard_pending();  // 清空残留数据

// 2. 逐个检测电机是否在线
for each joint:
    feedback = read_motor_feedback(motor_id);  // 发刷新命令 + 等待反馈
    if 有反馈:
        记录初始位置和速度
    else if 寄存器可读:
        标记在线但无反馈
    else:
        电机不在线 → 如果 require_motors_on_configure_=true 则失败
```

**电机检测流程：**
```
上位机 → CAN ID=0x7FF → "刷新反馈"命令(0xCC) → 电机
上位机 ← CAN ID=motor_id ← 反馈帧(位置/速度/力矩/温度) ← 电机
```

#### Step 3: `on_activate()` — 激活电机

```cpp
for each motor:
    // 1. (可选) 清除电机错误
    send_frame(motor_id, 0xFB);

    // 2. (首次) 保存当前位置为零点
    send_frame(motor_id, 0xFE);  // 使当前位置 = 0 rad
    sleep(100ms);

    // 3. 切换到位置-速度控制模式
    write_motor_register(CTRL_MODE, PositionVelocity=2);
    //   通过 CAN ID=0x7FF 写入寄存器 0x0A，等待电机应答

    // 4. 使能电机
    send_frame(motor_id, 0xFC);  // 电机上电

    // 5. 读取初始反馈
    feedback = read_motor_feedback(motor_id);
    hw_positions_[i] = feedback.position;
    hw_commands_[i]  = hw_positions_[i];  // 初始命令 = 当前位置

active_ = true;
```

#### Step 4: `read()` — 读取电机反馈（100Hz 循环调用）

```cpp
hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration& period) {
    // 模式 A (read_feedback_in_read_=false, 默认):
    //   被动接收电机主动上报的反馈帧
    UsbCanFrame frame;
    while (bus_.read_frame(frame, 0)) {  // 非阻塞轮询所有缓存帧
        if (是寄存器应答) continue;
        feedback = parse_feedback(frame);
        if (有效) latest_feedback_[motor_id] = feedback;
    }

    // 模式 B (read_feedback_in_read_=true):
    //   主动向每个电机发送刷新命令并等待反馈

    // 更新状态接口
    for each joint:
        feedback = latest_feedback_[motor_id];
        hw_positions_[i]  = motor_to_joint_position(feedback.position);
        hw_velocities_[i] = motor_to_joint_velocity(feedback.velocity);
        // 如果速度为 0，用位置差分估算
        if (|velocity| < 1e-6)
            hw_velocities_[i] = (new_pos - prev_pos) / period;
}
```

**坐标转换公式：**
$$
\text{joint\_position} = \frac{\text{motor\_position} - \text{zero\_offset}}{\text{direction} \times \text{gear\_ratio}}
$$
$$
\text{motor\_position} = \text{zero\_offset} + \text{direction} \times \text{gear\_ratio} \times \text{joint\_position}
$$

#### Step 5: `write()` — 发送位置命令（100Hz 循环调用）

```cpp
hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) {
    if (!active_) return OK;

    for each joint:
        // 1. 软件限位钳制
        command = clamp(hw_commands_[i], lower_limit, upper_limit);

        // 2. 坐标转换: 关节角 → 电机位置
        motor_position = joint_to_motor_position(i, command);

        // 3. 组装位置-速度控制帧并发送
        switch (control_mode_) {
        case PositionVelocity:
            // CAN ID = motor_id + 0x100
            // Data = [pos_float(4B)][vel_limit_float(4B)]
            send_frame(motor_id + 0x100,
                       make_position_velocity_command(motor_position, vel_limit));
            break;
        // ... 其他模式
        }
}
```

**命令数据流：**
```
controller_manager 写入 hw_commands_[i]
    → write() 读取
    → 坐标转换 + 限位
    → make_position_velocity_command()
    → usbcan_serial::send_frame() 封装 30 字节发送帧
    → ::write() 系统调用写入 /dev/ttyACM0
    → USB-CAN 适配器转发到 CAN 总线
    → 电机执行
```

#### Step 6: `on_deactivate()` / `on_shutdown()` — 安全停机

```cpp
void run_stop_sequence(bool home_first, bool disable_after) {
    active_ = false;  // 停止 write() 发送命令

    if (home_first) {
        // 以 50Hz 持续 4 秒向所有电机发送位置=0 的命令
        move_to_zero_position();
    }
    if (disable_after) {
        // 逐个发送失能命令 (CAN ID=motor_id, data[7]=0xFD)
        disable_motors();
    }
}
```

### 5.5 导出的接口

```cpp
// 状态接口 (每个关节 2 个)
export_state_interfaces():
    joint_name/position  → &hw_positions_[i]
    joint_name/velocity  → &hw_velocities_[i]

// 命令接口 (每个关节 1 个)
export_command_interfaces():
    joint_name/position  → &hw_commands_[i]
```

ros2_control 框架通过直接读写这些内存指针来交换数据，**零拷贝**，高效。

---

## 六、第 5 层：控制器层 — ros2_control Controllers

### 6.1 配置文件

`src/arm_movelt/config/ros2_controllers.yaml`

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100  # Hz — 控制循环频率

    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

arm_controller:
  ros__parameters:
    joints:
      - base_yaw_joint
      - shoulder_pitch_joint
      - elbow_pitch_joint
      - wrist_pitch_joint
    command_interfaces:
      - position       # 输出位置命令到硬件接口
    state_interfaces:
      - position       # 从硬件接口读取位置
      - velocity       # 从硬件接口读取速度
```

### 6.2 两个控制器的职责

| 控制器 | 类型 | 输入 | 输出 | 频率 |
|--------|------|------|------|------|
| **joint_state_broadcaster** | 广播器 | 硬件接口的 position/velocity | `/joint_states` 话题 | 100Hz 读取，默认发布频率 |
| **arm_controller** | 轨迹跟踪 | `/arm_controller/joint_trajectory` 话题 | 硬件接口的 position 命令 | 100Hz 插值 + 写入 |

### 6.3 轨迹执行流程

```
MoveIt 规划结果 (JointTrajectory)
    ↓ 发布到 /arm_controller/joint_trajectory
arm_controller (JointTrajectoryController)
    ↓ 100Hz 插值：在轨迹点之间线性/样条插值
    ↓ 写入 hw_commands_[i]（内存指针）
ArmSystemHardware::write()
    ↓ 坐标转换 + CAN 帧封装
    ↓ 串口发送
DM-J4340 电机执行
    ↓ 反馈
ArmSystemHardware::read()
    ↓ 更新 hw_positions_[i], hw_velocities_[i]
joint_state_broadcaster
    ↓ 发布
/joint_states 话题 → MoveIt / RViz / 其他节点
```

---

## 七：URDF/XACRO 中的 ros2_control 配置

### 7.1 文件

`src/arm_model/urdf/robot_arm.real.xacro`

### 7.2 核心配置结构

```xml
<ros2_control name="RealSystem" type="system">
    <!-- 硬件插件声明 -->
    <hardware>
        <plugin>arm_control/ArmSystemHardware</plugin>
        <!-- 与 arm_hardware_plugins.xml 中的 class name 一致 -->

        <!-- 硬件级参数 → on_init() 中读取 -->
        <param name="serial_port">/dev/ttyACM0</param>
        <param name="serial_baudrate">921600</param>
        <param name="control_mode">position_velocity</param>
        <param name="enable_on_activate">true</param>
        <param name="save_zero_on_activate">true</param>
        <param name="home_on_deactivate">true</param>
        <!-- ... -->
    </hardware>

    <!-- 关节 1: 底座旋转 -->
    <joint name="base_yaw_joint">
        <param name="motor_id">1</param>           <!-- CAN ID -->
        <param name="direction">1.0</param>         <!-- 方向 -->
        <param name="gear_ratio">1.0</param>        <!-- 减速比 -->
        <param name="velocity_limit">1.0</param>    <!-- 速度限制 -->
        <command_interface name="position">
            <param name="min">-3.14</param>
            <param name="max">3.14</param>
        </command_interface>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
    </joint>

    <!-- 关节 2/3/4 类似，略 -->
</ros2_control>
```

### 7.3 与纯 URDF 的关系

```
robot_arm.urdf              ← 机械结构定义（link、joint、惯性、碰撞、视觉）
        ↑ xacro:include
robot_arm.real.xacro        ← 添加 <ros2_control> 标签 + world 固定关节
```

URDF 定义了运动学链：
```
world → base_link → base_yaw_joint → base_yaw_Link
     → shoulder_pitch_joint → upper_arm_link
     → elbow_pitch_joint → forearm_link
     → wrist_pitch_joint → wrist_link
     → end_effector_link (fixed) → end_effector_fixed_joint (工具坐标系)
```

### 7.4 URDF 关节与 ros2_control 关节的映射

`<ros2_control>` 中的 `<joint name="...">` **必须**与 URDF 中的 `<joint name="...">` 完全一致。ros2_control 框架通过名称完成匹配：

```
URDF joint                 ros2_control joint        motor CAN ID
───────────────────────────────────────────────────────────────
base_yaw_joint       ←→    base_yaw_joint      ←→    1
shoulder_pitch_joint ←→    shoulder_pitch_joint ←→    2
elbow_pitch_joint    ←→    elbow_pitch_joint    ←→    3
wrist_pitch_joint    ←→    wrist_pitch_joint    ←→    4
```

---

## 八：启动集成 — launch 文件分析

### 8.1 文件

`src/arm_movelt/launch/real_robot.launch.py`

### 8.2 启动的节点及其作用

```python
return LaunchDescription([
    # 1. 声明启动参数
    DeclareLaunchArgument("serial_port", default="/dev/ttyACM0"),
    DeclareLaunchArgument("serial_baudrate", default="921600"),
    DeclareLaunchArgument("use_moveit", default="true"),
    DeclareLaunchArgument("suction_relay1_port", default="/dev/ttyUSB0"),
    DeclareLaunchArgument("suction_relay2_port", default="/dev/ttyUSB1"),
    # ...

    # 2. robot_state_publisher — 发布 /robot_description + /tf
    Node(package="robot_state_publisher",
         executable="robot_state_publisher",
         parameters=[robot_description]),

    # 3. ros2_control_node — controller_manager 主节点
    Node(package="controller_manager",
         executable="ros2_control_node",
         parameters=[robot_description, controllers_file]),

    # 4. 延迟 2 秒后 spawn 控制器（等 controller_manager 就绪）
    TimerAction(period=2.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster"]),
        Node(package="controller_manager", executable="spawner",
             arguments=["arm_controller"]),
    ]),

    # 5. move_group — MoveIt 2 运动规划引擎
    Node(package="moveit_ros_move_group", executable="move_group"),

    # 6. moveit_plan_service — 自定义 IK 求解服务
    Node(package="arm_control", executable="moveit_plan_service"),

    # 7. target_to_moveit — 命令转换节点
    Node(package="arm_control", executable="target_to_moveit"),

    # 8. box_motion_node — 箱子抓取流程编排
    Node(package="arm_control", executable="box_motion_node"),

    # 9. suction_controller_node — 吸盘继电器控制
    Node(package="suction_controller", executable="suction_controller_node"),

    # 10. RViz2 — 可视化（可选）
    Node(package="rviz2", executable="rviz2", condition=IfCondition(use_rviz)),
])
```

### 8.3 启动时序

```
t=0s    ros2_control_node 启动 → 加载 robot_description → 实例化 ArmSystemHardware
        → on_init() → on_configure() → 打开串口 → 检测电机
        robot_state_publisher 启动 → 发布 /tf 静态变换
t=2s    controller_manager spawner 启动
        → on_activate() → 电机使能 → 保存零点 → 切换控制模式
        → arm_controller 开始接收轨迹
        → joint_state_broadcaster 开始发布 /joint_states
t=2s+   move_group / moveit_plan_service / box_motion_node 启动
        suction_controller_node 启动 → 打开继电器串口
```

---

## 九：应用层

### 9.1 moveit_plan_service — 自定义 IK 求解服务

**文件：** `src/arm_control/src/moveit_plan_service.cpp`

**服务定义：** `src/arm_control/srv/PlanMove.srv`

```
# 请求
float64 x, y, z           # 笛卡尔目标位置
bool use_level_constraint  # 保持工具 Z 轴竖直（吸盘水平）
float64 wrist_level_offset # 手腕角度补偿
# ... 可选 6D 姿态
bool execute               # 是否直接执行轨迹

# 响应
bool success
string message
```

**求解流程：**

```
1. 获取当前关节状态（从 /joint_states 或 MoveGroupInterface）
2. 设置目标位置约束 (x, y, z)
3. 如果 use_level_constraint=true:
     设置工具方向约束：末端法兰 Z 轴保持竖直（与重力方向对齐）
4. 调用 MoveIt 数值 IK 求解器（基于 KDL，含阻尼最小二乘法）
5. 对求解结果进行关节限位钳制
6. 调用 MoveGroupInterface::plan() 规划轨迹
7. (可选) 调用 MoveGroupInterface::execute() 执行
```

### 9.2 box_motion_node — 箱子抓取流程

**文件：** `src/arm_control/src/box_motion_node.cpp`

**状态机流程：**

```
订阅 /arm_box_motion/start (Empty)
    ↓
Step 1: 接近 (Approach)
    → 调用 plan_moveit: 移动到箱子上方安全高度
    → x = box_center_distance, z = box_top + approach_offset
    ↓
Step 2: 接触 (Contact)
    → 移动到箱子表面
    → z = box_top - touch_push (轻微下压)
    ↓
Step 3: 吸附 (Suction)
    → 发布 /suction/enable = true (吸盘吸气)
    → 等待 suction_settle_s (吸附稳定时间)
    ↓
Step 4: 抬起 (Lift)
    → 移动到抬起高度
    → z = box_top + lift_height
    ↓
Step 5: 回收 (Retract)
    → 向 base_link 方向回收
    → x = box_center_distance - retract
    ↓
订阅 /arm_home_motion/start (Empty)
    → 关闭吸盘 → 发布回零关节轨迹到 /arm_controller/joint_trajectory
```

### 9.3 target_to_moveit — 交互式命令

**文件：** `src/arm_control/src/arm_controller.cpp`

```
订阅 /controller_command (String, 格式: "x y z")
    → 解析三个浮点数
    → 调用 plan_moveit 服务
    → 请求执行轨迹
```

### 9.4 suction_controller — 吸盘控制

**文件：** `src/suction_controller/src/suction_controller/suction_controller_node.py`

**串口继电器协议（Modbus-like 简易协议）：**

| 命令 | 十六进制 | 说明 |
|------|----------|------|
| 通道 1 ON | `A0 01 01 A2` | 继电器闭合 |
| 通道 1 OFF | `A0 01 00 A1` | 继电器断开 |

**控制逻辑：**

```python
# 订阅 /suction/enable (Bool)
def _on_suction_command(msg):
    if msg.data == True:   # 吸取
        write_relay(relay1, ON)   # 吸盘电磁阀通电 → 真空吸附
    else:                  # 释放
        write_relay(relay1, OFF)  # 吸盘电磁阀断电
        write_relay(relay2, ON)   # 气阀通电 → 正压吹气
        Timer(3.0s):
            write_relay(relay2, OFF)  # 脉冲结束
```

**为什么吸盘/气阀不走 ros2_control？**
因为它们是简单的开关量控制，不需要闭环反馈，直接用 ROS2 Topic + Python 串口控制即可，降低了系统耦合度。

---

## 十：完整数据流闭环

### 10.1 从用户指令到电机运动

```
┌─────────────────────────────────────────────────────────────────┐
│  用户命令（例如：移动到箱子位置）                                  │
└───────────────────────────┬─────────────────────────────────────┘
                            │
  ┌─────────────────────────┼─────────────────────────────────────┐
  │  box_motion_node        │                                     │
  │  构造 PlanMove 请求     │                                     │
  └──────────┬──────────────┘                                     │
             │ 服务调用                                             │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  moveit_plan_service                 │                         │
  │  1. 订阅 /joint_states 获取当前状态    │                         │
  │  2. 设置位置约束 (x, y, z)            │                         │
  │  3. 设置工具方向约束 (Z 轴竖直)        │                         │
  │  4. 调用 KDL 数值 IK (阻尼最小二乘)    │                         │
  │  5. MoveGroupInterface::plan() 轨迹   │                         │
  │  6. MoveGroupInterface::execute()     │                         │
  └──────────┬───────────────────────────┘                         │
             │ 发布 JointTrajectory 到                              │
             │ /arm_controller/joint_trajectory                    │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  arm_controller                      │  100Hz                  │
  │  (JointTrajectoryController)         │                         │
  │  轨迹插值 → 写入 hw_commands_[0..3]   │                         │
  └──────────┬───────────────────────────┘                         │
             │ 内存指针写入                                         │
             ▼                                                     │
  ┌──────────────────────────────────────────────────────────────┐ │
  │  ArmSystemHardware::write()         100Hz                    │ │
  │  1. clamp(joint_pos, lower, upper)  — 软件限位                │ │
  │  2. joint_to_motor_position()       — 坐标转换                │ │
  │  3. make_position_velocity_command() — CAN 帧封装             │ │
  │  4. bus_.send_frame(can_id, data)   — 30字节适配器帧封装       │ │
  │  5. ::write(fd_, frame, 30)         — 串口写入                │ │
  └──────────┬───────────────────────────────────────────────────┘ │
             │ USB 串口 (/dev/ttyACM0, 921600bps)                  │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  USB-CAN 适配器                      │                         │
  │  30字节 → CAN 帧转发                 │                         │
  └──────────┬───────────────────────────┘                         │
             │ CAN 总线 (CAN_H / CAN_L)                            │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  DM-J4340 电机 (CAN ID 1~4)          │                         │
  │  解析位置速度命令 → FOC 控制 → 转动    │                         │
  │  上报反馈帧 (位置/速度/力矩/温度)      │                         │
  └──────────┬───────────────────────────┘                         │
             │ CAN 反馈帧                                           │
             ▼                                                     │
  ┌──────────────────────────────────────────────────────────────┐ │
  │  ArmSystemHardware::read()           100Hz                   │ │
  │  1. bus_.read_frame()               — 非阻塞轮询串口          │ │
  │  2. parse_feedback()                — 解析 16 位定点数据      │ │
  │  3. motor_to_joint_position()       — 逆坐标转换              │ │
  │  4. 存入 hw_positions_[], hw_velocities_[]                    │ │
  └──────────┬───────────────────────────────────────────────────┘ │
             │ 内存指针读取                                         │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  joint_state_broadcaster             │                         │
  │  发布 /joint_states (sensor_msgs)     │                         │
  └──────────┬───────────────────────────┘                         │
             │                                                     │
             ▼                                                     │
  ┌──────────────────────────────────────┐                         │
  │  moveit_plan_service / RViz          │                         │
  │  接收当前状态 → 下一次规划的起点       │                         │
  └──────────────────────────────────────┘                         │
```

### 10.2 关键数据速率

| 环节 | 频率 | 说明 |
|------|------|------|
| controller_manager 更新 | **100 Hz** | `ros2_controllers.yaml` 中配置 |
| write() 发送命令 | **100 Hz** | 与 controller_manager 同步 |
| read() 读取反馈 | **100 Hz** | 被动接收模式，非阻塞轮询 |
| 电机 CAN 反馈 | **~100 Hz** | 电机主动上报或按需查询 |
| /joint_states 发布 | 默认频率 | joint_state_broadcaster 发布 |
| MoveIt 规划 | 按需 | 仅在收到规划请求时执行 |

### 10.3 两种反馈读取策略

| 策略 | `read_feedback_in_read_` | 原理 | 适用场景 |
|------|--------------------------|------|---------|
| **被动接收**（默认） | `false` | 电机持续主动上报反馈，`read()` 只收集已到达的帧 | 电机已配置为自动上报模式 |
| **主动查询** | `true` | `read()` 中向每个电机发送刷新命令 (0xCC)，等待反馈 | 电机未配置自动上报，或需要按需读取 |

---

## 十一、关键设计亮点总结

| 设计点 | 实现方式 | 好处 |
|--------|---------|------|
| **分层解耦** | 传输层/协议层/硬件抽象层严格分离 | 更换电机型号只需修改协议层 |
| **pluginlib 插件机制** | `PLUGINLIB_EXPORT_CLASS` | ros2_control 框架通过配置文件动态加载 |
| **非阻塞串口** | `O_NONBLOCK` + `select()` | 不影响 100Hz 控制循环 |
| **多控制模式** | MIT/PV/Vel/ForcePosition 四种 | 可灵活切换刚性和柔性控制 |
| **安全停机** | 回零 + 失能 + 串口关闭 | 防止意外掉电后电机飞车 |
| **坐标转换** | direction + zero_offset + gear_ratio | 适配不同安装方向和减速比 |
| **内存指针接口** | `export_*_interfaces()` 返回裸指针 | 零拷贝数据交换 |
| **吸盘独立控制** | ROS2 Topic → Python 串口 | 简单可靠，不与实时控制循环耦合 |

---

## 十二、启动命令

```bash
# 完整启动真实机器人
ros2 launch arm_movelt real_robot.launch.py \
  serial_port:=/dev/ttyACM0 \
  serial_baudrate:=921600 \
  suction_relay1_port:=/dev/ttyUSB0 \
  suction_relay2_port:=/dev/ttyUSB1

# 发送箱子抓取命令
ros2 topic pub /arm_box_motion/start std_msgs/msg/Empty "{}"

# 发送回零命令
ros2 topic pub /arm_home_motion/start std_msgs/msg/Empty "{}"

# 交互式目标点
ros2 topic pub /controller_command std_msgs/msg/String "data: '0.3 0.0 0.15'"

# 手动控制吸盘
ros2 topic pub /suction/enable std_msgs/msg/Bool "data: true"
```

---

## 附录：项目文件结构索引

```
src/
├── arm_control/                              # 核心控制包
│   ├── include/arm_control/
│   │   ├── arm_system_hardware.hpp           # 硬件接口头文件
│   │   └── dm_j4340_motor_driver/
│   │       ├── dm_j4340_protocol.hpp         # CAN 协议编解码
│   │       └── usbcan_serial.hpp             # USB-CAN 串口传输
│   ├── src/
│   │   ├── arm_system_hardware.cpp           # 硬件接口实现 ★核心★
│   │   ├── arm_controller.cpp                # target_to_moveit 节点
│   │   ├── moveit_plan_service.cpp           # IK 求解服务
│   │   ├── box_motion_node.cpp               # 箱子抓取流程
│   │   └── dm_j4340_scan_node.cpp            # 电机扫描工具
│   ├── srv/PlanMove.srv                      # 自定义规划服务
│   ├── config/box_motion.yaml                # 箱子参数
│   ├── arm_hardware_plugins.xml              # 插件注册 ★关键★
│   ├── CMakeLists.txt                        # 构建配置
│   └── package.xml
│
├── arm_model/                                # 机器人模型包
│   └── urdf/
│       ├── robot_arm.urdf                    # 纯运动学结构
│       ├── robot_arm.real.xacro              # 真实硬件 ros2_control ★关键★
│       ├── robot_arm.gazebo.xacro            # Gazebo 仿真配置
│       └── model/                            # STL 网格
│
├── arm_movelt/                               # MoveIt 配置与启动
│   ├── launch/
│   │   └── real_robot.launch.py              # 主启动文件 ★入口★
│   └── config/
│       ├── ros2_controllers.yaml             # 控制器配置
│       ├── kinematics.yaml                   # KDL IK 求解器
│       ├── joint_limits.yaml                 # 关节限位
│       └── robot_arm.srdf                    # 语义描述
│
└── suction_controller/                       # 吸盘控制包
    ├── src/suction_controller/
    │   └── suction_controller_node.py        # 继电器串口控制
    ├── config/suction_controller.yaml        # 继电器参数
    └── launch/suction_controller.launch.py   # 独立启动文件
```
