# DM-MC02 ROS 2 实机接口

首次联调的串口配置和标定步骤见实机操作指南。[实机操作指南](../../完整操作指南_从串口读取到运行.md)

与 `/home/yaq/RoboMaster_S27-main` 中的固件源码同步使用 USB 协议 v3。刷入包含 v3 接收代码的固件后再启动此 ROS 插件。v2 固件与 v3 ROS 插件不能互通。

## 当前配置与标定

默认 `allow_enable=0`，只收遥测。当前固件电机侧限位：

| 轴 | 最小值 rad | 最大值 rad |
|---|---:|---:|
| J1 | -2.23882553 | 2.25446674 |
| J2 | -2.05669899 | 0 |
| J3 | -3.00016972 | 0 |
| J4 | 0 | 3.00567291 |
| J5 | -0.904316101 | 1.40938965 |
| J6 | -2.15582775 | 0.989656677 |
| Grip | -12 | 0 |

唯一的实机标定配置入口是 [dm_mc02.ros2_control.xacro](urdf/dm_mc02.ros2_control.xacro)：

- 机械臂位置按 `q_ros = sign * position_scale * (q_mcu - offset)` 换算。速度使用相同的比例和方向。实测方向、URDF 零位的电机读数和位置比例后，填写 `jointN_sign`、`jointN_offset`、`jointN_position_scale`，再设置 `mapping_calibrated=1`。现有默认值用于只读检查。J2/J3 的电机角度范围与 URDF 范围符号相反，需逐轴核对。
- 六轴反馈力矩按 `tau_ros = sign * tau_mcu / effort_scale` 换算。每轴的 `jointN_effort_scale` 默认值为 1，实机换算取实测比例。
- 当前固件源码的 `ARM_MODE_PC_CONTROL` 枚举值为 9，`pc_arm_mode` 默认设为 9。若运行的固件遥测报告 10，可在 Xacro 中明确改为 10。
- joint1～joint6 提供 effort 命令接口，joint8 没有 effort 命令接口。`jointN_effort_scale` 的默认值 1 仍需实机标定，`jointN_effort_limit_nm` 默认值 0 会让硬件插件将前馈钳为零。
- 固件 `APP/arm_torque_ff_config.h` 的 `PC_TORQUE_FF_ENABLE` 默认关闭，六轴限幅和变化率也默认为零。ROS 重力控制器默认不启用，`gravity_scale`、六轴 effort 上限和变化率上限均为零。
- 固件 J2/J3 的 zero_position 是固件动作目标，不自动等于 URDF offset。
- 夹爪：分别实测 `grip_mcu_closed/open` 与对应 `grip_q_close_m/open_m`，完成后设置 `grip_calibrated=1`。固件 -12 是硬限位，不是实测闭合端点。默认两个电机端点均为 0 占位；标为已标定但端点重合会报错。
- `grip_command_enable=0` 时，7 路命令中的夹爪始终保持使能首帧的原始反馈角度。不会把负角度夹到 0，也不会因 arm_controller 激活而开爪。
- 未标定夹爪的 joint8 位置/速度/力不伪造为米制值，而是 NaN。日志 `grip_motor` 提供原始电机角度（rad），供标定使用。
- `allow_enable=1` 要求机械臂映射已标定；夹爪控制器要求夹爪已标定且允许命令。机械臂直接轨迹控制可保持未标定夹爪，但 MoveIt 要求夹爪反馈也完成标定，以获得完整的碰撞模型状态。

修改配置后重新构建并 source 工作区。硬件限位只可收紧，不能超出上述固件范围。

## 构建与只读检查（Ubuntu / ROS 2 Humble）

构建需要 Pinocchio C++ 开发库。串口硬件插件和重力控制器分别加载，普通只读遥测可使用 ROS Humble 环境。若旧版启动报缺少 `libpinocchio_parsers.so`，先停止旧 launch 并重建。

```bash
cd /home/yaq/ARM_ROS
source /home/yaq/venvs/pinocchio/activate_ros.bash
colcon build --symlink-install --packages-up-to dm_mc02_hardware
source install/setup.bash
colcon test --packages-select dm_mc02_hardware --event-handlers console_direct+
colcon test-result --verbose
```

终端 A 启动只读遥测。

```bash
source /opt/ros/humble/setup.bash
source /home/yaq/ARM_ROS/install/setup.bash
export ARM_DEVICE=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_316336713233-if00
ros2 launch dm_mc02_hardware bringup.launch.xml allow_enable:=0 device:="$ARM_DEVICE"
```

终端 B 检查关节状态。

```bash
source /opt/ros/humble/setup.bash
source /home/yaq/ARM_ROS/install/setup.bash
ros2 topic echo /joint_states --once
```

XML 入口转发到 `bringup.launch.py`。默认只启动 joint_state_broadcaster，轨迹控制器需要手动启动。日志包含模式、状态、故障位、反馈有效位、ACK 错误码、夹爪原始角度和停止原因。

## 使能与轨迹

完成标定配置后，停止只读节点并重新启动：

```bash
ros2 launch dm_mc02_hardware bringup.launch.xml allow_enable:=1 device:="$ARM_DEVICE"
ros2 run controller_manager spawner arm_controller
# 仅在已标定并设置 grip_command_enable=1 时：
ros2 run controller_manager spawner gripper_controller
```

遥控左上右上进入 PC 模式。当模式编号匹配、电机就绪且七路反馈新鲜时，插件发送 ENABLE，核对 ACK 序号，再等待 MCU 的 ENABLED/RUNNING 状态和故障清零。首帧原样使用七路反馈微弧度值。随后每 20 ms 发 POSITION_CMD，有效期 100 ms。

只有被控制器 claim 的关节接受命令；未 claim 的关节保持最近目标。非法数值、越限或单帧超过 0.01 rad 均撤销 PC 控制。read() 仅接收反馈，write() 在控制器更新后生成命令，避免发送上一控制周期的命令。

## MoveIt 实机入口

```bash
ros2 launch dm_mc02_hardware bringup.launch.xml allow_enable:=1 use_moveit:=true use_rviz:=true device:="$ARM_DEVICE"
ros2 run controller_manager spawner arm_controller
```

该入口给 robot_state_publisher、ros2_control、move_group 和 RViz 传入同一份实机模型：

- 关节位置范围取 URDF 与映射后电机限位的交集；空交集会报错，提示检查 sign/offset。
- 机械臂规划最大速度 0.4 rad/s、加速度 0.8 rad/s²，低于固件的 0.5 rad/s、1 rad/s²；默认缩放 10%。单帧步长保护仍生效。
- 夹爪规划速度/加速度按实测传动比例转换，分别不超过 0.001 m/s、0.002 m/s²。
- 超出当前实机范围的 SRDF 预设姿态自动移除；范围合法仍不代表已经实机验证。
- 未允许夹爪命令时，MoveIt 不注册 gripper_controller。
- 原 `test_robot_moveit_config move_group.launch.py` 使用独立的通用配置。实机请使用上面的统一入口，不再同时启动原入口。

固件已有速度/加速度插补；POSITION_CMD 的 velocity_limit 字段为 0 表示使用固件默认上限，并非保留字段。跟踪误差和实际运动响应仍需低速实机验证。

## 六轴重力力矩观测

`use_gravity_broadcaster` 默认关闭。启用后，独立 ROS 节点读取 `/joint_states`，使用 Pinocchio 计算 joint1～joint6 的静态重力力矩，在 `/gravity_torque_broadcaster/gravity_torque` 发布估算值，单位 N·m。该节点只观察模型结果，观测可在 `allow_enable:=0` 下运行。

```bash
cd /home/yaq/ARM_ROS
source /home/yaq/venvs/pinocchio/activate_ros.bash
source install/setup.bash
python3 -c 'import rclpy, mujoco, pinocchio as pin; print("Pinocchio", pin.__version__, "MuJoCo", mujoco.__version__)'
ros2 launch dm_mc02_hardware bringup.launch.xml allow_enable:=0 use_gravity_broadcaster:=true device:="$ARM_DEVICE"
```

在另一个已加载 ROS 环境的终端读取估算值。

```bash
ros2 topic echo /gravity_torque_broadcaster/gravity_torque
```

消息中的 `position` 和 `effort` 按 `name` 对齐。输入缺轴、无效或超时时，力矩发布为 NaN。实机对照使用已标定的六轴位置、实际底座重力方向和工具负载。默认模型锁定 joint8 在 0.005 m，并按 URDF 的 mimic 关系确定从动关节位置。模型路径、夹爪开度和底座坐标系中的重力向量在配置文件中设置。[gravity_torque.yaml](config/gravity_torque.yaml)

用已生成的 MuJoCo 模型复核同一套 Pinocchio 计算。脚本在同一 Python 环境中需要 Pinocchio 和 MuJoCo。

```bash
python3 src/dm_mc02_hardware/test/check_gravity_model.py \
  src/test_robot/urdf/test_robot.urdf build/test_robot_mujoco/model/test_robot.xml
```

## 六轴重力补偿控制

`use_gravity_controller` 默认关闭。控制器代码和 v3 力矩传输已接入，但配置默认确保前馈为零。joint8 力矩固定为零。实机使能前必须根据电机/减速器规格或标定记录，填写 ROS 端和固件端独立的比例、每轴限幅与变化率参数。

零前馈位置联调时使用协议 v3 固件，保持 `PC_TORQUE_FF_ENABLE=0`，不要启动重力补偿控制器。确认常规位置轨迹、状态反馈、STOP 和故障处理正常后，才能按 [完整操作指南](../../完整操作指南_从串口读取到运行.md) 的第 7.7 节配置并启用重力补偿。

控制器参数位于 `config/ros2_controllers.yaml`，硬件限幅和力矩比例位于 Xacro，固件门控、限幅和变化率位于固件 `APP/arm_torque_ff_config.h`。只有 ROS 控制器、ROS 硬件接口和固件三层都配置了已验证的正限值，前馈才会下发。当前仓库没有实机标定值，不能把默认零值改成猜测值。

通过标定并完成上述配置后，启动形式如下。`allow_enable=1` 仍要求 `mapping_calibrated=1`。

```bash
source /home/yaq/venvs/pinocchio/activate_ros.bash
source /home/yaq/ARM_ROS/install/setup.bash
ros2 launch dm_mc02_hardware bringup.launch.xml \
  allow_enable:=1 use_gravity_controller:=true device:="$ARM_DEVICE"
ros2 run controller_manager spawner arm_controller
```

launch 会启动 `gravity_compensation_controller`。它与位置轨迹控制器同时运行，计算 URDF 静态重力项并通过同一条 v3 `POSITION_CMD` 发送。当前控制器模型默认锁定 joint8 在 0.005 m，工具或工件负载必须反映在 URDF 中。完整惯性和 Coriolis 前馈尚未实现。

## 故障与恢复

通信中断、反馈失效、模式切换、MCU 失能/故障、命令被拒绝都会 STOP 并锁存在插件 FAULT。反馈恢复不会自动重放轨迹。插件保留遥测和控制器切换能力；需要停用全部已激活的命令控制器：

```bash
ros2 control set_controller_state arm_controller inactive
# 若 gripper_controller 也在 active，必须一并设为 inactive。
# 排除故障，确认 PC 模式、反馈和当前姿态正常后：
ros2 control set_controller_state arm_controller active
```

重新激活后允许通过 ENABLE 清除历史通信/反馈故障；当前 CAN 故障或电机使能失败仍阻止使能。ACK 拒绝或 200 ms 握手超时再次锁存，不能无限自动重试。USB 设备断开导致串口失效时，需要重新启动硬件节点。

STATE 超过 100 ms，或某轴反馈年龄加上主机等待时间超过 100 ms，该轴状态变为 NaN，控制停止。STOP 仅撤销 PC 控制；留在 PC 模式时固件执行保持，切换到遥控/无力模式的行为由现有固件决定。

故障位：0x0001 链路超时、0x0002 USB 会话断开、0x0004 RX 溢出、0x0008 反馈丢失、0x0010 CAN 总线、0x0020 电机使能失败。ACK 错误码见 `arm_protocol.hpp`。

## 离线测试与验证边界

不需要 ROS 的测试（要求 Python 3 和支持 C++17 的 g++）：

```bash
python src/dm_mc02_hardware/test/run_standalone.py
# 可选：读取实际固件编解码源文件进行双向互操作检查，不改动固件：
python src/dm_mc02_hardware/test/run_standalone.py --firmware ../RoboMaster_S27-main
```

包含链路状态机、夹爪保持、ACK 批处理、超时/故障恢复、异常命令、映射与实机模型测试。原 GoogleTest 协议测试的字符字面量和索引错误已修正，仍由 colcon 测试运行。

本机已通过只读串口验证协议 v3 固件：10 秒收到约 100 Hz 状态帧，CRC 错误为 0，七路反馈有效。ROS `/joint_states` 实机发布、Keil 构建、实机标定和低速运动联调尚未验证。全工作区 7 个包构建通过。`dm_mc02_hardware` 与 `test_robot_mujoco` 共 14 项测试通过，ROS standalone 31 项、固件 host/regression selftest 和 STM32 ARM GCC 编译链接通过。Pinocchio/MuJoCo 在空载及 0.25 kg、0.50 kg 虚拟负载下各比较 506 个姿态，最大差值小于 `4.9e-6 N·m`。

