# Pitch 代码核对与保护修改清单

## 核对范围

工程为 `robomaster_heavy_robot`，Keil 目标为 `gimbal`。核对时的提交为 `8c14c74`，工作区已有源码改动。本文引用的是核对时磁盘上的源码行号。内容覆盖普通遥控给定、反馈读取、单位问题和安全输出保护。视觉部分记录接收字段的现状。验证范围为源码静态检查。[Keil 工程文件](MDK-ARM/gimbal.uvprojx#L1140)

## 当前数据流

- **普通遥控给定。** `GIMBAL_GYRO` 分支调用 `Gimbal_Screw_Speed_Control()`，从 `rc.ch[1]` 取摇杆量。当前死区为 `±80`，越过死区后按符号选择固定的 `±3000 RPM`。给定存入 `relative_omega_set`，`Gimbal_Pitch_Ramp()` 对它进行斜坡处理。传到速度环的 `pitch_target` 仍是减速箱前的电机转子 RPM。[给定赋值](balance_application/all_task/gimbal_task.c#L903) · [速度环调用处](balance_application/all_task/gimbal_task.c#L1085) · [摇杆映射](balance_application/all_task/gimbal_task.c#L1304)
- **旧角度增量路径。** `Gimbal_Relative_Angle_Control()` 在编码器模式生成每拍角度增量，调用方将 `add_pitch_angle` 累加到 `relative_angle_set`。[角度增量调用处](balance_application/all_task/gimbal_task.c#L882)
- **姿态和转速反馈。** `Gimbal_Feedback_Updata()` 每拍从惯性测量单元（Inertial Measurement Unit，IMU）的姿态和陀螺仪数组读取俯仰角与角速度。丝杆速度环使用电机反馈缓存中的 `speed_rpm`，并依当前角度估算云台角速度。电机转子的角速度、丝杆换算出的云台角速度和 IMU 测得的云台角速度要分别标注物理对象和参考系。[姿态读取](balance_application/all_task/gimbal_task.c#L537) · [电机反馈换算](balance_application/all_task/gimbal_task.c#L804)
- **最终电流。** 主循环先执行 `Gimbal_Control_Cacl()`，然后执行 `Gimbal_ApplyPitchTravelLimit()`，最后将 `give_current` 转成整数传给 `CAN_motor_send_data_pitch()`。检查最终输出时以发包函数收到的值为准。[计算、限位和发送](balance_application/all_task/gimbal_task.c#L171)
- **视觉接收。** `PC_Apply_Cmd_Frame()` 保存 `pc_pitch_vel` 与 `pc_pitch_acc`。当前应用源码中的引用为字段声明和接收赋值。排查通信时应分别记录报文是否到达、目标是否有效、数据是否更新。[接收赋值](USB_DEVICE/App/usbd_cdc_if.c#L458) · [字段声明](balance_application/all_task/usb_task.h#L43)

## 已确认的两处问题

### 1. 速度环入口的目标单位错配

调用方传入转子 RPM，当前 `PITCH_SPEED_TARGET_UNIT_RPM` 为 `0`，生效分支执行 `set_rad_s = set_rpm`。例如，在标称 `1 ms` 周期、斜坡状态为零时，拨出死区的第一拍给到速度环的是 `60 RPM` 或 `−60 RPM`，环内却按对应的 `rad/s` 数值计算。核对这类问题要从给定的赋值开始跟踪到每个消费者，尤其是变量名里带 `omega` 的字段。验收条件为进入误差计算的目标和反馈具有同一物理对象、单位和正方向。[斜坡计算](balance_application/all_task/gimbal_task.c#L680) · [单位开关](balance_application/all_task/gimbal_task.c#L724) · [生效分支](balance_application/all_task/gimbal_task.c#L817)

### 2. 速度环反馈停在首次有效采样

`speed` 每拍重新计算。`pitch_speed_filt` 在换算由无效恢复为有效时用当前采样初始化，逐拍更新它的代码目前被注释。只要换算持续有效，PID 就会持续使用初始化时的值。`get_pitch_speed_filt()` 调试通道读取的也是这份状态。验收时应使用至少两帧不同的有效转速，检查误差计算所读的反馈是否随新样本更新。[首次取样和后续读取](balance_application/all_task/gimbal_task.c#L810) · [调试通道](balance_application/all_task/debug_task.c#L34)

## 可独立实施的安全保护修改

### 1. 为 Pitch 电机反馈记录首次有效状态和更新时间

- **涉及文件。** `balance_application/can/can_user.c` 的 Pitch 电机反馈分支与现有反馈访问接口。需要对外读取状态时，在 `can_user.h` 声明接口。
- **依据。** 当前接收分支将转速等字段写入 `motor_gimbal[3]`，云台任务通过指针读取这份缓存。配置文件已声明 `pitch_axis_feedback_timeout_millisecond`，本次从应用源码检索到的是该变量的声明。
- **修改点。** 在成功收取并确认 Pitch 反馈有效后更新缓存的新鲜度。由使用方判断尚无首帧或最近一次有效反馈超时。其他电机的报文到达时，Pitch 的更新时间保持原值。按同一时基计算时间差，并覆盖计数器回绕的情况。
- **验收。** 分别覆盖上电无反馈、转速为零且报文正常更新、以及报文停止但缓存中的转速仍为合理值。前两种零值情形需要由反馈到达状态区分。[Pitch 接收分支](balance_application/can/can_user.c#L97) · [缓存访问](balance_application/can/can_user.c#L302) · [超时配置](balance_application/all_task/gimbal_configuration.h#L94)

### 2. 单独判断姿态样本是否停更

- **涉及文件。** `balance_application/all_task/ins_task.c` 的姿态发布处、对应头文件和 `gimbal_task.c` 的反馈读取处。
- **依据。** 姿态任务等待采样通知，完成角度解算后更新数组。云台任务可以在后续多个周期读到上一份数组。当前行程保护检查角度和角速度的数值范围。
- **修改点。** 从姿态任务记录真正完成一次发布的时间或序号。云台任务读取样本及其有效状态，对数值有效性和新鲜度进行判断。姿态更新时间在读取方反复读取同一份样本时保持原值。
- **验收。** 正常静止时即使姿态值几乎不变，只要发布持续发生就视为新鲜。停止姿态发布且旧数值仍在正常范围内时，应判定反馈过期。[姿态任务等待通知](balance_application/all_task/ins_task.c#L188) · [角度解算](balance_application/all_task/ins_task.c#L238) · [现有行程数值检查](balance_application/all_task/gimbal_task.c#L1357)

### 3. 让失能和反馈异常优先决定最终发送值

- **涉及文件。** `balance_application/all_task/gimbal_task.c` 主循环的 Pitch 发送点、无力模式处理和行程保护。
- **依据。** 控制计算在无力分支将 Pitch 电流置零。此后执行的行程保护包含制动电流分支，并可再次写入 `give_current`。
- **修改点。** 在最终发送前集中判断 Pitch 是否允许出力。无力、尚无有效反馈、反馈超时或必需反馈数值异常时，最终电流指令为零。把判断放在所有仍可能改写电流的逻辑之后。故障解除后的重新使能行为需要明确验收条件。
- **验收。** 同时触发无力和行程边界制动条件，检查 `CAN_motor_send_data_pitch()` 的参数为零。再分别用电机反馈停更、姿态停更和姿态异常复核，避免只观察 PID 的中间输出。[无力分支](balance_application/all_task/gimbal_task.c#L1028) · [行程制动写入](balance_application/all_task/gimbal_task.c#L1441) · [最终发送点](balance_application/all_task/gimbal_task.c#L192)

### 4. 按同一坐标核对软件限位和机械行程

- **涉及文件。** `balance_application/all_task/gimbal_task.h` 的行程参数和 `gimbal_task.c` 的行程检查。
- **当前值。** 源码的俯仰软件范围为 `−0.2～0.7 rad`，当前行程检查读取 IMU 俯仰角。讨论中提出的 `±π/4` 是相对底盘角的预期范围，实际机械端点和零位需要核实。
- **验收。** 记录角度的零位、正方向和参考系。核对底盘姿态变化时软件判定与机构实际位置的关系。把行程边缘、反馈失效和无力同时出现纳入测试。[当前限位宏](balance_application/all_task/gimbal_task.h#L106) · [行程检查的角度来源](balance_application/all_task/gimbal_task.c#L1357)

## 离线验证记录

优先复现目标 RPM 被当作 `rad/s` 的情形，以及速度反馈第一次有效后停更的情形。安全保护改动的验收以**最终发送给 Pitch 电调的指令**为准。测试至少覆盖首帧缺失、反馈正常刷新、反馈停更、姿态数值异常和无力与行程制动同时出现。实机机械行程、装机方向和故障恢复行为需要另行验证。

发送验收还应区分软件交给发送函数的值、报文成功入队和总线上观察到的电流字段。当前发送函数调用 HAL 提交报文，并未读取入队返回值。主循环中两个 Yaw 恢复提前分支直接发送 Pitch 零值，也应纳入覆盖。[提前发送零值](balance_application/all_task/gimbal_task.c#L132) · [发送入队调用](balance_application/can/can_user.c#L284)
