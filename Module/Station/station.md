# Station 三自由度机械臂模组

## 电机

三个关节统一使用 LK `MG8016E-i6`（驱动参数沿用 `LK_MG8016_I6`）：

- 减速比：6
- 额定电压：48 V
- 额定扭矩：12 N*m
- 峰值扭矩：37 N*m
- 扭矩常数：0.24 N*m/A

`module_init.c` 当前默认三个节点 ID 为 1、2、3，且都挂在 CAN1。实机
接线确定后在该文件中修改 `STATION_DEFAULT_CAN_INDEX` 和
`STATION_MOTOR_ID_J0..J2`。

## 已实现

- 三个 LK 电机初始化及 CAN 反馈绑定
- 电机反馈到关节角的观测
- 基于改进 DH 的正运动学和末端到 TCP 的齐次变换
- 复用 `ArmDynamics` 的三关节重力回归补偿
- 关节空间 PD 位置控制，PD 与重力前馈合成后做总力矩限幅
- 使能时目标对齐、反馈失效时停止闭环力矩输出

## 遥控器状态

`StationTask` 每 2 ms 同步一次 DT7：

- 左 `UP` + 右 `UP`：保护，电机失能，零力矩。
- 左 `UP` + 右 `MID`：仅重力补偿，PD 输出强制为 0。
- 左 `UP` + 右 `DOWN`：重力补偿 + PD 位置闭环。
- 其他组合、遥控器离线或没有有效帧：保护。

进入重力模式或 PD 模式时，目标角会对齐当前实测角，避免切换瞬间跳变。

## 重力开关

- 编译期总开关：`STATION_GRAVITY_OUTPUT`
- 运行期开关：`Station_SetGravityEnabled`
- 查询状态：`Station_GravityEnabled`

即使运行期开关打开，保护态也不会输出重力力矩。

## LK 单位与减速比

- `STATION` 的关节角和关节速度为输出轴单位；0xA1 力矩比例值按厂家扭矩
  常数解释，手册未明确标注输出轴/电机轴。
- LK 状态回包的 `speed` 是电机轴速度，驱动层除以减速比后写入
  `Feedback_t.omega_rads`。
- LK 状态回包的编码器角是多圈电机轴角，Station 在观测层除以减速比后进入
  正运动学和 PD。
- 手册没有定义 `0xA1 iqControl` 属于输出轴还是电机轴力矩，因此力矩命令和
  反馈暂按厂家扭矩常数直接换算，不自动加入减速比。
- 速度模式命令先把输出轴速度乘以减速比，再按 `0.01 dps/LSB` 下发。
- 多圈位置命令沿用“电机轴角度”语义；其最大速度限制也先由输出轴速度乘以
  减速比。

## 待定参数

`STATION_PD_GAIN_J0..J2` 与 `ArmJointGain_t` 一样包含七项：
`kp, ki, kd, d_alpha, sum_error_max, output_max, total_output_max`。
纯 PD 使用时把 `ki` 和 `sum_error_max` 都设为 0。

- `STATION_DH_J0..J2`：当前全零，且 `kinematics_configured = 0`
- `STATION_END_TO_TCP`：当前单位阵，且 `tcp_configured = 0`
- `STATION_PD_GAIN_J0..J2`：当前 `kp = kd = 0`
- `stationGravityPi/Beta`：当前全零，且重力补偿 `enable = 0`
- 电机零点、方向、关节限位：当前为占位值 0、+1、`[-180, 180] deg`

初始化本身不会发送运行或力矩命令。参数填充并完成实机零点、方向和限位
确认后，再调用 `Station_Enable`。
