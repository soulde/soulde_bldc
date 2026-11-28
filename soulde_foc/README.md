# soulde_foc

可移植的 C99 FOC 静态库，固定面向低侧双分流和 V0 采样。从 `soulde_bldc` 裁剪并迁移了
同步电流采样、Clarke/Park、d/q PI、PMSM 解耦、电压限幅、逆 Park、SVM、转子位置估算、
电机运行状态机和在线参数检测，并用 weak 平台函数隔离硬件操作。

## 作为子目录使用

```cmake
add_subdirectory(path/to/soulde_foc)
target_link_libraries(your_target PRIVATE soulde::foc)
```

外层根 `CMakeLists.txt` 仅包含 `add_subdirectory(soulde_foc)`；库源码列表及编译属性位于
内层 `soulde_foc/CMakeLists.txt`。宿主工程若不需要测试，可设置：

```cmake
set(SOULDE_FOC_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(path/to/soulde_foc)
```

## 模块划分

```text
soulde_foc/soulde_foc/
├── include/soulde_foc/
│   ├── foc.h                 聚合 API
│   ├── types.h               配置、枚举和运行状态
│   ├── current_sample.h      ADC/DMA 电流采样和 ISR
│   ├── detection.h           在线参数检测请求、取消和候选结果
│   ├── transforms.h          Clarke、Park、逆 Park
│   ├── current_control.h     d/q PI、解耦和限幅
│   ├── current_reference.h   MTPA 和弱磁电流参考
│   ├── outer_control.h       速度、位置和开环目标生成
│   ├── output_state.h        输出轴位置、速度和力矩维护
│   ├── rotor_estimation.h    observer、传感器融合和 HFI
│   ├── host_parameters.h     上位机可调参数和配置映射
│   ├── modulation.h          SVM 和 PWM 比较值
│   ├── motor_state.h         顶层运行和启动状态机
│   ├── protection.h          电压、电流保护和故障锁存
│   ├── voltage_reconstruction.h  PWM 电压重建和死区补偿
│   ├── app.h                 应用层命令
│   ├── platform.h            weak 平台硬件接口
│   └── platform_config.h     板级电流采样宏
└── src/
    ├── foc.c
    ├── current_sample.c
    ├── detection.c
    ├── transforms.c
    ├── current_control.c
    ├── current_reference.c
    ├── outer_control.c
    ├── output_state.c
    ├── rotor_estimation.c
    ├── host_parameters.c
    ├── modulation.c
    ├── motor_state.c
    ├── protection.c
    ├── voltage_reconstruction.c
    ├── app.c
    └── platform.c
```

可以只包含聚合头 `soulde_foc/foc.h`，也可以单独包含某个功能模块头。

详细文档：

- [FOC 电流环流程](documentation/CURRENT_CONTROL_FLOW.md)
- [功能 API](documentation/API.md)
- [电机运行状态机](documentation/MOTOR_STATE_MACHINE.md)

## 上位机参数

`host_parameters_t` 集中保存允许由上位机调整和持久化的控制参数。应用前会完整校验，只有全部
字段有效才写入 `foc_config_t`：

```c
foc_config_t config;
host_parameters_t parameters;

foc_default_config(&config);
host_parameters_default(&parameters);

parameters.current_kp = 0.05f;
parameters.current_ki = 30.0f;
parameters.max_current = 40.0f;

if (!apply_host_parameters(&config, &parameters)) {
	/* Reject the host packet. config remains unchanged. */
}
```

ADC offset 属于每次上电得到的运行状态，保存在 `foc.state.current_offsets`；ADC-to-A scale 和
PWM period 属于板级编译配置。它们都不在 `host_parameters_t` 中，也不会被持久化参数覆盖。

`foc_config_t` 在 `foc_init()` 前完成写入和一次性校验，电流 ISR 只读配置，不做逐周期重复
校验。运行中需要临时降低电流时，`set_runtime_current_limit()` 修改的是
`foc.state.current_limit`，不会改写 `foc.config.max_current`，且不能超过配置上限。

`gear_ratio` 定义为“电机轴转速 / 输出轴转速”，必须大于零，默认 1。运行时维护：

```text
foc.state.output_position  输出轴累计位置，rad
foc.state.output_velocity  输出轴速度，rad/s
foc.state.output_torque    输出轴估算电磁力矩，N·m
```

Encoder 机械角有效时按最短圆周增量展开累计位置；没有机械位置反馈时按输出速度积分。输出力矩
由实时 `Id/Iq`、磁链和 `Ld/Lq` 估算，再乘理想减速比；当前不建模齿轮效率、回差或弹性。

持久化时保存和恢复整个 `host_parameters_t`，不要保存 `foc.state`，也不要用运行命令代替配置：

```c
host_parameters_default(&parameters);
load_parameters(&parameters);          /* Application-owned flash/EEPROM code. */
if (!apply_host_parameters(&config, &parameters)) {
	/* Reject damaged or incompatible stored data. */
}

parameters.max_current = new_limit;
if (host_parameters_validate(&parameters)) {
	save_parameters(&parameters);        /* Persist first or report save failure. */
	apply_host_parameters(&config, &parameters); /* Takes effect on next foc_init(). */
}
```

库本身不操作 Flash/EEPROM；`load_parameters()` 和 `save_parameters()` 由应用实现。所有需要保存
的可调项都位于 `host_parameters_t`，`set_current()`、`set_speed()`、
`set_runtime_current_limit()` 等只属于本次运行命令。

CAN 配置同样属于持久化参数。`can.nominal_baud_rate` 用于经典 CAN 和 CAN FD 仲裁域；启用
`can.fd_enabled` 后，`can.data_baud_rate` 配置数据域，`can.bit_rate_switch` 控制 BRS。默认节点
ID 为 1，仲裁域 500 kbit/s；CAN FD 默认关闭，预置数据域为 2 Mbit/s。

## CAN/CAN FD 协议边界

平台负责 CAN/FDCAN 外设初始化、过滤器、收发中断以及取得原始帧。接收路径把原始帧转换为
`can_frame_t`，再调用库内解包函数；库不轮询外设，也没有 `read_can_frame()` 平台接口：

```c
can_frame_t frame;
/* Fill frame from the platform CAN/FDCAN receive callback. */
can_packet_t packet;
if (can_unpack_frame(&frame, config.can.node_id, &packet)) {
	/* Command payload decoding and dispatch are intentionally not implemented. */
}
```

当前协议使用 11 位标准 ID：`[5:0]` 目标节点、`[10:6]` 指令。指令空间为 0～31；普通
节点为 0～62，目标 63 表示广播。经典 CAN 最大载荷 8 字节，CAN FD 最大 64 字节并支持 BRS。
`can_command_t` 已为电机控制、状态、参数、检测和 Boot 指令分配稳定编号；各指令 payload
格式与执行逻辑留待后续实现。

在线检测的 `persist_detected_parameters()` 也由应用实现。它应按 `valid_fields` 把候选结果
合并进自己的 `host_parameters_t` 并保存；weak 默认实现返回 `false`，因此未接入存储时检测
不会被错误标记为成功。

## 平台移植

在平台工程中提供以下同名强符号，以覆盖库内 weak 默认实现：

```c
bool read_current_samples_raw(float raw[2]);
void configure_current_sample_pair(current_pair_t pair);
bool begin_current_offset_calibration(void);
void end_current_offset_calibration(bool success);
void delay_microseconds(uint32_t microseconds);
float read_bus_voltage(void);
float read_electrical_phase(void);
float read_electrical_speed(void);
float read_position(void);
bool read_encoder_index_found(void);
bool read_hall_state(uint8_t *state);
void write_pwm_duty(const uint32_t duty[3], uint32_t period);
void set_pwm_enabled(bool enable);
void notify_fault(fault_code_t fault);
bool write_boot_magic(uint32_t magic);
void system_reset(void);
bool persist_detected_parameters(const detection_result_t *result);
```

`read_position()` 始终返回机械角度，单位 rad。编码器模式由库内部完成电角度换算：

```c
electrical_phase = mechanical_position * motor_pole_pairs;
electrical_phase = encoder_inverted ? -electrical_phase : electrical_phase;
electrical_phase += encoder_electrical_offset;
```

平台不需要另外提供编码器电角度接口。`read_hall_state()` 返回三路 Hall 组成的 `0..7` 状态，
库使用上位机参数中的 `hall_table[8]` 转换为六个电气扇区；0、7 默认无效。

增量编码器需要 index 时设置 `encoder_index_required=true`，并实现
`read_encoder_index_found()`。启动阶段会用配置的搜索电流和电角速度开环旋转，找到 index 后
才进入正常传感器验证；超过 `encoder_index_search_timeout` 会锁存编码器故障。

`ANGLE_SOURCE_EXTERNAL` 使用 `read_electrical_phase()` 和 `read_electrical_speed()`；选择
sensorless、encoder、Hall 或 HFI 后，电角度和电角速度由库内估算链路生成。

DMA 完成中断中调用：

```c
current_sample_isr(&motor_foc, control_period_seconds);
```

`read_current_samples_raw()` 返回 V0 稳定窗口内两个同步 ADC 的 DMA 结果，其中 `raw[0]`
来自 ADC1、`raw[1]` 来自 ADC2。每次 SVM 后，库选择 duty 最大的两相并调用
`configure_current_sample_pair()` 配置下一次采样：

```text
CURRENT_PAIR_AB: ADC1=A, ADC2=B
CURRENT_PAIR_AC: ADC1=A, ADC2=C
CURRENT_PAIR_BC: ADC1=B, ADC2=C
```

下一次 DMA 中断按已记录的 pair 解释样本，再用 `ia + ib + ic = 0` 重构未采样相。由于 B 相
可能来自 ADC1 或 ADC2，运行状态分别保存 `ADC1-A、ADC1-B、ADC2-B、ADC2-C` 四个 offset。
三相共用编译期 `CURRENT_SCALE`。电角度单位为 rad，电角速度单位为 rad/s。

### 上电电流零点校准

`foc_init()` 会在允许启动电流环前完成整个校准流程：

```text
关闭 PWM、写入零 duty
→ begin_current_offset_calibration()
→ 配置 AB，等待稳定并丢弃样本，平均 ADC1-A/ADC2-B
→ 配置 BC，等待稳定并丢弃样本，平均 ADC1-B/ADC2-C
→ 写入 foc.state.current_offsets 的四个 offset
→ end_current_offset_calibration(true)
→ 恢复默认 AB 组合并标记 initialized
```

目标平台必须覆盖所有校准 weak hook。默认 `begin_current_offset_calibration()` 返回 `false`，
因此未完成平台移植时 `foc_init()` 会失败并保持 PWM 关闭。任何采样失败或 NaN/Inf 也会使
初始化失败；失败时不会写入部分 offset。

校准参数可以通过板级宏覆盖：

```cmake
target_compile_definitions(soulde_foc PUBLIC
	CURRENT_OFFSET_CALIBRATION_SAMPLES=1000UL
	CURRENT_OFFSET_DISCARD_SAMPLES=10UL
	CURRENT_OFFSET_SETTLE_US=1000UL
)
```

`begin_current_offset_calibration()` 应确认功率级无输出且电机无电流；
`delay_microseconds()` 用于 ADC channel 切换后的硬件稳定等待。

### 停止状态 offset 慢跟踪

`motor_process()` 在 `MOTOR_DISABLED` 且没有启动、检测或 BOOT 请求时自动执行 offset 慢跟踪。
PWM 保持关闭，状态机先配置 AB，等待 `offset_tracking_interval` 后读取 ADC1-A/ADC2-B，再配置
BC 并在下一周期更新 ADC1-B/ADC2-C。当前配置的 pair 同步写入 `foc.state.current_pair`，因此
慢跟踪期间收到启动请求也不会错误解释第一组 DMA 样本。

每次更新使用：

```c
alpha = min(1, offset_tracking_rate * elapsed_time);
offset += alpha * (raw - offset);
```

两路原始样本都必须为有限值，且与当前 offset 的差都不超过
`offset_tracking_max_error` ADC counts，否则整组拒绝。三个参数都位于 `host_parameters_t`；
`offset_tracking_rate = 0` 可以关闭慢跟踪。offset 仍只保存在运行状态，不进入持久化配置。

板级工程通过 CMake 编译定义提供采样电路参数：

```cmake
target_compile_definitions(soulde_foc PUBLIC
	V_REG=3.3f
	ADC_MAX_VALUE=4095.0f
	CURRENT_SHUNT_RES=0.0005f
	CURRENT_AMP_GAIN=20.0f
	PWM_FREQUENCY=25000UL
	PWM_TIMER_CLOCK=168000000UL
	PWM_DEADTIME_NS=500.0f
)
```

库按照与 `soulde_bldc` 相同的公式计算：

```c
#define CURRENT_SCALE \
		((V_REG / ADC_MAX_VALUE) / \
		(CURRENT_SHUNT_RES * CURRENT_AMP_GAIN))
```

这些宏必须为正值。未提供时，`platform_config.h` 中的默认值只用于 host 编译和测试，实际
移植时必须按硬件覆盖。

PWM 使用与 `soulde_bldc` 相同的中心对齐定时器 period 语义：

```c
#define PWM_PERIOD_TICKS (PWM_TIMER_CLOCK / PWM_FREQUENCY)
```

默认 `PWM_FREQUENCY` 为 25 kHz，`PWM_TIMER_CLOCK` 为 168 MHz，因此 period 为 6720 ticks。
平台需要把定时器配置成中心对齐模式，并在 `write_pwm_duty()` 中将三相比较值写入 CCR。

### 电压重建边界

本库不采集三相端电压，也没有 `read_phase_voltages()` 硬件接口。运行时只使用母线电压和
PWM 调制量重建电机坐标系电压：

```c
v_alpha = mod_alpha_actual * (2.0f / 3.0f) * v_bus;
v_beta  = mod_beta_actual  * (2.0f / 3.0f) * v_bus;
```

`mod_alpha_actual/mod_beta_actual` 按三相电流方向和 `PWM_DEADTIME_NS` 修正死区造成的电压
误差。默认死区为 500 ns，板级工程必须将该宏改成实际定时器死区。

VESC 的 `HW_HAS_PHASE_FILTERS` 指三相分压、RC 滤波和 ADC 采集组成的硬件相滤波器。当前硬件
没有三相电压采样，因此该功能明确不实现；不能把这里的 PWM 电压重建称为 VESC 硬件相滤波。

## 保护与故障恢复

电流采样 ISR 每周期检查母线电压和重构后的三相电流：

- `min_bus_voltage`：母线欠压阈值，默认 8 V；
- `max_bus_voltage`：母线过压阈值，默认 57 V；
- `absolute_max_motor_current`：任一相的绝对过流阈值，默认 130 A。

触发保护后故障锁存，立即写零 duty、关闭 PWM 并调用 weak `notify_fault()`。应用层在故障
锁存期间拒绝启动。确认功率级处于停止状态且母线电压恢复到有效范围后，调用
`clear_fault()` 显式清除故障。

本库不测量母线输入电流，因此不实现母线电流过流保护；`absolute_max_motor_current` 只保护
由低侧采样得到的电机相电流。阈值属于 `host_parameters_t` 中可由上位机调整的参数。

## 控制模式

库不提供 duty 控制。应用层提供以下控制入口：

```c
set_current(&motor_foc, current_a);
set_brake_current(&motor_foc, current_a);
set_speed(&motor_foc, electrical_rad_per_second);
set_position(&motor_foc, mechanical_position_rad);
set_mit_control(&motor_foc, mechanical_position_rad,
		mechanical_velocity_rad_per_second, feedforward_torque_nm);
set_handbrake_current(&motor_foc, current_a);
set_openloop_current(&motor_foc, current_a, electrical_rad_per_second);
set_openloop_phase(&motor_foc, current_a, electrical_phase_rad);
```

- 速度模式使用电角速度 PI 生成力矩；external 模式反馈来自 `read_electrical_speed()`，其他
  角度源使用库内 PLL/估算速度；
- 位置模式使用最短圆周误差的机械位置 PID 生成力矩，反馈来自 weak
  `read_position()`；
- MIT 模式使用机械位置和机械速度误差的 `Kp/Kd` 加前馈转矩，适合高频刷新阻抗控制目标；
- 手刹模式强制电角度为 0，以电流环和 SVM 产生固定定子电流矢量，不是三相下管常开；
- 旋转开环模式按指定电角速度积分电角度；固定相位开环模式直接使用指定电角度；
- 手刹和开环模式不使用电机模型解耦，其他闭环模式保持配置的解耦策略。

速度、位置和 MIT 外环统一输出机械力矩，再按
`Kt = 1.5 * motor_pole_pairs * motor_flux_linkage` 换算为 `Iq`。因此 `speed_kp/ki`、位置
`kp/ki/kd`、MIT `kp/kd` 和两个积分上限均使用力矩相关单位，不是安培增益。参数全部位于
`host_parameters_t`。默认值只是可编译、可测试的起点，必须
根据电机、负载、传感器周期和电流环带宽重新整定。`release_motor()` 会退出外环并把电流目标
置零但保持功率级运行；`stop_motor()` 发出停止请求，由周期调用的 `motor_process()` 将目标
电流斜坡降零，确认实际电流低于阈值并等待 `current_off_delay` 后关闭 PWM。

应用层建议以 1 kHz 固定周期运行状态机：

```c
motor_process(&motor_foc, 0.001f);
```

当前已接入 `UNINITIALIZED`、`CALIBRATING_OFFSETS`、`DISABLED`、`STARTING`、`ENABLED`、
`STOPPING`、`DETECTING`、`BOOT` 和 `FAULT_LATCHED` 顶层路径。BOOT 和在线检测都只允许从
`DISABLED` 请求；平台必须实现 `write_boot_magic()` 和正常不返回的 `system_reset()`。

encoder/Hall 在 `STARTING` 中先执行零转矩检查。encoder 的机械角必须连续返回有限值；Hall
状态必须能由 `hall_table` 映射，并连续稳定 `sensor_start_samples` 次。检查时间超过
`sensor_start_timeout` 会分别锁存 `FAULT_ENCODER_INVALID` 或 `FAULT_HALL_INVALID`。这两个参数
位于 `host_parameters_t`，默认分别为 5 次和 100 ms。

普通 sensorless 启动执行固定电角度 d 轴对齐、开环电角速度斜坡、observer 连续有效性检查和
最短圆周角度混合。observer 检查同时要求磁链幅值达到配置比例，并且与开环角度误差不超过
阈值；任一条件中断都会重新累计有效时间。整个过程超过 `sensorless_start_timeout` 会锁存
`FAULT_SENSORLESS_START`。启动电流仍受运行时对称电流上限约束。

## 构建

```sh
cmake -S . -B build
cmake --build build
./build/soulde_foc/tests/foc_tests
```

外层根文件按嵌入式子目录用途严格只包含 `add_subdirectory(soulde_foc)`，因此直接把外层当作
顶级工程配置时 CMake 会提示缺少顶层 `project()`，并且顶层 `ctest` 不会发现测试；库编译和
测试程序本身不受影响。常规用法是把整个外层目录复制进已有 CMake 工程。

### MTPA 和弱磁

`MTPA` 根据 `motor_ld`、`motor_lq`、`motor_flux_linkage` 和当前 `Iq` 目标计算负
`Id`。无凸极参数 `Lq == Ld` 时自动得到零 `MTPA Id`。

弱磁与 `soulde_bldc` 一样，根据滤波后的占空比从
`field_weakening_duty_start * max_duty` 到 `max_duty` 线性映射负 `Id`，并支持进入/退出斜坡、
`Iq` 跟踪误差回退和 q 轴补偿。MTPA 支持使用目标 `Iq` 或实测滤波 `Iq`，加入负 `Id` 后保持
原电流指令的矢量幅值。

两项功能默认关闭。MTPA 模式，以及弱磁最大电流、起始占空比、斜坡时间、q 轴补偿和回退系数
都在 `host_parameters_t` 中配置，并通过 `apply_host_parameters()` 在下次 `foc_init()` 生效。
启动、检测、手刹和开环流程不受影响。

## 当前范围

已实现电流、制动、速度、位置、MIT、手刹、旋转开环和固定相位开环模式，以及全部 7 种 VESC
observer 核心算法、PLL、encoder/Hall 与 observer 融合和低侧 V0 采样适用的 HFI V3/V5。

HFI 支持 8/16/32 方向响应扫描、一/二次谐波角度估算、六矢量、d 轴单脉冲和双脉冲极性
判定，以及 V3 的 ±45° 注入和 V5 的 d 轴注入。启动扫描完成前
会禁止 `Iq` 输出，低速使用 HFI，持续超过 `hfi_exit_speed` 后切换 observer；
`hfi_max_electrical_speed` 是注入的硬上限。它只适合
具有足够凸极性的电机，需要正确的 `Ld/Lq`、电阻、磁链、死区和电流 offset，并且必须在真实
硬件上调参验证；host 编译通过不代表 HFI 已在具体电机上验证。

HFI 启动现已拆分为 `PRECHECK → SETTLE → SCAN → RESOLVE_POLARITY → VALIDATE → TRACK`。
预检查验证凸极量、母线电压和注入调制余量；稳定阶段禁止注入并等待实际电流下降；扫描和极性
计算仍在快速 ISR 内完成，慢状态机只消费 `hfi_ready` 和响应结果。响应二次谐波必须连续超过
`hfi_response_min`，否则禁止恢复用户 `Iq`。稳定超时、启动总超时和无响应分别锁存明确故障。

进入 `TRACK` 后使用 `hfi_exit_speed/hfi_exit_time` 判断切向 observer，使用更低的
`hfi_enter_speed/hfi_enter_time` 判断切回 HFI。两条速度阈值形成迟滞区，切换均经过
`hfi_blend_time` 最短圆周角度混合。切向 observer 时若磁链失效会取消切换；纯 observer 状态
关闭 HFI 注入，切回 HFI 的 blend 阶段重新开启注入。

### 与 soulde_bldc 的一致性边界

当前已经逐项对齐：

- ADC offset 后乘 `CURRENT_SCALE` 的相电流换算；
- 低侧双分流的第三相重构和两相平衡 Clarke 变换；
- Park、d/q PI、交叉耦合和反电动势前馈；
- d 轴优先的电压矢量限幅和积分器夹紧；
- 电压归一化和逆 Park；
- VESC 六扇区 SVM 时序及 `max_mod` 上限；
- 默认 `Kp=0.03`、`Ki=50`、`max_duty=0.95`、`vd_max_fraction=0.98`；
- `PWM_PERIOD_TICKS = PWM_TIMER_CLOCK / PWM_FREQUENCY` 的中心对齐 timer 语义。
- 按滤波相电流方向进行死区误差补偿，并由 PWM 调制量和母线电压重建
  `v_alpha/v_beta`。
- 七种磁链 observer 分支、凸极电感修正和角度 PLL 的核心公式；
- MTPA 目标/实测 `Iq` 模式，以及占空比映射弱磁、斜坡、回退和 q 轴补偿；
- encoder/Hall 低速角度与 observer 高速角度的平滑融合；
- 仅 V0、低侧采样条件下跨 PWM 周期执行的 HFI 注入时序。

以下功能根据当前硬件和库的范围，**明确不迁移**：

- duty 控制模式；
- 母线输入电流采样、母线电流计算以及母线过流保护；
- 电机正、负 `Iq` 独立限流；库只使用对称的 `±max_current` 相电流限制；
- 三相端电压 ADC 采集和 VESC `HW_HAS_PHASE_FILTERS` 硬件相滤波器；
- 高侧/相分流电流采样模式、V7 采样窗口以及相关模式选择；
- 依赖相分流或同周期 V0/V7 双采样的 HFI V2/V4；
- BLDC 六步换相和有刷 DC 电机控制。

这些项目不是“等待实现”，库中不会为它们保留配置字段或 weak 硬件接口。除非以后明确改变
硬件范围，否则不能假定这些能力存在。当前母线保护仅指母线电压过压/欠压，电流保护仅指
低侧采样得到的电机相电流。

### Encoder/Hall 运行诊断和 observer 接管

传感器正常时，库持续检查 observer 磁链幅值以及 observer 与传感器的相位误差。连续通过
`sensor_observer_validation_time` 后才设置 `sensor_observer_ready`。Encoder 机械角无效或运行期
index 丢失、Hall 无效/边沿超时/非法跳变时，只有已验证的 observer 才能接管；否则锁存对应
传感器故障。`sensor_observer_active` 可供应用诊断当前是否已经接管。

Hall 只接受六扇区中的相邻 `+1/-1` 跳变，按带符号的边沿周期估算速度并在扇区内插值。低于
`hall_interpolation_speed` 时直接使用扇区中心，避免换向时卡在错误的 60° 插值；非法跳变达到
`hall_invalid_transition_limit`，或运动状态下超过 `hall_transition_timeout` 没有边沿，会进入上述
接管/故障流程。

以下诊断在当前硬件范围内**明确不实现**：

- 相线断线、MOS 异常等更完整的诊断功能。

双分流的第三相由另外两相重构，三相电流和恒为零；同时库没有相电压 ADC 或门驱故障寄存器
接口，因此不能可靠区分相线断开和具体 MOS 异常。不要把现有相过流保护解释为这些诊断。

### 在线电阻、电感、磁链和传感器检测

在线检测只能从 `MOTOR_DISABLED` 请求，各字段可以单独或组合检测：

```c
request_parameter_detection(&motor_foc, DETECT_PARAMETER_RESISTANCE);
request_parameter_detection(&motor_foc,
		DETECT_PARAMETER_RESISTANCE |
		DETECT_PARAMETER_INDUCTANCE |
		DETECT_PARAMETER_FLUX_LINKAGE |
		DETECT_PARAMETER_HALL_TABLE |
		DETECT_PARAMETER_ENCODER);
cancel_parameter_detection(&motor_foc);
const detection_result_t *result =
		get_parameter_detection_result(&motor_foc);
```

电阻流程为 `PRECHECK → RESISTANCE_SETTLE → RESISTANCE_MEASURE`，电感流程为
`INDUCTANCE(d/q) → SALIENCY`，之后统一进入 `VALIDATE → PERSIST → COMPLETE`。
检测使用固定电角度 d 轴电流并对 `abs(Vd/Id)` 多次平均。结果先写入独立候选结构，不修改只读
运行配置。平台 `persist_detected_parameters()` 返回成功后才设置 `result->success`；应用应把
候选字段写回自己的 `host_parameters_t` 存储，并在下次 `foc_init()` 时生效。取消会立即清零
目标并关闭 PWM。

`Ld/Lq` 在锁定电角度下分别施加多周期上升/下降电流阶跃，按
`L = abs((Vaxis - R·Iaxis) / (dIaxis/dt))` 计算并过滤无效样本。若同一次请求包含电阻检测，
电感步骤使用刚得到的候选电阻；否则使用当前配置电阻。`Ld/Lq` 分别保留，因此其差值可直接
用于凸极性和 HFI 适用性判断。请求包含未知字段时会明确返回失败，而不是忽略字段或产生
虚假的完整结果。

磁链步骤以受限 `Iq` 开环升到配置电角速度，等待稳定后按
`lambda = abs((Vq - R·Iq) / omega_e - Ld·Id)` 多次平均。电角速度低于最小检测速度、结果非
有限值或超过磁链上限的样本会被丢弃。电阻和 `Ld` 同样优先使用本轮候选结果。磁链检测会让
电机实际旋转，平台应用必须在请求前确认机械系统允许转动。

Hall table 检测同样使用正向开环旋转，对原始 Hall 状态 `1..6` 分别累计电角度的正弦/余弦
圆周均值，再量化为六个电气扇区。每个状态必须达到最小样本数，并且最终六个扇区必须互不
重复；0 和 7 始终写为无效 `-1`。采样覆盖不足会继续运行到 `detection_hall_timeout`，而不是
保存残缺表。

Encoder 检测先固定电角度并施加 d 轴电流完成转子对齐，再正向旋转指定电气圈数。机械角按
最短圆周差展开，通过 `electrical_travel / abs(mechanical_travel)` 得到极对数，通过机械角
变化符号得到 `encoder_inverted`，最后由命令电角度和修正后的机械角计算
`encoder_electrical_offset`。机械运动不足、角度无效或极对数超限都会使检测失败。

本项目的裁剪来源为 GPL-3.0 的 VESC firmware，因此本仓库同样采用 GPL-3.0-or-later。
