# 功能 API

公共聚合头为 `soulde_foc/foc.h`。以下声明只描述功能；硬件接口由平台提供强符号覆盖 weak
默认实现。

## 初始化与参数

```c
void foc_default_config(foc_config_t *config);
bool foc_init(foc_t *foc, const foc_config_t *config);
void foc_reset(foc_t *foc);
void host_parameters_default(host_parameters_t *parameters);
bool host_parameters_validate(const host_parameters_t *parameters);
bool apply_host_parameters(foc_config_t *config,
		const host_parameters_t *parameters);
```

- `host_parameters_t`：上位机可调和持久化的全部参数。
- `foc_config_t`：初始化后只读的运行配置。
- 电流 offset：本次上电运行状态，不持久化。
- `gear_ratio`：电机轴转速除以输出轴转速，默认 1。

## 应用控制

```c
void set_current(foc_t *foc, float current);
void set_brake_current(foc_t *foc, float current);
void set_speed(foc_t *foc, float electrical_speed);
void set_position(foc_t *foc, float position);
void set_mit_control(foc_t *foc, float position, float velocity,
		float feedforward_torque);
void set_handbrake_current(foc_t *foc, float current);
void set_openloop_current(foc_t *foc, float current, float electrical_speed);
void set_openloop_phase(foc_t *foc, float current, float electrical_phase);
void release_motor(foc_t *foc);
void stop_motor(foc_t *foc);
void set_runtime_current_limit(foc_t *foc, float max_current);
```

电流单位 A，角度单位 rad，速度模式使用电角速度 rad/s。MIT 的位置、速度、前馈分别使用
机械 rad、机械 rad/s 和 N·m。速度、位置和 MIT 外环统一输出机械力矩，再由磁链和极对数换算
为 `Iq`。运行时电流上限不能超过配置上限。手刹是固定
定子电流矢量，不是三个下 MOS 常开。库不提供 duty 控制。

## 周期入口与状态

```c
void current_sample_isr(foc_t *foc, float dt);
void motor_process(foc_t *foc, float dt);
bool enable_motor(foc_t *foc);
void disable_motor(foc_t *foc);
motor_state_t get_motor_state(const foc_t *foc);
bool request_bootloader(foc_t *foc, uint32_t magic);
fault_code_t get_fault(const foc_t *foc);
bool clear_fault(foc_t *foc);
```

`current_sample_isr()` 由 V0 ADC/DMA 完成中断调用；`motor_process()` 由固定周期慢任务调用。

输出轴状态直接从 `foc.state` 读取：`output_position` 为累计 rad，`output_velocity` 为 rad/s，
`output_torque` 为基于实时 d/q 电流估算的 N·m。减速器按理想刚性、无损模型处理。

## CAN/CAN FD 解包

```c
bool can_baud_rate_valid(can_baud_rate_t baud_rate, bool data_phase);
bool can_config_valid(const can_config_t *config);
bool can_unpack_frame(const can_frame_t *frame, uint8_t local_node_id,
		can_packet_t *packet);
```

平台 CAN/FDCAN 驱动负责获取帧并填充 `can_frame_t`。库只接受 11 位标准帧，解析目标节点、
`can_command_t` 和最多 64 字节的载荷视图。当前不解码各指令 payload，也不执行控制命令。
ID 布局为 `destination[5:0] | command[10:6]`，节点 63 为广播。

## 在线检测

```c
bool request_parameter_detection(foc_t *foc, uint32_t fields);
void cancel_parameter_detection(foc_t *foc);
const detection_result_t *get_parameter_detection_result(const foc_t *foc);
```

检测只能从 `MOTOR_DISABLED` 请求。可能驱动电机旋转，应用必须自行确认机械系统安全。

## 平台必须按需覆盖的 weak 接口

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

电流采样、PWM、校准接口是基本移植必需项。角度接口按所选角度源实现；增量编码器要求 index
时实现 `read_encoder_index_found()`；BOOT 和参数持久化接口只在使用对应功能时实现。

## 模块级函数

以下函数通常由库内部流程调用，公开声明主要用于测试和定制集成：

```c
bool convert_current_samples(const current_offsets_t *offsets,
		current_pair_t pair, const float raw[2], float current[3]);
current_pair_t select_current_pair(const uint32_t duty[3]);
void track_current_offsets(foc_t *foc, float dt);
bool update_rotor_estimation(foc_t *foc, float dt);
void update_current_reference(foc_t *foc, float dt);
void update_output_state(foc_t *foc, float dt);
void limit_current_targets(foc_t *foc);
void control_current(foc_t *foc, float dt);
void reconstruct_phase_voltage(foc_t *foc, float dt);
void space_vector_modulation(float alpha, float beta, float max_mod,
		uint32_t period, uint32_t duty[3], uint8_t *sector_out);
```

不要在应用线程重复调用高速模块函数；正常入口是 `current_sample_isr()`。
