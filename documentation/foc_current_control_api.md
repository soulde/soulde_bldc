# FOC 电流环函数声明与 API 文档

本文只收录 FOC 电流闭环流程直接涉及的函数。接口分为公共命令/观测 API、数学辅助 API，
以及仅在 `motor/mcpwm_foc.c` 内部可见的静态函数。

## 1. 上层统一命令 API（`motor/mc_interface.h`）

```c
void mc_interface_set_duty(float dutyCycle);
void mc_interface_set_duty_noramp(float dutyCycle);
void mc_interface_set_pid_speed(float rpm);
void mc_interface_set_pid_pos(float pos);
void mc_interface_set_current(float current);
void mc_interface_set_brake_current(float current);
void mc_interface_set_current_rel(float val);
```

这些是应用和通信层应优先调用的入口。它们处理输入占用检查、方向 `DIR_MULT`、唤醒/关机逻辑
及事件记录，再按电机类型转发给 FOC 或 BLDC 实现。

| 函数 | 参数语义 | 对 FOC 的结果 |
|---|---|---|
| `mc_interface_set_duty` | `dutyCycle`：有符号占空比 | 设置 duty 模式，内部仍受电流环限制 |
| `mc_interface_set_pid_speed` | `rpm`：电气 RPM | 速度外环生成 q 轴电流目标 |
| `mc_interface_set_pid_pos` | `pos`：机械/接口定义的角度，单位度 | 位置外环衔接速度/电流环 |
| `mc_interface_set_current` | `current`：有符号电机电流，A | 正负号决定转矩方向 |
| `mc_interface_set_brake_current` | `current`：制动电流，A | FOC 根据转速自动选择反向 q 电流 |
| `mc_interface_set_current_rel` | `val`：`[-1, 1]` | 按当前正负电流限制换算为 A |

## 2. FOC 命令 API（`motor/mcpwm_foc.h`）

### 初始化和配置

```c
void mcpwm_foc_init(mc_configuration *conf_m1, mc_configuration *conf_m2);
void mcpwm_foc_deinit(void);
bool mcpwm_foc_init_done(void);
void mcpwm_foc_set_configuration(mc_configuration *configuration);
```

#### `mcpwm_foc_init`

初始化电机状态、ADC/DMA/PWM、零偏校准和辅助线程。`conf_m2` 仅在双电机硬件使用。
调用后可用 `mcpwm_foc_init_done()` 判断初始化完成。该函数涉及硬件资源，不应重复并发调用。

#### `mcpwm_foc_set_configuration`

替换当前电机配置并重新执行 `foc_precalc_values()`。若 PWM 频率或 HFI 样本数发生变化，函数会
停止电机并重配相关硬件；调用方不能假定电机保持运行。

### 运行命令

```c
void mcpwm_foc_set_duty(float dutyCycle);
void mcpwm_foc_set_duty_noramp(float dutyCycle);
void mcpwm_foc_set_pid_speed(float rpm);
void mcpwm_foc_set_pid_pos(float pos);
void mcpwm_foc_set_current(float current);
void mcpwm_foc_release_motor(void);
void mcpwm_foc_set_brake_current(float current);
void mcpwm_foc_set_handbrake(float current);
void mcpwm_foc_set_openloop_current(float current, float rpm);
void mcpwm_foc_set_openloop_phase(float current, float phase);
void mcpwm_foc_set_openloop_duty(float dutyCycle, float rpm);
void mcpwm_foc_set_openloop_duty_phase(float dutyCycle, float phase);
void mcpwm_foc_set_fw_override(float current);
void mcpwm_foc_set_current_off_delay(float delay_sec);
void mcpwm_foc_stop_pwm(bool is_second_motor);
```

| 函数 | 参数/单位 | 状态效果与注意事项 |
|---|---|---|
| `mcpwm_foc_set_current` | `current`：A | `CURRENT`；写 `iq_set`，`id_set=0`；小于 `cc_min_current` 时不会主动启动 |
| `mcpwm_foc_release_motor` | 无 | 清零 d/q 设定并标记 motor released |
| `mcpwm_foc_set_brake_current` | `current`：A，符号不决定最终制动方向 | `CURRENT_BRAKE`；ISR 根据转速设置 q 轴方向 |
| `mcpwm_foc_set_handbrake` | `current`：A | `HANDBRAKE`；固定相位形成静态电流矢量 |
| `mcpwm_foc_set_duty` | `dutyCycle`：通常 `[-1,1]` | `DUTY`；ADC ISR 将 duty 目标转成电流目标/电压上限 |
| `mcpwm_foc_set_duty_noramp` | 同上 | 当前实现直接调用 `set_duty`，源码 TODO 表明并未真正绕过 ramp |
| `mcpwm_foc_set_pid_speed` | `rpm`：电气 RPM | `SPEED`；可使用速度命令斜坡 |
| `mcpwm_foc_set_pid_pos` | `pos`：度 | `POS`；要求有效位置传感器 |
| `mcpwm_foc_set_openloop_current` | `current`：A；`rpm`：电气 RPM | `OPENLOOP`；旋转角度开环，电流闭环 |
| `mcpwm_foc_set_openloop_phase` | `current`：A；`phase`：`[0,360]` 度 | `OPENLOOP_PHASE`；源码把电流写入 d 轴，q 轴为 0 |
| `mcpwm_foc_set_openloop_duty` | duty；电气 RPM | 角度和 duty 开环 |
| `mcpwm_foc_set_openloop_duty_phase` | duty；`[0,360]` 度 | 固定角度和 duty 开环 |
| `mcpwm_foc_set_fw_override` | `current`：A | 覆盖自动弱磁电流；小值会回到自动弱磁逻辑 |
| `mcpwm_foc_set_current_off_delay` | `delay_sec`：s | 设置零目标后保持驱动的延迟 |
| `mcpwm_foc_stop_pwm` | `is_second_motor` | 设置 `NONE/OFF` 并关闭对应功率级 |

这些低层 API 不执行 `mc_interface` 的输入占用、方向和事件处理。普通应用代码应优先使用
`mc_interface_set_*()`。

## 3. 状态和反馈 API（`motor/mcpwm_foc.h`）

### 控制状态

```c
mc_state mcpwm_foc_get_state(void);
mc_control_mode mcpwm_foc_control_mode(void);
bool mcpwm_foc_is_dccal_done(void);
int mcpwm_foc_isr_motor(void);
float mcpwm_foc_get_switching_frequency_now(void);
float mcpwm_foc_get_sampling_frequency_now(void);
float mcpwm_foc_get_ts(void);
bool mcpwm_foc_is_using_encoder(void);
```

- `mcpwm_foc_isr_motor()` 返回 0/1/2，分别表示不在 FOC ISR、Motor 1、Motor 2。
- switching frequency 与 sampling frequency 不一定相同，取决于采样模式和控制环分频。
- `mcpwm_foc_get_ts()` 返回当前控制采样周期，单位秒。

### 电流目标和反馈

```c
float mcpwm_foc_get_id(void);
float mcpwm_foc_get_iq(void);
float mcpwm_foc_get_id_set(void);
float mcpwm_foc_get_iq_set(void);
float mcpwm_foc_get_id_target(void);
float mcpwm_foc_get_iq_target(void);
float mcpwm_foc_get_id_filter(void);
float mcpwm_foc_get_iq_filter(void);
float mcpwm_foc_get_tot_current(void);
float mcpwm_foc_get_tot_current_filtered(void);
float mcpwm_foc_get_abs_motor_current(void);
float mcpwm_foc_get_abs_motor_current_filtered(void);
float mcpwm_foc_get_tot_current_in(void);
float mcpwm_foc_get_tot_current_in_filtered(void);
```

| 后缀/名称 | 含义 |
|---|---|
| `*_set` | 上层控制器给出的原始 d/q 设定 |
| `*_target` | 经过 duty 转换、MTPA、弱磁和电流限制后送入 PI 的目标 |
| `id/iq` | 本周期 Park 变换得到的原始反馈，直接进入 PI |
| `*_filter` | 低通值，只用于非时间敏感逻辑和显示 |
| `tot_current` | 有符号电机电流的模块定义值 |
| `abs_motor_current` | d/q 电流矢量幅值 |
| `tot_current_in` | 估算或采样的母线输入电流 |

### 电压、调制和角度

```c
float mcpwm_foc_get_phase(void);
float mcpwm_foc_get_phase_observer(void);
float mcpwm_foc_get_phase_bemf(void);
float mcpwm_foc_get_phase_encoder(void);
float mcpwm_foc_get_phase_hall(void);
float mcpwm_foc_get_vd(void);
float mcpwm_foc_get_vq(void);
float mcpwm_foc_get_v_alpha(void);
float mcpwm_foc_get_v_beta(void);
float mcpwm_foc_get_mod_alpha_raw(void);
float mcpwm_foc_get_mod_beta_raw(void);
float mcpwm_foc_get_mod_alpha_measured(void);
float mcpwm_foc_get_mod_beta_measured(void);
void mcpwm_foc_get_observer_state(float *x1, float *x2);
```

- 上述 `mcpwm_foc_get_phase*()` getter 都把内部弧度转换并归一化为 `[0, 360)` 度，
  主要用于调试和遥测。
- `vd/vq` 在 `control_current()` 末尾会被实际估算电压覆盖，因此读取值更接近死区补偿后的电压，
  不一定等于限幅前的 PI 命令。
- `mod_*_raw` 是下发给 SVM 前的调制；`mod_*_measured` 是依据相电压采样重建的调制。

## 4. 中断入口 API（`motor/mcpwm_foc.h`）

```c
void mcpwm_foc_tim_sample_int_handler(void);
void mcpwm_foc_adc_int_handler(void *p, uint32_t flags);
```

### `mcpwm_foc_tim_sample_int_handler`

由定时器 IRQ 调用，产生 TIM COM 同步事件并驱动 virtual motor 更新。它不是常规应用 API。

### `mcpwm_foc_adc_int_handler`

DMA ISR 回调，也是整个高速 FOC 流程入口。

- `p`、`flags`：符合 DMA 回调签名，当前实现不使用。
- 上下文：硬实时中断；不得从普通线程手工调用，virtual motor 仿真路径除外。
- 副作用：读取 ADC，更新完整电机状态，运行电流闭环并写 PWM 比较值。
- 条件：可能因 PWM 半周期、采样模式或 `FOC_CONTROL_LOOP_FREQ_DIVIDER` 提前返回。

## 5. FOC 数学 API（`motor/foc_math.h`）

```c
void foc_observer_update(float v_alpha, float v_beta,
        float i_alpha, float i_beta, float dt,
        observer_state *state, float *phase, motor_all_state_t *motor);

void foc_pll_run(float phase, float dt, float *phase_var,
        float *speed_var, mc_configuration *conf);

void foc_svm(float alpha, float beta, float max_mod,
        uint32_t PWMFullDutyCycle, uint32_t *tAout,
        uint32_t *tBout, uint32_t *tCout, uint32_t *svm_sector);

void foc_run_pid_control_pos(bool index_found, float dt,
        motor_all_state_t *motor);
void foc_run_pid_control_speed(bool index_found, float dt,
        motor_all_state_t *motor);

float foc_correct_encoder(float obs_angle, float enc_angle,
        float speed, float sl_erpm, motor_all_state_t *motor);
float foc_correct_hall(float angle, float dt,
        motor_all_state_t *motor, int hall_val);

void foc_run_fw(motor_all_state_t *motor, float dt);
void foc_hfi_adjust_angle(float ang_err, motor_all_state_t *motor, float dt);
void foc_precalc_values(motor_all_state_t *motor);
```

### `foc_observer_update`

用定子静止坐标系电压、电流和电机模型更新磁链观测器。

- `v_alpha/v_beta`：估算/测得定子电压，V。
- `i_alpha/i_beta`：Clarke 电流，A。
- `dt`：更新周期，s。
- `state`：观测器持久状态，输入输出。
- `phase`：可选输出角度指针；某些调用传 `NULL`。
- `motor`：配置、温度补偿参数及附加状态。

### `foc_pll_run`

用相位输入更新连续 PLL 相位和电角速度。`phase_var`、`speed_var` 都是输入输出状态；速度单位
为电气 rad/s。

### `foc_svm`

把归一化 `alpha/beta` 电压矢量转换成三相 PWM 比较值。

- `max_mod`：最大调制/占空比约束。
- `PWMFullDutyCycle`：定时器周期顶值，通常为 `TIM1->ARR`。
- `tAout/tBout/tCout`：三相比较值输出。
- `svm_sector`：SVM 扇区输出。

该函数可能在 HFI 交错路径和最终输出路径各执行一次。

### 外环函数

`foc_run_pid_control_pos()` 和 `foc_run_pid_control_speed()` 由 `pid_thread()` 调用，不应放入
ADC ISR。`index_found` 表示编码器索引是否有效；函数通过 `motor` 状态写出后续电流目标。

### 角度融合函数

`foc_correct_encoder()` 和 `foc_correct_hall()` 根据速度区间融合传感器与观测器，返回弧度电角度。
输入 `speed` 是电气 rad/s，`sl_erpm` 是传感器到 sensorless 过渡阈值。

### `foc_run_fw`

根据当前调制、配置和 `dt` 更新 `motor->m_i_fw_set`。它只生成弱磁电流，不直接修改 PWM。

### `foc_hfi_adjust_angle`

根据 HFI 解调角误差更新 HFI 角度/积分器。只在 HFI 模式的注入采样路径使用。

### `foc_precalc_values`

从 `mc_configuration` 预计算高速路径使用的 `Ld/Lq`、频率、周期和归一化常量。初始化及配置
更新后必须调用，配置指针必须已有效。

## 6. 模块内部函数（`motor/mcpwm_foc.c`）

这些函数是 `static`，不属于链接级公共 API；声明列出是为了便于理解调用流程。

```c
static void control_current(motor_all_state_t *motor, float dt);
static void update_valpha_vbeta(motor_all_state_t *motor,
        float mod_alpha, float mod_beta, float voltage_normalize);
static void start_pwm_hw(motor_all_state_t *motor);
static void stop_pwm_hw(motor_all_state_t *motor);
static void full_brake_hw(motor_all_state_t *motor);
static void timer_update(motor_all_state_t *motor, float dt);
static void hfi_update(volatile motor_all_state_t *motor, float dt);
```

### `control_current`

电流环主体。前置条件是 ISR 已更新 `i_alpha/i_beta`、`phase_sin/cos`、`id_target/iq_target`
和 `v_bus`。函数完成 Park、PI、解耦、限幅、逆 Park、HFI/音频注入、SVM 以及 PWM 写入。

### `update_valpha_vbeta`

根据调制命令或相电压 ADC 重建 `va/vb/vc` 与 `v_alpha/v_beta`，并处理相滤波器选择、
采样 offset 和死区补偿。这些电压反馈给磁链观测器，不直接替代本周期 SVM 命令。

### PWM 硬件函数

- `start_pwm_hw()`：使能对应电机的 PWM 输出。
- `stop_pwm_hw()`：关闭功率级输出。
- `full_brake_hw()`：三相低侧常导通短接。

调用者必须传入指向模块内部 Motor 1/2 状态的有效指针，并处在正确的硬件/并发上下文。

### 慢速辅助更新

- `timer_update()`：维护慢速状态、目标斜坡、温度补偿和停机条件。
- `hfi_update()`：消费 ISR 收集的 HFI 样本并更新估计状态。

## 7. 核心状态字段契约

### `motor_state_t`

| 字段 | 生产者 | 消费者/含义 |
|---|---|---|
| `i_alpha`, `i_beta` | ADC ISR Clarke | 观测器、Park |
| `phase`, `phase_sin`, `phase_cos` | ADC ISR 角度选择 | Park、逆 Park、HFI |
| `id_target`, `iq_target` | ADC ISR 目标整形/HFI | 电流 PI |
| `id`, `iq` | `control_current` Park | PI 反馈、遥测 |
| `vd_int`, `vq_int` | 电流 PI/停机预置 | PI 积分状态 |
| `vd`, `vq` | PI 后生成，末尾更新为估算实际值 | 调制、观测和遥测 |
| `mod_d`, `mod_q` | 电压归一化 | 逆 Park、duty 估算 |
| `mod_alpha_raw`, `mod_beta_raw` | 逆 Park/HFI | SVM |
| `v_alpha`, `v_beta` | `update_valpha_vbeta` | 下一周期观测器 |
| `max_duty` | ISR duty/limit 路径 | 电压矢量上限 |

### `motor_all_state_t`

| 字段 | 含义 |
|---|---|
| `m_conf` | 当前电机配置，生命周期必须覆盖 FOC 使用期 |
| `m_state`, `m_control_mode` | 运行状态和控制模式 |
| `m_id_set`, `m_iq_set` | 上层原始 d/q 目标 |
| `m_i_fw_set`, `m_i_fw_override` | 自动/外部弱磁电流 |
| `m_phase_now_observer/encoder` | 各角度源状态 |
| `m_pll_speed`, `m_speed_est_fast` | 电角速度估计，rad/s |
| `p_ld`, `p_lq`, `p_fs`, `p_dt` | 预计算高速参数 |

## 8. API 使用示例

普通应用层设置 20 A 转矩电流并读取闭环结果：

```c
mc_interface_set_current(20.0f);

float iq_command = mcpwm_foc_get_iq_set();
float iq_target = mcpwm_foc_get_iq_target();
float iq_actual = mcpwm_foc_get_iq();
```

三个值可能不同：命令可能被方向处理，目标还会经过 MTPA、弱磁、母线和电机限制，实际值则由
电机对象和 PI 动态决定。

## 9. 调用约束

1. 应用层优先调用 `mc_interface_set_*()`，不要直接修改状态结构。
2. 不要从普通线程调用 ISR handler 或 `static` 内部函数。
3. 配置更新可能停止 PWM；不要在需要连续转矩的时刻无保护地调用。
4. getter 是瞬时快照，连续字段并非事务性一致；调试多字段时允许一个控制周期的时间差。
5. 单位必须区分机械 RPM、电气 RPM、度和弧度；FOC 内部速度通常是电气 rad/s。
6. `mcpwm_foc_set_duty_noramp()` 当前并未实现其名字暗示的无斜坡差异。
