# FOC 电流环完整流程

本文按当前仓库源码整理 FOC 电流环从命令输入到 PWM 输出的真实执行路径。
核心实现位于 `motor/mcpwm_foc.c`，数学辅助函数位于 `motor/foc_math.c`。

## 1. 总览

```text
上层命令 / 通信 / 应用
        |
        v
mc_interface_set_*()
        |
        v
mcpwm_foc_set_*()：设置控制模式、id/iq 或 duty/speed/position 目标
        |
        |  速度/位置外环由 pid_thread 周期执行，最终也生成 iq 目标
        v
PWM 定时器触发 ADC -> DMA 中断 mcpwm_foc_adc_int_handler()
        |
        +-- 电流 ADC 去偏置、换算成 A、坏采样重构
        +-- Clarke：ia/ib/ic -> i_alpha/i_beta
        +-- 观测器/编码器/Hall/HFI：确定电角度 phase
        +-- MTPA、弱磁、母线及电机电流限幅：生成 id_target/iq_target
        v
control_current()
        |
        +-- Park：i_alpha/i_beta -> id/iq
        +-- d/q 电流 PI
        +-- 交叉耦合与反电动势前馈
        +-- 电压矢量限幅与积分器抗饱和
        +-- 电压归一化、逆 Park：mod_d/q -> mod_alpha/beta
        +-- 电压估算/死区补偿；可选 HFI/音频注入
        +-- SVM：mod_alpha/beta -> 三相比较值
        v
TIM1/TIM8 CCR -> 栅极驱动 -> 电机 -> 下一次电流采样
```

电流环只在 `MC_STATE_RUNNING` 时运行。电机未运行时，代码清零电流状态、跟踪反电动势，
并把 PI 积分器预置到当前 d/q 电压，减少重新驱动时的电流冲击。

## 2. 初始化和调度时基

`mcpwm_foc_init()` 完成以下工作：

1. 初始化 `motor_all_state_t`，保存配置并调用 `foc_precalc_values()` 预计算
   `Ld`、`Lq`、采样频率 `p_fs`、采样周期 `p_dt` 等值。
2. 配置 TIM1/TIM8 的中心对齐 PWM，TIM2 的比较事件触发 ADC。
3. 配置三个 ADC 同步采样和 DMA2 Stream4 循环搬运；DMA 半传输或完成中断直接注册为
   `mcpwm_foc_adc_int_handler()`。
4. 完成电流/电压零偏校准，默认关闭 PWM，然后启动 timer、HFI 和 PID 线程。

基本周期为：

```text
PWM 零矢量附近 -> TIM2 CC2 -> ADC 同步采样 -> DMA IRQ -> 一次 FOC 更新
```

- `p_fs` 是实际控制采样频率，`p_dt = 1 / p_fs`。
- `FOC_CONTROL_LOOP_FREQ_DIVIDER > 1` 时，中断会按分频运行电流环，并同步放大 `dt`。
- 非相分流硬件通常只在一个零矢量方向执行控制；相分流可按
  `foc_control_sample_mode` 在 V0、V7 或二者执行。
- 双电机硬件借助 PWM 方向/时刻交替选择 `m_motor_1` 和 `m_motor_2`。

## 3. 目标电流如何产生

### 3.1 直接电流命令

`mc_interface_set_current()` 经方向修正后调用 `mcpwm_foc_set_current()`：

- 设置 `CONTROL_MODE_CURRENT`；
- `m_iq_set = current`，`m_id_set = 0`；
- 电流绝对值达到 `cc_min_current` 时将状态切换为 `MC_STATE_RUNNING`。

正负 `iq` 决定转矩方向。`mcpwm_foc_release_motor()` 将 d/q 目标清零并标记释放。

### 3.2 其他模式最终也进入电流环

- 速度模式：`mcpwm_foc_set_pid_speed()` 设置速度目标，`pid_thread()` 调用
  `foc_run_pid_control_speed()`，外环输出 q 轴电流目标。
- 位置模式：`foc_run_pid_control_pos()` 生成速度/电流相关目标，再由速度外环衔接。
- 占空比模式：ADC ISR 中根据目标占空比、当前占空比和限制生成 `iq_set_tmp`；降占空比时
  使用独立 PI，其他情况以最大允许电流运行并限制 `max_duty`。
- 制动模式：`iq_set_tmp` 被改为与估算转速相反的方向；过零附近可暂时切换为零占空比短接。
- 开环模式：直接给定旋转速度或固定电角度，但仍可使用 d/q 电流 PI。
- 手刹模式：固定电角度为 0，以静止电流矢量锁住转子。

## 4. ADC 中断前半段：采样和 Clarke 变换

`mcpwm_foc_adc_int_handler()` 首先判断当前 PWM 半周期、当前电机和是否需要跳过本次控制。
随后执行：

1. 读取 `GET_CURRENT1/2/3[_M2]()` 的 12 位 ADC 值。
2. 保存原始值至 `m_currents_adc[]`。
3. 减去 `foc_offsets_current[]`，得到以零电流为中心的 ADC 值。
4. 乘以硬件相关的 `FAC_CURRENT*`，换算为安培。
5. 两分流硬件用 `ic = -(ia + ib)` 重构第三相；三分流硬件还计算三相和
   `m_curr_unbalance`，用于发现传感器异常。
6. 三分流采样可能按 `foc_current_sample_mode` 修复不可信的相电流：
   - `ALL_SENSORS`：直接使用三路；
   - `HIGH_CURRENT`：用另外两相重构绝对值最大的电流；
   - `LONGEST_ZERO`：根据 PWM 比较值判断采样窗口，重构最不可信的一相；
   - `BEST_SENSOR`：当前有效实现被 `#if 0` 禁用，不应视为可用路径。
7. Clarke 变换：

```text
三路完整 Clarke：
i_alpha = 2/3 ia - 1/3 ib - 1/3 ic
i_beta  = (ib - ic) / sqrt(3)

平衡三相假设：
i_alpha = ia
i_beta  = ia / sqrt(3) + 2 ib / sqrt(3)
```

HFI 的交错采样模式可能把当前 `i_alpha/i_beta` 与另一零矢量采样取平均，以消除注入偏置。

## 5. 电角度生成

电流 Park 变换必须使用转子电角度。ISR 每周期先更新磁链观测器：

```c
foc_observer_update(v_alpha, v_beta, i_alpha, i_beta, dt,
        &observer_state, &phase_observer, motor);
```

然后按 `foc_sensor_mode` 选择或融合角度：

- `SENSORLESS`：使用观测器角度，低速启动时可用开环覆盖角度。
- `ENCODER` / `ENCODER_AB`：编码器值经过方向、齿比、offset 和误差表修正，再由
  `foc_correct_encoder()` 与观测器平滑衔接。
- `HALL`：读取 Hall 状态，经 `foc_correct_hall()` 插值并与观测器衔接。
- `HFI*`：低速使用 HFI 角度，高速过渡到观测器角度。
- 开环、固定相位、手刹或显式 phase override 最后覆盖上述选择。

确定 `phase` 后，`utils_fast_sincos_better()` 计算并缓存 `phase_sin/phase_cos`。

## 6. 进入电流 PI 前的目标整形

ISR 从 `m_id_set/m_iq_set` 复制临时目标，然后依次处理：

1. 控制模式转换：占空比、制动等模式生成实际 `iq_set_tmp`。
2. MTPA：当 `foc_mtpa_mode` 开启且 `Ld != Lq` 时，根据磁链和凸极差重新分配 d/q 电流，
   在相同电流幅值下优化转矩。
3. 弱磁：`foc_run_fw()` 或外部 override 生成 `m_i_fw_set`；负 d 轴电流降低等效磁链，
   并按 `foc_fw_q_current_factor` 调整 q 轴目标。
4. 输入电流限制：利用 `mod_q` 估算母线电流约束，截断 `iq_set_tmp`。
5. 电机电流限制：根据运行/回馈方向应用 `lo_current_min/max`。
6. 电流矢量圆限制：先限制 `id`，再限制
   `|iq| <= sqrt(Imax^2 - id^2)`，因此 d 轴拥有优先级。
7. 写入 `state.id_target` 和 `state.iq_target`；HFI 可暂时覆盖 d 轴目标。

## 7. `control_current()`：d/q 高速闭环

### 7.1 Park 变换和反馈量

```text
id = cos(theta) * i_alpha + sin(theta) * i_beta
iq = cos(theta) * i_beta  - sin(theta) * i_alpha
```

`id/iq` 原始值直接参与反馈。`id_filter/iq_filter` 仅供显示、限制、MTPA 等非实时敏感逻辑使用，
不进入 PI 反馈，避免低通滤波引入相位延迟。

### 7.2 双 PI 控制器

```text
err_d = id_target - id
err_q = iq_target - iq

vd_int += err_d * Ki * dt
vq_int += err_q * Ki * dt

vd = vd_int + err_d * Kp
vq = vq_int + err_q * Kp
```

`Kp = foc_current_kp`。`Ki` 默认是 `foc_current_ki`；启用 `foc_temp_comp` 时使用根据绕组
温度补偿后的 `m_current_ki_temp_comp`。电机电气对象近似为一阶 `1 / (Ls + R)`，因此没有 D 项。

### 7.3 解耦前馈

当模式允许且 `foc_cc_decoupling` 开启时，可补偿 PMSM 的交叉耦合和反电动势：

```text
vd -= omega_e * iq * Lq
vq += omega_e * id * Ld + omega_e * flux_linkage
```

配置可分别启用 `CROSS`、`BEMF` 或 `CROSS_BEMF`。手刹及其后的特殊控制模式不启用该补偿。

### 7.4 电压限幅和抗积分饱和

可用线性电压矢量幅值为：

```text
max_v_mag = Vbus / sqrt(3) * max_duty * foc_overmod_factor
```

限幅顺序体现 d 轴优先：

1. `vd` 和 `vd_int` 限制到 `max_v_mag * foc_mag_vd_max`；
2. 计算 `max_vq = sqrt(max_v_mag^2 - vd^2)`；
3. `vq` 和 `vq_int` 限制到 `+/-max_vq`。

积分器直接夹紧到对应输出范围，构成条件简单、执行开销低的抗饱和策略。

### 7.5 调制和输出

电压按 `1 / (2/3 Vbus)` 归一化：

```text
mod_d = 1.5 * vd / Vbus
mod_q = 1.5 * vq / Vbus
```

逆 Park 得到静止坐标系调制量：

```text
mod_alpha = cos(theta) * mod_d - sin(theta) * mod_q
mod_beta  = cos(theta) * mod_q + sin(theta) * mod_d
```

`update_valpha_vbeta()` 根据相电压采样、调制量、相滤波器状态和死区补偿更新实际
`v_alpha/v_beta`，供下一周期观测器使用。随后可叠加音频或 HFI 电压。

最后 `foc_svm()` 生成 `duty1/duty2/duty3` 和扇区，`TIMER_UPDATE_DUTY_M1/M2()` 写入
TIM1/TIM8 比较寄存器。若配置允许且三相 duty 相等，固件可改为所有低侧 MOSFET 常导通，
降低零调制短接损耗并改善低速制动。

## 8. 慢速线程和高速 ISR 的关系

| 执行上下文 | 主要职责 | 是否直接生成 PWM |
|---|---|---|
| 上层调用线程 | 设置控制模式和目标 | 否 |
| `pid_thread()` | 位置、速度外环，更新电流目标 | 否 |
| `timer_thread()` | 状态维护、温度补偿、开环启动等慢速逻辑 | 否 |
| `hfi_thread()` | HFI 解调、极性/角度估计 | 否，结果供 ISR 使用 |
| ADC/DMA ISR | 采样、角度、目标整形、电流 PI、SVM | 是 |

共享目标和状态多为 `volatile`，但这不是任务锁。设计依赖单次浮点读写的原子性以及外环比 ISR
慢得多；修改路径时应继续避免在 ISR 内阻塞、分配内存或执行耗时通信。

## 9. 关键配置项

| 配置 | 作用 |
|---|---|
| `foc_current_kp`, `foc_current_ki` | d/q 电流 PI 增益 |
| `foc_f_zv` | PWM 零矢量/控制相关频率 |
| `foc_current_filter_const` | 监控用 d/q 电流低通系数 |
| `foc_motor_r`, `foc_motor_l`, `foc_motor_ld_lq_diff` | 电机模型、解耦和 MTPA 参数 |
| `foc_motor_flux_linkage` | 反电动势前馈和观测器参数 |
| `foc_cc_decoupling` | 解耦模式 |
| `foc_overmod_factor`, `foc_mag_vd_max` | 电压空间和 d 轴优先限幅 |
| `foc_current_sample_mode` | 三分流采样选择/重构策略 |
| `foc_control_sample_mode` | V0/V7 控制采样策略 |
| `foc_mtpa_mode` | MTPA 策略 |
| `foc_fw_*` | 弱磁启动点、最大电流、斜坡及 q 轴修正 |
| `lo_current_*`, `lo_in_current_*`, `l_max_duty` | 运行时电机、母线电流和占空比限制 |

## 10. 调试观察点

- 目标：`mcpwm_foc_get_id_target()`、`mcpwm_foc_get_iq_target()`。
- 实际反馈：`mcpwm_foc_get_id()`、`mcpwm_foc_get_iq()`，以及 filter 版本。
- PI 输出/实际电压：`mcpwm_foc_get_vd()`、`mcpwm_foc_get_vq()`。
- 调制：`mcpwm_foc_get_mod_alpha_raw()`、`mcpwm_foc_get_mod_beta_raw()`。
- 角度：`mcpwm_foc_get_phase()`、observer/encoder/Hall 专用 getter。
- 综合状态：终端命令 `foc_state` 调用 `mcpwm_foc_print_state()`。

调试时需区分 `m_id_set/m_iq_set`（上层原始设定）、`id_target/iq_target`（经过 MTPA、弱磁和
限制后的 PI 目标）以及 `id/iq`（实际反馈）。

## 11. 主要源码定位

- `motor/mc_interface.c`：统一电机命令入口。
- `motor/mcpwm_foc.c`：初始化、命令 setter、ADC ISR、电流 PI、HFI 和硬件 PWM 输出。
- `motor/mcpwm_foc.h`：FOC 模块公共接口。
- `motor/foc_math.c` / `.h`：观测器、PLL、SVM、外环、角度融合、弱磁和状态结构。
- `datatypes.h`：FOC 模式枚举及 `mc_configuration` 配置字段。
- `conf_general.h`：控制环分频与 profiling 编译配置。

