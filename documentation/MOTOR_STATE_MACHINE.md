# 电机运行状态机设计

## 目标与边界

状态机负责上电初始化、启动、传感器检查、sensorless/HFI 接管、正常运行、停机、故障恢复和
在线参数检测。电流采样、保护、角度估算和电流 PI 仍在快速 ISR 中执行；状态迁移和计时逻辑
放在低频 `motor_process()` 中，避免扩大电流中断执行时间。

明确不加入 duty 控制、母线电流检测、相电压 ADC、V7/相分流采样和 HFI V2/V4。

## 两个执行层级

### 快速电流 ISR

由 PWM/ADC DMA 中断调用，频率与电流采样一致：

```text
读取双 ADC 电流
→ 三相重构
→ 过压/欠压/相过流保护
→ 执行当前状态允许的角度估算/HFI 采样
→ 电流环
→ HFI 注入
→ SVM/PWM
→ 发布快照和事件位
```

ISR 不执行 Flash 写入、不等待硬件、不运行检测状态迁移，也不修改持久配置。ISR 只读取由
状态机发布的命令快照，并通过原子事件位报告故障、HFI ready、observer ready 等结果。

### 慢速状态机

应用以固定周期调用：

```c
void motor_process(foc_t *foc, float dt);
```

建议频率 1 kHz。它负责计时、状态迁移、启动斜坡、停止释放、检测步骤和生成下一周期命令
快照。

## 顶层状态

```text
UNINITIALIZED
    ↓ initialize
CALIBRATING_OFFSETS
    ↓ success
DISABLED ←────────── STOPPING
  │                      ↑
  ├─ start ─→ STARTING ─→ ENABLED
  │                         │
  └─ detect → DETECTING ────┘

DISABLED ── boot request ─→ BOOT ── system reset ─→ bootloader

任意状态 ── fault ─→ FAULT_LATCHED
FAULT_LATCHED ── clear + safe ─→ DISABLED
```

### 状态定义

| 状态 | PWM | 允许的操作 | 退出条件 |
|---|---:|---|---|
| `UNINITIALIZED` | 关闭 | 初始化 | 配置及硬件检查通过 |
| `CALIBRATING_OFFSETS` | 关闭 | ADC offset 校准 | 校准成功或故障 |
| `DISABLED` | 关闭 | 启动、参数检测、配置替换、进入 bootloader | 收到有效请求 |
| `STARTING` | 开启 | 按角度源执行启动子状态机 | 角度源可信 |
| `ENABLED` | 开启 | 电流、制动、速度、位置、手刹 | 停止请求或故障 |
| `STOPPING` | 逐步释放 | 电流降为零并等待释放 | 电流足够小且延时结束 |
| `DETECTING` | 按步骤控制 | 参数检测 | 成功、取消或故障 |
| `BOOT` | 关闭 | 写 boot magic 并复位 | 正常情况下不返回 |
| `FAULT_LATCHED` | 关闭 | 查询故障、满足条件后清除 | 显式清除成功 |

`DISABLED` 空闲期间会运行非阻塞 ADC offset 慢跟踪：AB/BC 组合交替配置，每次通道切换后等待
配置周期，再以限速低通更新四路运行时 offset。启动、检测、BOOT 或故障状态不会执行慢跟踪。

## 启动子状态机

### Encoder

目标完整流程：

```text
ENCODER_CHECK
→ 检查机械角度有效
→ 可选检查 index
→ 机械角度 × 极对数 + offset
→ ENCODER_OBSERVER_BLEND
→ ENABLED
```

绝对编码器不要求 index。增量编码器的 index 搜索和无 index 启动策略属于后续扩展，当前没有
对应配置字段。

当前实现的是绝对机械角有效性检查：启动期间强制零转矩，机械角连续有限达到配置次数后进入
`ENABLED`，超时锁存 `FAULT_ENCODER_INVALID`。增量 index 搜索、运行期丢失诊断和 observer
接管验证尚未实现。

### Hall

目标完整流程：

```text
HALL_CHECK
→ 连续读取相同有效状态
→ 建立扇区中心角
→ HALL_INTERPOLATE
→ HALL_OBSERVER_BLEND
→ ENABLED
```

完整版本应把非法状态 0/7、非相邻跳变或超时作为传感器故障，并使用边沿时间估算扇区间速度
和插值，高速再逐渐交给 observer；这些运行期能力尚未全部实现。

当前实现到 `HALL_CHECK`：要求合法 Hall 状态连续稳定达到配置次数，启动检查期间强制零转矩，
并提供超时故障。边沿插值、非相邻跳变诊断和 observer 接管验证仍待实现。

### 普通 sensorless

```text
ALIGN
→ OPENLOOP_LOCK
→ OPENLOOP_RAMP
→ OBSERVER_VALIDATE
→ OBSERVER_BLEND
→ ENABLED
```

- `ALIGN`：固定电角度并施加受限 d 轴电流；
- `OPENLOOP_LOCK`：等待转子稳定；
- `OPENLOOP_RAMP`：电角速度由零斜坡到接管速度，并限制启动 `Iq`；
- `OBSERVER_VALIDATE`：检查磁链幅值、PLL 误差和估算速度持续满足阈值；
- `OBSERVER_BLEND`：在规定时间内从开环角度平滑过渡到 observer。

以上普通 sensorless 链路已经实现。observer 在开环控制期间仍由电流 ISR 后台更新；慢状态机
检查磁链幅值和开环/observer 相位误差的连续有效时间，blend 使用最短圆周插值。启动总超时
或 observer 始终不可信会锁存 `FAULT_SENSORLESS_START`。

### HFI

```text
HFI_PRECHECK
→ HFI_SETTLE
→ HFI_SCAN
→ HFI_RESOLVE_POLARITY
→ HFI_VALIDATE
→ HFI_TRACK
→ ENABLED
```

`HFI_PRECHECK` 要求 `Ld` 与 `Lq` 差异足够、母线电压有注入裕量且电流 offset 有效。扫描完成
前禁止转矩 `Iq`。极性可以选择六矢量、d 轴单脉冲或双脉冲。超过 HFI 最高速度后平滑切换到
observer；速度降低时使用迟滞阈值重新进入 HFI，防止边界抖动。

建议的 HFI 启动子状态：

```c
typedef enum {
	HFI_START_OFF,
	HFI_START_PRECHECK,
	HFI_START_SETTLE,
	HFI_START_SCAN,
	HFI_START_POLARITY_POSITIVE,
	HFI_START_POLARITY_ZERO,
	HFI_START_POLARITY_NEGATIVE,
	HFI_START_VALIDATE,
	HFI_START_TRACK,
	HFI_START_BLEND_TO_OBSERVER,
	HFI_START_OBSERVER,
	HFI_START_BLEND_TO_HFI,
	HFI_START_FAILED
} hfi_start_state_t;
```

#### PRECHECK

进入时必须满足：

- 电机处于 `MOTOR_STARTING`，没有锁存故障；
- PWM、ADC 触发和电流采样中断已经就绪；
- 四路本次上电 offset 有效；
- `Ld > 0`、`Lq > 0` 且 `|Ld-Lq|` 超过 HFI 最小凸极阈值；
- 母线电压正常，并且注入电压小于当前调制余量；
- 只选择低侧 V0 兼容的 HFI V3 或 V5。

失败进入 `HFI_START_FAILED`，不允许带着无效参数继续注入。

#### SETTLE

以零 `Iq`、零正常 `Id` 保持 PWM，清空 HFI buffer、索引、谐波累计值、角度积分器和历史
采样。等待 `hfi_settle_time`，确认实际相电流低于 `hfi_settle_current` 后进入扫描。超时报告
`FAULT_HFI_SETTLE_TIMEOUT`。

#### SCAN

慢状态机只发布“允许扫描”；具体正负注入和采样配对由电流 ISR 执行：

```text
方向 k 施加 +Vhfi
→ 下一次 V0 读取电流并保存正样本
→ 方向 k 施加 -Vhfi
→ 下一次 V0 读取电流并计算 ΔI
→ k = k + 1
```

方向数可选 8、16、32。完整扫描完成后 ISR 发布 `EVENT_HFI_SCAN_READY`，慢状态机再进入极性
判断。扫描期间 `Iq_target = 0`，并限制总调制矢量，不能让 HFI 电压把 SVM 推入过调制。

#### RESOLVE_POLARITY

六矢量模式直接使用扫描 buffer 的一、二次谐波：二次谐波给出凸极轴，一次谐波选择
`θ` 或 `θ+π`。

d 轴单脉冲使用：

```text
POLARITY_POSITIVE → 在候选 +d 轴施加 Id 脉冲
POLARITY_ZERO     → 电流降至零并等待稳定
比较磁饱和响应   → 确定 θ 或 θ+π
```

d 轴双脉冲使用：

```text
POLARITY_POSITIVE → +Id 脉冲并记录响应
POLARITY_ZERO     → 回零
POLARITY_NEGATIVE → -Id 脉冲并记录响应
比较正负响应      → 确定磁极方向
```

每个脉冲都有电流上限、持续时间和回零超时。相过流仍由快速保护直接打断。

#### VALIDATE

连续 `hfi_validate_cycles` 个扫描窗口检查：

- 二次谐波幅值高于最小值；
- 估算角度变化小于允许范围；
- 正负样本电流差没有饱和；
- 重建角度与 observer 不出现非物理跳变；
- HFI 电流有效值没有超过启动上限。

全部满足后置 `hfi_ready`，恢复用户请求的 `Iq` 并进入 `HFI_TRACK`。验证失败可以按配置选择
锁存 `FAULT_HFI_NO_RESPONSE`，或者关闭 PWM 后转入普通开环 sensorless 启动；禁止直接带转矩
继续使用未验证角度。

#### TRACK 与 V3/V5

- V3：根据 `Iq` 符号和迟滞选择估算轴 `+45°/-45°`，跨 PWM 周期正负注入；
- V5：沿估算 d 轴跨 PWM 周期正负注入，根据正交电流响应修正角度；
- 两者都只使用 V0，绝不进入 V2/V4 或 V0/V7 分支。

角度误差先限制到 `hfi_max_error`，再进入 HFI 比例/积分修正器。`Iq` 变号必须经过
`hfi_current_hysteresis`，避免 V3 注入方向来回翻转。

#### HFI 与 observer 切换

使用两条速度阈值：

```text
abs(speed) >= hfi_exit_speed 持续 hfi_exit_time
→ HFI_START_BLEND_TO_OBSERVER
→ HFI_START_OBSERVER

abs(speed) <= hfi_enter_speed 持续 hfi_enter_time
→ HFI_START_BLEND_TO_HFI
→ HFI_START_TRACK
```

必须满足 `hfi_enter_speed < hfi_exit_speed`。blend 对角度做最短圆周插值，切换过程中 HFI 和
observer 都继续更新，不能冻结备用角度源。observer 磁链幅值或 PLL 误差无效时取消切出；
HFI 响应失效时禁止切回。

#### HFI 取消、停机和故障

- 收到 disable：停止注入，进入顶层 `MOTOR_STOPPING`；
- 收到检测请求：先完成停机，只能从 `MOTOR_DISABLED` 进入检测；
- 欠压、过压、过流：立即停止 PWM，进入 `MOTOR_FAULT_LATCHED`；
- HFI 自身超时/无响应：按失败策略进入故障或普通 sensorless 启动；
- 任何退出路径都清空半对正负样本，防止下次启动把旧样本配成新的 `ΔI`。

当前已经接入 `PRECHECK、SETTLE、SCAN、RESOLVE_POLARITY、VALIDATE、TRACK`。正负注入、
谐波计算以及极性结果由快速 ISR 产生；慢状态机负责调制余量检查、稳定计时、响应二次谐波
连续验证、超时和恢复用户转矩。运行期 `BLEND_TO_OBSERVER、OBSERVER、BLEND_TO_HFI` 也已
实现，使用独立进入/退出阈值和持续时间，并在切换期间保持备用角度源更新。

## ENABLED 内部控制模式

运行状态和控制模式相互独立：

```text
CURRENT
BRAKE
SPEED
POSITION
HANDBRAKE
OPENLOOP
OPENLOOP_PHASE
```

控制模式切换不重新执行完整启动，但从开环切换到闭环前必须经过对应角度源的 validate/blend
步骤。手刹固定定子电流矢量，不等同于三个下管常开。

## Bootloader 进入流程

只能从 `DISABLED` 接受 boot 请求。`BOOT` 不代表 bootloader 正在运行，而是应用复位前的最后
状态：

```text
request_bootloader()
→ MOTOR_BOOT
→ 确认 PWM 和所有栅极输出关闭
→ write_boot_magic(BOOTLOADER_MAGIC)
→ 数据/指令同步屏障
→ system_reset()
→ bootloader 在复位入口读取 magic
→ 立即清除 magic
→ 进入升级流程
```

硬件平台提供：

```c
bool write_boot_magic(uint32_t magic);
void system_reset(void);
```

magic 可放在 `.noinit` SRAM、备份寄存器或其他软件复位后保留的区域，不能放在普通 `.bss`，
否则 C 运行库会在 bootloader 判断前清零。写入失败时不得复位，应回到 `DISABLED` 并报告
`FAULT_BOOT_REQUEST`。`platform_system_reset()` 正常情况下不返回；若返回也按故障处理。

bootloader 不属于本 FOC 库，但必须遵守：最早读取、匹配完整 32-bit magic、读取后立即清除，
并设置升级超时或有效应用回退，防止设备永久停留在 bootloader。

## 停机流程

```text
收到 stop
→ 冻结外环积分器
→ Iq/Id 按斜率降至零
→ 保持 PWM 一段 current-off delay
→ 确认相电流低于阈值
→ PWM 关闭
→ DISABLED
```

保护故障不执行斜坡，直接写零 duty 并关闭 PWM。

## 在线参数检测状态机

检测只能从 `DISABLED` 进入。结果写入 `detection_result_t` 独立候选结构，不直接修改当前配置：

当前已经实现公共请求/取消/查询接口、顶层 `MOTOR_DETECTING` 接入、候选结果、持久化确认，
以及电阻、`Ld/Lq`、磁链、Hall table 和 encoder 检测。电感步骤在 d、q 轴分别进行多周期
双向电流阶跃，过滤过小 `di/dt` 和越界样本，再进入 `SALIENCY` 交叉检查。磁链步骤执行开环
升速、稳定和稳态电压方程平均。Hall 步骤对六个合法状态累计电角度圆周均值，并检查扇区
唯一性和样本覆盖。encoder 步骤执行对齐和已知电气行程旋转，由展开后的机械行程检测方向、
极对数和电角 offset。

检测流程：

```text
DETECT_PRECHECK
→ DETECT_RESISTANCE
→ DETECT_INDUCTANCE
→ DETECT_SALIENCY
→ DETECT_FLUX_LINKAGE
→ DETECT_HALL_TABLE（可选）
→ DETECT_ENCODER（可选）
→ DETECT_VALIDATE
→ DETECT_PERSIST
→ DETECT_COMPLETE
→ MOTOR_DISABLED
```

### 检测步骤

- 电阻：锁定转子，分级施加 d 轴电流，使用稳态 `Vd/Id` 拟合；
- `Ld/Lq`：在两个正交轴注入交流电压，由 `di/dt` 计算；
- 凸极性：比较 `Ld/Lq`，决定是否允许 HFI；
- 磁链：开环旋转到稳定速度，由电压、电流、电阻和电感估算；
- Hall table：缓慢开环旋转，记录六个 Hall 状态对应的电角区间；
- Encoder：固定/旋转电角度，计算方向、极对数和电角 offset。

任何步骤失败都关闭 PWM 并保留原配置；候选结构可能保留已完成字段用于诊断，但 `success`
保持 `false`。只有所有请求字段通过交叉检查且应用层 weak
`persist_detected_parameters()` 返回成功，状态才进入 `DETECT_COMPLETE`。应用层负责按
`valid_fields` 合并并保存 `host_parameters_t`，新参数在下一次 `foc_init()` 时生效。

## 故障与恢复

当前故障锁存记录第一个根因。已经接入的故障包括：

```text
欠压、过压、相过流、测量无效
Hall/encoder 启动无效、HFI 无有效响应
sensorless/HFI 启动超时、检测失败、持久化失败
```

Hall 非法跳变、encoder 运行期丢失、observer 运行期失锁以及相线/MOS 诊断尚未实现，不能把
它们视为已有故障保护。

清除故障必须满足 PWM 已关闭、运行状态为停止、母线电压正常。清除传感器类故障后，下一次
启动仍会重新执行 encoder/Hall/HFI 对应的启动检查。

## 核心数据结构

```c
typedef enum {
	MOTOR_UNINITIALIZED,
	MOTOR_CALIBRATING_OFFSETS,
	MOTOR_DISABLED,
	MOTOR_STARTING,
	MOTOR_ENABLED,
	MOTOR_STOPPING,
	MOTOR_DETECTING,
	MOTOR_BOOT,
	MOTOR_FAULT_LATCHED
} motor_state_t;

typedef struct {
	motor_state_t state;
	start_state_t start_state;
	hfi_start_state_t hfi_start_state;
	detection_state_t detection_state;
	float state_time;
	uint32_t pending_events;
	detection_result_t detection_result;
} motor_manager_t;
```

以上仅展示状态关联，完整运行字段以 `types.h` 为准。

所有计时使用调用方提供的 `dt`，不在库内依赖操作系统 tick。ISR 和慢状态机之间只交换固定
大小的快照和事件位，不使用动态内存。

## 迁移状态

当前完成顶层状态机、sensorless 启动、HFI 启动与 observer 双向切换，以及电阻、`Ld/Lq`、
磁链、Hall table、encoder 参数检测。encoder/Hall 启动目前完成基础有效性检查，运行期插值、
非法跳变/丢失诊断和 observer 接管验证仍未完成。

- 已完成：顶层运行、软停止、BOOT、故障锁存；
- 已完成：sensorless 开环启动、observer validate 和 blend；
- 已完成：HFI 扫描、极性结果消费、验证、跟踪和 observer 双向切换；
- 已完成：电阻、`Ld/Lq`、磁链、Hall table 和 encoder 自动检测；
- 已完成：应用层候选参数持久化确认接口；
- 部分完成：encoder/Hall 启动与传感器故障；
- 未完成：完整运行期传感器诊断、相线/MOS 诊断、MTPA 和弱磁。
