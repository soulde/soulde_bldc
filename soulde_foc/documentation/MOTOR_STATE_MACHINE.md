# 电机运行状态机

本文描述 `soulde_foc` 当前实现。应用以固定周期调用 `motor_process(foc, dt)`；建议慢任务频率
为 1 kHz。ADC/DMA ISR 只负责采样、保护、估算、电流闭环和 PWM，不执行阻塞操作或持久化。

## 顶层状态

```text
UNINITIALIZED → CALIBRATING_OFFSETS → DISABLED
                                      ├→ STARTING → ENABLED → STOPPING ─┐
                                      ├→ DETECTING ─────────────────────┤
                                      └→ BOOT → reset                   │
任意运行状态 ── fault → FAULT_LATCHED ── clear when safe → DISABLED ←──┘
```

| 状态 | PWM | 主要行为 |
|---|---:|---|
| `MOTOR_UNINITIALIZED` | 关闭 | 尚未初始化或初始化失败 |
| `MOTOR_CALIBRATING_OFFSETS` | 关闭 | 上电校准四路 ADC offset |
| `MOTOR_DISABLED` | 关闭 | 接收启动、检测、BOOT 请求；执行 offset 慢跟踪 |
| `MOTOR_STARTING` | 按角度源 | 传感器检查、index 搜索、sensorless/HFI 启动 |
| `MOTOR_ENABLED` | 开启 | 执行应用控制模式和运行期传感器诊断 |
| `MOTOR_STOPPING` | 开启后关闭 | 按斜率回零，确认电流和延迟后关 PWM |
| `MOTOR_DETECTING` | 按步骤 | 在线电机和传感器参数检测 |
| `MOTOR_BOOT` | 关闭 | 写 boot magic 并复位 |
| `MOTOR_FAULT_LATCHED` | 关闭 | 锁存首个故障，显式安全清除 |

## 启动路径

### External

平台直接提供有限的电角度和电角速度。启动检查通过后进入 `ENABLED`。

### Encoder

绝对编码器只检查机械角连续有效。设置 `encoder_index_required=true` 后，启动流程增加：

```text
SENSOR_CHECK → ENCODER_INDEX_SEARCH → SENSOR_READY → ENABLED
```

搜索阶段以 `encoder_index_search_current` 和 `encoder_index_search_speed` 开环旋转；平台通过
`read_encoder_index_found()` 报告 index。超过 `encoder_index_search_timeout` 锁存
`FAULT_ENCODER_INVALID`。

### Hall

Hall 原始状态必须能由 `hall_table[8]` 映射为 `0..5` 扇区，并连续有效
`sensor_start_samples` 次。0、7 或表中 `-1` 为无效状态；启动超时锁存
`FAULT_HALL_INVALID`。

### Sensorless

```text
ALIGN → OPENLOOP_RAMP → OBSERVER_VALIDATE → OBSERVER_BLEND → ENABLED
```

固定 d 轴对齐后，以受限 `Iq` 将电角速度斜坡到目标。observer 磁链和相位误差连续满足配置
时间后，以最短圆周角度混合接管。总超时锁存 `FAULT_SENSORLESS_START`。

### HFI V3/V5

```text
PRECHECK → SETTLE → SCAN → RESOLVE_POLARITY → VALIDATE → TRACK
TRACK ⇄ BLEND_TO_OBSERVER ⇄ OBSERVER
```

HFI 仅支持低侧双分流、V0 采样可实现的 V3/V5。扫描使用 8/16/32 个方向，支持六矢量、d 轴
单脉冲和双脉冲极性判断。进入/退出速度具有迟滞和持续时间，切换时 HFI 与 observer 都继续
更新。HFI V2/V4 明确不实现。

## Encoder/Hall 运行监控

传感器正常时，observer 必须同时满足磁链阈值和与传感器的相位误差阈值，并连续通过
`sensor_observer_validation_time`，才置位 `sensor_observer_ready`。

Encoder 机械角无效或 index 丢失时先累计 `encoder_loss_timeout`。Hall 会检查合法状态、相邻
`+1/-1` 扇区跳变、非法跳变次数和运动状态下的边沿超时；合法边沿周期用于扇区内角度插值。
发生故障时，只有已经验证且当前磁链仍有效的 observer 才能接管，并置位
`sensor_observer_active`；否则锁存对应传感器故障。

## 停机、故障和 BOOT

普通停止将 `Id/Iq` 按 `stop_current_ramp` 回零，在实际电流低于
`stop_current_threshold` 且 `current_off_delay` 到期后关闭 PWM。保护故障跳过斜坡，立即写零
duty 并关 PWM。

BOOT 只允许从 `DISABLED` 请求：关闭 PWM，调用 `write_boot_magic()`，成功后调用
`system_reset()`。magic 的保存介质和 bootloader 读取/清除逻辑由平台负责。

## 在线参数检测

检测只允许从 `DISABLED` 请求，可组合检测电阻、`Ld/Lq`、磁链、Hall table 和 Encoder 参数：

```text
PRECHECK → RESISTANCE → INDUCTANCE → SALIENCY → FLUX_LINKAGE
         → HALL_TABLE → ENCODER → VALIDATE → PERSIST → COMPLETE
```

未请求的步骤会跳过。结果写入 `detection_result_t`，不会直接修改只读运行配置；只有平台
`persist_detected_parameters()` 成功才标记完整成功。取消或失败都会关闭 PWM。

## 明确边界

状态机不包含 duty 控制、母线电流保护、相电压 ADC、相分流/V7、HFI V2/V4、相线断线诊断、
MOS/门驱诊断、BLDC 六步换相或有刷电机控制。

`MOTOR_ENABLED` 支持电流、制动、速度、位置、MIT、手刹、旋转开环和固定相位开环模式。速度、
位置与 MIT 外环统一生成机械力矩，再换算为 q 轴电流目标。
