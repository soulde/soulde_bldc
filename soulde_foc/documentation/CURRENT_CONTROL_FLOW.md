# FOC 电流环流程

## 调用关系

```text
应用 set_*()                         慢任务 motor_process()
      └─ 写 id_command/iq_command           └─ 启动、停止、检测、BOOT 状态迁移
                         │
PWM V0 → 双 ADC/DMA → current_sample_isr(foc, dt)
  1. read_current_samples_raw()
  2. 按 current_pair 去 offset、乘 CURRENT_SCALE、重构第三相
  3. Clarke：Ia/Ib → Ialpha/Ibeta
  4. read_bus_voltage()，检查欠压/过压/相过流
  5. observer、Encoder/Hall 或 HFI 更新电角度
  6. 速度/位置/MIT 外环生成 torque_command，再换算 iq_command
  7. MTPA、弱磁、制动方向和电流圆限幅
  8. control_current()：Park、PI、解耦、电压限幅、逆 Park、SVM
  9. 更新输出轴累计位置、速度和实时估算力矩
 10. HFI 注入，PWM 电压重建和死区补偿
 11. write_pwm_duty()，为下一周期选择并配置 ADC 采样相组合
```

## 采样与相电流重构

硬件固定为低侧双分流、V0 采样。ADC1 可采 A/B，ADC2 可采 B/C。SVM 后丢弃 duty 最小的
一相，选择 duty 最大的两相作为下一周期采样组合：`AB`、`AC` 或 `BC`。第三相由
`Ia + Ib + Ic = 0` 重构。

四路本次上电 offset 位于 `foc.state.current_offsets`。ADC 到安培使用板级宏：

```text
CURRENT_SCALE = (V_REG / ADC_MAX_VALUE) /
                (CURRENT_SHUNT_RES * CURRENT_AMP_GAIN)
```

## 电流参考

应用命令保存在 `id_command/iq_command`；最终 PI 目标保存在 `id_set/iq_set`，二者不能合并，
否则 MTPA 和弱磁会在每个 ISR 周期重复累积。

MTPA 支持目标 `Iq` 和实测滤波 `Iq` 两种参考，并在生成 `Id` 后缩减 `Iq`，保持原命令电流
矢量幅值。弱磁按滤波占空比从起始 duty 到 `max_duty` 线性映射负 `Id`，支持斜坡、`Iq` 误差
回退和 q 轴补偿。最后执行 d 轴优先的电流圆限制。

速度、位置和 MIT 外环的统一控制量是机械力矩：

```text
Kt = 1.5·pole_pairs·flux_linkage
Iq_command = torque_command / Kt
```

MIT 力矩为 `Kp·position_error + Kd·velocity_error + feedforward_torque`。位置与速度均为机械量，
位置误差按最短圆周计算。

## 输出轴状态

`gear_ratio = motor_speed / output_speed`。输出速度由电角速度除以极对数和减速比得到。Encoder
机械角按跨圈最短增量展开；无机械角反馈时对输出速度积分。实时输出力矩估算为：

```text
motor_torque = 1.5·pole_pairs·[flux·Iq + (Ld-Lq)·Id·Iq]
output_torque = motor_torque·gear_ratio
```

模型不包含传动效率、回差和弹性。

## d/q 电流 PI

```text
Id = cosθ·Iα + sinθ·Iβ
Iq = cosθ·Iβ - sinθ·Iα

Vd_int += (Id_set - Id)·Ki·dt
Vq_int += (Iq_set - Iq)·Ki·dt
Vd = Vd_int + (Id_set - Id)·Kp
Vq = Vq_int + (Iq_set - Iq)·Kp
```

闭环模式可加入 PMSM 解耦：

```text
Vd -= ωe·Iq·Lq
Vq += ωe·Id·Ld + ωe·flux_linkage
```

可用电压为 `Vbus / sqrt(3) * max_duty * overmod_factor`。先限制 `Vd/Vd_int`，再用剩余圆
半径限制 `Vq/Vq_int`。电压按 `1.5/Vbus` 归一化，逆 Park 后进入六扇区 SVM。

## 电压重建与输出

库不采相电压。它根据实际调制量、母线电压和滤波相电流方向补偿死区，再重建
`v_alpha/v_beta` 供下一周期 observer 使用。HFI 注入后重新运行 SVM，最终由平台写入三相 CCR。

任何保护故障都会立即清零 duty、关闭 PWM、锁存首个故障并调用 `notify_fault()`。
