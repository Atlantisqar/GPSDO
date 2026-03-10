# GPSDO 参数调优说明（按当前代码整理）

本文基于当前 `rtl/` 代码版本，目标是回答两件事：
- 每个参数具体控制什么
- 遇到不同现场现象时该怎么调

## 1. 基线与换算

- 系统时钟：`clk_sys = 100MHz`（1 tick = 10ns）
- 当前顶层初值：`INIT_TICKS_DEFAULT = 0x05F5E0F6 = 99,999,990`
- 常用换算：
  - 时间（ns）= `ticks * 10`
  - ticks = `时间(ns) / 10`
  - `PULSE_WIDTH_CLKS=100000` 对应 `1ms`

## 2. 顶层实际参数（gpsdo_top.v）

> 下表是 **当前真正生效** 的配置（顶层实例覆盖值），优先级高于各模块内部默认值。

| 模块 | 参数 | 当前值 | 作用 |
|---|---|---:|---|
| `uart_rx` | `CLK_HZ` | `100000000` | UART 采样时钟 |
| `uart_rx` | `BAUD` | `115200` | GPS 串口波特率 |
| `pps_interval_meter` | `PPS_TIMEOUT_CLKS` | `100000000` | 预测未建立时的粗超时窗口 |
| `pps_interval_meter` | `INIT_EXPECTED_TICKS` | `0x05F5E0F6` | 预测周期初值 |
| `pps_interval_meter` | `MISS_WINDOW_CLKS` | `5` | 失锁判定窗口（50ns） |
| `pps_interval_meter` | `EXPECT_IIR_SHIFT` | `3` | 周期预测平滑速度 |
| `pps_quality_gate` | `INIT_TICKS` | `0x05F5E0F6` | 门控参考初值 |
| `pps_quality_gate` | `THR_ACQ_TICKS` | `2000` | 收敛阶段门限 |
| `pps_quality_gate` | `THR_TRACK_TICKS` | `160` | 跟踪阶段门限 |
| `pps_quality_gate` | `REF_IIR_SHIFT` | `4` | 门控参考更新速度 |
| `pps_quality_gate` | `MAX_REJECT_STREAK` | `4` | 连续拒绝触发告警次数 |
| `tick_smoother` | `FRAC_BITS` | `16` | 固定小数精度 |
| `tick_smoother` | `AVG_SHIFT` | `3` | 箱均窗口 `2^3=8s` |
| `tick_smoother` | `IIR_SHIFT` | `6` | 秒长收敛步长 `1/64` |
| `tick_smoother` | `DRIFT_IIR_SHIFT` | `5` | 漂移估计步长 `1/32` |
| `tick_smoother` | `LOCK_UPDATES` | `16` | 锁定所需更新次数 |
| `tick_smoother` | `INIT_TICKS` | `0x05F5E0F6` | 秒长初值 |
| `gpsdo_ctrl_fsm` | `CLK_HZ` | `100000000` | LED2 闪烁计数 |
| `gpsdo_ctrl_fsm` | `HOLD_RELOCK_VALID_EDGES` | `4` | HOLD->MEAS 连续有效 PPS 边沿数 |
| `digital_pps_gen` | `FRAC_BITS` | `16` | 与 smooth 小数位一致 |
| `digital_pps_gen` | `PULSE_WIDTH_CLKS` | `100000` | 输出脉宽（1ms） |
| `digital_pps_gen` | `FIXED_DELAY_CLKS` | `20` | 硬同步固定延时（200ns） |
| `digital_pps_gen` | `PHASE_SLEW_SHIFT` | `4` | 相位误差比例项 `1/16` |
| `digital_pps_gen` | `PHASE_TRIM_IIR_SHIFT` | `2` | 相位修正平滑 `1/4` |
| `digital_pps_gen` | `PHASE_TRIM_LIMIT` | `20000` | 每秒相位修正限幅 |
| `digital_pps_gen` | `INIT_TICKS` | `0x05F5E0F6` | 输出周期初值 |

## 3. 各模块参数详细说明

## 3.1 uart_rx.v

### `CLK_HZ`
- 含义：UART 位定时换算基准
- 调大/调小：必须与系统时钟一致，通常不调
- 错配后果：串口解码错误、`gps_valid` 不稳定

### `BAUD`
- 含义：GPS 输出波特率
- 调大：吞吐高，但时序容错下降
- 调小：容错高，但数据更新慢

## 3.2 pps_interval_meter.v

### `PPS_TIMEOUT_CLKS`
- 用途：`expected_valid` 尚未建立时，提供“粗 alive”判定
- 调大：更不易误判离线，但进入 HOLD 更慢
- 调小：离线响应更快，但冷启动更敏感

### `INIT_EXPECTED_TICKS`
- 用途：周期预测初值
- 建议：设为你的长期稳定 `current_target_ticks` 附近（当前已设 `0x05F5E0F6`）
- 偏差过大后果：重锁初期 `gps_pps_alive` 可能抖动

### `MISS_WINDOW_CLKS`
- 用途：理论到达时刻后容差窗口
- 当前：`5`（50ns）
- 调大：抗短时抖动更强，但失锁检测变慢
- 调小：失锁检测更快，但更易误触发

### `EXPECT_IIR_SHIFT`
- 用途：预测周期的平滑强度（步长约 `1/2^N`）
- 调大：预测更稳、跟随更慢
- 调小：预测更快、对异常更敏感

## 3.3 pps_quality_gate.v

### `THR_ACQ_TICKS`
- 用途：MEAS/收敛阶段接受窗口
- 调大：更易接受样本、收敛快，但脏样本更易漏过
- 调小：更干净，但可能长期不收敛

### `THR_TRACK_TICKS`
- 用途：TRACK 阶段严格窗口
- 调大：跟踪更宽松，不易退锁
- 调小：跟踪更严格，可能频繁 `quality_bad`

### `REF_IIR_SHIFT`
- 用途：门控参考值更新速率
- 调大：参考更稳
- 调小：参考更快贴近近期样本

### `MAX_REJECT_STREAK`
- 用途：连续拒绝到达次数触发 `quality_bad`
- 调大：不易告警
- 调小：更快触发保护

## 3.4 tick_smoother.v

### `FRAC_BITS`
- 用途：内部定点小数精度
- 当前 `16`，最小小数步进 `1/65536 tick`

### `AVG_SHIFT`
- 用途：箱均长度 `2^AVG_SHIFT` 秒
- 调大：更平滑，响应更慢
- 调小：响应更快，噪声更大

### `IIR_SHIFT`
- 用途：秒长收敛步长 `1/2^IIR_SHIFT`
- 调大：更稳
- 调小：更快

### `DRIFT_IIR_SHIFT`
- 用途：守时漂移模型更新速度
- 调大：守时模型更稳，适应变慢
- 调小：适应更快，但可能把测量噪声学进去

### `LOCK_UPDATES`
- 用途：`filter_locked` 需要的更新次数
- 近似锁定时间（秒）：`LOCK_UPDATES * 2^AVG_SHIFT`
- 当前约：`16 * 8 = 128s`

### `INIT_TICKS`
- 用途：秒长初值
- 建议与 `INIT_EXPECTED_TICKS`、`digital_pps_gen.INIT_TICKS` 保持一致

## 3.5 digital_pps_gen.v

### `FIXED_DELAY_CLKS`
- 用途：硬同步模式下固定输出延时
- 当前：`20`（200ns）
- 调整方式：按 `10ns/clk` 线性换算

### `PULSE_WIDTH_CLKS`
- 用途：PPS 脉冲宽度
- 对边沿时间影响小，主要影响示波器观测和下游触发兼容性

### `PHASE_SLEW_SHIFT`
- 用途：相位误差比例通道增益（`1/2^N`）
- 调小：重锁更快，可能带来抖动
- 调大：重锁更稳，时间更长

### `PHASE_TRIM_IIR_SHIFT`
- 用途：相位修正量自身平滑
- 调小：修正响应快
- 调大：修正更平稳

### `PHASE_TRIM_LIMIT`
- 用途：每秒相位修正限幅（tick）
- 调大：大偏差时拉回更快
- 调小：更保守，突变风险更小

### `INIT_TICKS`
- 用途：`nominal_valid` 之前的输出周期基线

## 3.6 gpsdo_ctrl_fsm.v

### `CLK_HZ`
- 用途：LED2 闪烁节拍
- 当前 HOLD 下 LED2 2Hz 闪烁（active-low）

### `HOLD_RELOCK_VALID_EDGES`
- 用途：从 `ST_HOLD` 恢复到 `ST_MEAS` 的重锁门槛
- 规则：必须满足 `gps_ok` 且累计到连续 `N` 个有效 `gps_pps_rise` 才允许退出 HOLD
- 当前：`4`（约 4 秒确认窗口）
- 调大：抗抖更强，不易误恢复
- 调小：恢复更快，但可能在弱信号下反复抖动

## 4. 典型调参方案

## 4.1 目标：更快进入可用状态（冷启动更快）

- `AVG_SHIFT: 3 -> 2`
- `IIR_SHIFT: 6 -> 5`
- `LOCK_UPDATES: 16 -> 8~12`
- `THR_ACQ_TICKS` 适度调大（如 `2000 -> 2500`）

代价：短期噪声更容易传到 `current_target_ticks`。

## 4.2 目标：守时更稳（断 GPS 后更平顺）

- `DRIFT_IIR_SHIFT: 5 -> 6~7`
- `IIR_SHIFT: 6 -> 7`
- `AVG_SHIFT: 3 -> 4`

代价：锁定和重锁变慢。

## 4.3 目标：更快判失锁

- `MISS_WINDOW_CLKS: 5 -> 3~4`
- 视情况配合减小 `PPS_TIMEOUT_CLKS`

代价：输入抖动环境下误判概率增加。

## 4.4 目标：接回 GPS 时减少周期突跳

- `PHASE_SLEW_SHIFT: 4 -> 5`
- `PHASE_TRIM_IIR_SHIFT: 2 -> 3`
- `PHASE_TRIM_LIMIT: 20000 -> 5000~10000`
- TRACK 门控适度放宽：`THR_TRACK_TICKS` 略增

代价：重锁速度下降。

## 4.5 目标：弱信号环境下减少频繁进出 HOLD

- `THR_TRACK_TICKS: 160 -> 200~300`
- `MAX_REJECT_STREAK: 4 -> 6~8`
- `EXPECT_IIR_SHIFT: 3 -> 4`
- `HOLD_RELOCK_VALID_EDGES: 4 -> 6~10`

代价：对异常样本容忍更高。

## 5. 调参顺序建议

1. 先固定初值一致性：`INIT_EXPECTED_TICKS / INIT_TICKS` 全部一致。  
2. 再调“是否稳定收敛”：`THR_*`、`AVG_SHIFT`、`IIR_SHIFT`。  
3. 最后调“重锁手感”：`PHASE_*` 参数。  

## 6. 现场观测建议（SignalTap/示波器）

优先观察：
- `gps_pps_alive`
- `quality_bad`
- `state_code`
- `interval_ticks_raw` / `interval_ticks`
- `nominal_ticks_q`
- `current_target_ticks`

判断逻辑：
- `interval_ticks_raw` 波动大但 `interval_ticks` 稳定，说明门控有效
- `state_code` 频繁在 TRACK/HOLD 跳变，先调门控与失锁窗口
- `current_target_ticks` 断续大跳，优先收敛 `PHASE_TRIM_LIMIT` 与相位环参数
