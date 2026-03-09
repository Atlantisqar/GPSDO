# GPSDO 参数调优说明（与当前 RTL 同步）

本文对应当前 `rtl/` 目录下版本，重点说明以下新增机制：
- `PPS_in -> 固定 200ns -> PPS_out`
- 以“理论到达时刻 + 50ns 窗口”判定 GPS PPS 是否失锁
- 失锁后进入本地守时（Holdover）并持续输出 PPS
- Holdover 时 `LED2` 以每秒闪烁 2 次提示

## 1. 总体验证目标

在 100MHz 系统时钟下（10ns/clk）：
- 固定延时 200ns = `20` 个时钟
- 失锁检测窗口 50ns = `5` 个时钟

建议首先确认：
- `pll` 输出 `clk_sys = 100MHz`
- 所有涉及延时/窗口的参数都按 100MHz 换算

## 2. uart_rx.v

### `CLK_HZ`
- 含义：UART 采样时钟频率
- 当前建议：`100_000_000`

### `BAUD`
- 含义：GPS 串口波特率
- 当前顶层默认：`115200`

## 3. pps_interval_meter.v（新增重点）

该模块现在承担“PPS 存在性判定”的核心逻辑。

### `PPS_TIMEOUT_CLKS`
- 含义：在尚未建立稳定预测前的后备超时窗口
- 当前默认：`100_000_000`（约 1 秒 @100MHz）

### `INIT_EXPECTED_TICKS`
- 含义：预测周期初值（启动阶段参考）
- 当前默认：`0x05F5E0F6`（十进制 `99_999_990`）

### `MISS_WINDOW_CLKS`
- 含义：预测到达时刻后的容差窗口
- 判定规则：超过该窗口仍未收到输入 PPS，则判失锁
- 当前默认：`5`（即 50ns @100MHz）

### `EXPECT_IIR_SHIFT`
- 含义：预测周期更新的平滑系数（步长约 `1/2^EXPECT_IIR_SHIFT`）
- 当前默认：`3`
- 调大：预测更稳、更慢
- 调小：预测更快、更敏感

## 4. pps_quality_gate.v

该模块功能不变，继续负责异常测量剔除。

### 关键参数（当前顶层）
- `THR_ACQ_TICKS = 2000`
- `THR_TRACK_TICKS = 160`
- `REF_IIR_SHIFT = 4`
- `MAX_REJECT_STREAK = 4`

## 5. tick_smoother.v

该模块功能不变，继续生成本地标称秒长与漂移估计，供守时阶段使用。

### 关键参数（当前顶层）
- `FRAC_BITS = 16`
- `AVG_SHIFT = 3`
- `IIR_SHIFT = 6`
- `DRIFT_IIR_SHIFT = 5`
- `LOCK_UPDATES = 16`
- `INIT_TICKS = 0x05F5E0F6`（`99_999_990`）

## 6. digital_pps_gen.v（新增重点）

该模块现在支持两类边界触发：
- GPS 硬同步模式：输入 PPS 上升沿后固定延时输出
- 非硬同步模式（平滑重锁/守时）：按本地周期计数输出

### `FIXED_DELAY_CLKS`（新增）
- 含义：GPS 硬同步模式下，`PPS_in -> PPS_out` 的固定延时
- 当前默认：`20`（即 200ns @100MHz）

### `PULSE_WIDTH_CLKS`
- 含义：输出 PPS 脉宽
- 当前默认：`100_000`（1ms @100MHz）

### 其余参数（保持原作用）
- `PHASE_SLEW_SHIFT`
- `PHASE_TRIM_IIR_SHIFT`
- `PHASE_TRIM_LIMIT`
- `INIT_TICKS`
- 当前默认：`0x05F5E0F6`（十进制 `99_999_990`）

## 7. gpsdo_ctrl_fsm.v（新增重点）

### `CLK_HZ`（新增）
- 含义：用于 Holdover 闪烁计数
- 当前默认：`100_000_000`

### LED2 指示规则（active-low）
- `ST_TRACK`：常亮（锁定）
- `ST_HOLD`：按 2Hz 闪烁（每秒 2 次）
- 其他状态：按原逻辑显示

实现方式：
- `HOLD_BLINK_HALF_CLKS = CLK_HZ / 4`
- 每经过 `HOLD_BLINK_HALF_CLKS` 翻转一次 LED2 电平

## 8. gpsdo_top.v 当前推荐起始参数

### 接收与检测
- `BAUD = 115200`
- `PPS_TIMEOUT_CLKS = 100_000_000`
- `INIT_EXPECTED_TICKS = 0x05F5E0F6`（`99_999_990`）
- `MISS_WINDOW_CLKS = 5`
- `EXPECT_IIR_SHIFT = 3`

### 质量门控与平滑
- `THR_ACQ_TICKS = 2000`
- `THR_TRACK_TICKS = 160`
- `AVG_SHIFT = 3`
- `IIR_SHIFT = 6`
- `DRIFT_IIR_SHIFT = 5`
- `LOCK_UPDATES = 16`

### 输出与相位
- `FIXED_DELAY_CLKS = 20`（200ns）
- `PULSE_WIDTH_CLKS = 100_000`（1ms）
- `PHASE_SLEW_SHIFT = 4`
- `PHASE_TRIM_IIR_SHIFT = 2`
- `PHASE_TRIM_LIMIT = 20_000`

## 9. 调参建议

### 目标：更严格的“失锁快速判定”
- 减小 `MISS_WINDOW_CLKS`
- 注意：过小会提高误判风险（输入同步抖动/噪声时）

### 目标：更稳的存在性预测
- 增大 `EXPECT_IIR_SHIFT`
- 代价：对真实变化响应更慢

### 目标：更快重锁
- 适度减小 `AVG_SHIFT` 或 `IIR_SHIFT`
- 代价：短期抖动更容易传到输出

### 目标：更平滑恢复
- 保持 `ST_HOLD -> ST_MEAS -> ST_TRACK` 路径
- 避免恢复时直接硬切换造成相位突变
