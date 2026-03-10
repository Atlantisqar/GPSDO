# GPSDO (Cyclone III, Verilog) 🛰️

基于 FPGA 的 GPS 驯服 1PPS 工程。  
目标：GPS 正常时高精度跟踪，GPS 异常时进入守时并持续输出 1PPS。

## ✨ 功能概览

- ⏱️ `10MHz -> PLL -> 100MHz` 系统时钟
- 📡 UART 接收 NMEA，解析 RMC `A/V` 有效性
- 📏 PPS 间隔测量 + 质量门控 + 平滑估计
- 🎯 支持固定相位关系：`PPS_in -> 200ns -> PPS_out`
- 🛡️ 失锁后 Holdover 守时，输出不中断
- 💡 状态指示：Holdover 下 `LED2` 2Hz 闪烁

## 🧩 工程信息

- FPGA：`EP3C5E144C8`（Cyclone III）
- 顶层：`gpsdo_top`
- 工具：Quartus II 13.x
- 工程文件：`GPSDO.qpf` / `GPSDO.qsf`

## 📁 代码结构

- `rtl/gpsdo_top.v`：顶层连接与参数入口
- `rtl/gpsdo_ctrl_fsm.v`：状态机（COLD/MEAS/TRACK/HOLD）
- `rtl/digital_pps_gen.v`：PPS 输出与相位处理
- `rtl/tick_smoother.v`：秒长与漂移估计
- `rtl/pps_interval_meter.v`：PPS 存在性检测
- `rtl/pps_quality_gate.v`：异常样本门控
- `rtl/nmea_rmc_parser.v`：RMC 有效位解析
- `rtl/uart_rx.v`：UART 接收
- `rtl/pll.*`：PLL IP 文件
- `rtl/PARAM_TUNING_CN.md`：参数调优说明

## 🔌 顶层 I/O（来自 `GPSDO.qsf`）

- `CLK_10M` -> `PIN_88`
- `GPS_PPS_F` -> `PIN_34`
- `UART_GPS_RX` -> `PIN_38`
- `UART_GPS_TX` -> `PIN_39`
- `RST` -> `PIN_87`
- `SMA_SEND` -> `PIN_127`
- `LED1` -> `PIN_1`
- `LED2` -> `PIN_2`

## ⚙️ 当前关键参数（`rtl/gpsdo_top.v`）

- `INIT_TICKS_DEFAULT = 32'h05F5E0F6`
- `BAUD = 115200`
- `MISS_WINDOW_CLKS = 5`（50ns @100MHz）
- `FIXED_DELAY_CLKS = 20`（200ns @100MHz）
- `PULSE_WIDTH_CLKS = 100000`（1ms @100MHz）
- `HOLD_RELOCK_VALID_EDGES = 4`

## 🛠️ 编译与下载

1. 用 Quartus 打开 `GPSDO.qpf`
2. 检查器件/引脚分配
3. `Full Compile`
4. 下载 `.sof`（或按流程生成 `.jic`）

## 🧪 硬件资料（hardware）

### 目录内容

- 📄 原理图：
  - `hardware/SCH_Schematic_页面_1.png`
  - `hardware/SCH_Schematic_页面_2.png`
- 🧱 PCB：
  - `hardware/PCB设计.png`
- 🧊 3D：
  - `hardware/3D_整体.png`
  - `hardware/3D_正面.png`
  - `hardware/3D_背面.png`
- 📷 实物：
  - `hardware/实物图.jpeg`

### 预览

| 类型 | 预览 |
|---|---|
| PCB | ![PCB](hardware/PCB设计.png) |
| 3D整体 | ![3D整体](hardware/3D_整体.png) |
| 3D正面 | ![3D正面](hardware/3D_正面.png) |
| 3D背面 | ![3D背面](hardware/3D_背面.png) |
| 实物图 | ![实物图](hardware/实物图.jpeg) |
| 原理图页1 | ![SCH1](hardware/SCH_Schematic_页面_1.png) |
| 原理图页2 | ![SCH2](hardware/SCH_Schematic_页面_2.png) |

## 📝 备注

- `db/`、`incremental_db/`、`output_files/` 为构建产物，已由 `.gitignore` 过滤。
- 参数调整建议请看 `rtl/PARAM_TUNING_CN.md`。
