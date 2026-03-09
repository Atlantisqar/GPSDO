# GPSDO (Cyclone III, Verilog)

基于 FPGA 的 GPS 驯服 1PPS 发生器。工程目标是在 GPS 正常时输出与输入 PPS 固定相位关系，在 GPS 异常时进入本地守时并持续输出 1PPS。

## 主要功能

- 10MHz 输入经 PLL 生成 100MHz 系统时钟
- UART 接收 NMEA，解析 RMC 状态位（A/V）作为 GPS 有效性输入
- 对 GPS PPS 做间隔测量、质量门控与平滑估计
- 正常跟踪时支持 `PPS_in -> 200ns -> PPS_out`
- 失锁后进入 Holdover，依赖本地模型连续输出 1PPS
- LED 状态指示（Holdover 时 LED2 2Hz 闪烁）

## 工程与器件

- 工具链：Quartus II 13.x（项目文件为 `GPSDO.qpf/qsf`）
- 器件：`EP3C5E144C8`（Cyclone III）
- 顶层：`gpsdo_top`

## 目录说明

- `rtl/gpsdo_top.v`：顶层连接与参数配置
- `rtl/uart_rx.v`：UART 接收
- `rtl/nmea_rmc_parser.v`：RMC 有效位解析
- `rtl/pps_interval_meter.v`：PPS 边沿检测与存活判定
- `rtl/pps_quality_gate.v`：间隔门控/异常拒绝
- `rtl/tick_smoother.v`：秒长与漂移平滑估计
- `rtl/gpsdo_ctrl_fsm.v`：系统状态机与 LED 控制
- `rtl/digital_pps_gen.v`：数字 PPS 输出生成
- `rtl/pll.*`：PLL IP 相关文件
- `rtl/PARAM_TUNING_CN.md`：参数调优说明（中文）

## 顶层 I/O（来自 `GPSDO.qsf`）

- `CLK_10M` -> `PIN_88`
- `GPS_PPS_F` -> `PIN_34`
- `UART_GPS_RX` -> `PIN_38`
- `UART_GPS_TX` -> `PIN_39`
- `RST` -> `PIN_87`
- `SMA_SEND` -> `PIN_127`
- `LED1` -> `PIN_1`
- `LED2` -> `PIN_2`

## 当前关键默认参数（`rtl/gpsdo_top.v`）

- `INIT_TICKS_DEFAULT = 32'h05F5E0F6`
- `BAUD = 115200`
- `MISS_WINDOW_CLKS = 5`（50ns @100MHz）
- `FIXED_DELAY_CLKS = 20`（200ns @100MHz）
- `PULSE_WIDTH_CLKS = 100000`（1ms @100MHz）

## 状态机摘要

- `ST_COLD`：等待 GPS 可用
- `ST_MEAS`：测量/收敛阶段
- `ST_TRACK`：跟踪阶段
- `ST_HOLD`：守时阶段（`holdover_en=1`，LED2 2Hz 闪烁）

状态切换由 `gps_valid`、`gps_pps_alive`、`quality_bad`、`filter_locked` 决定，详见 `rtl/gpsdo_ctrl_fsm.v`。

## 编译/下载

1. 使用 Quartus 打开 `GPSDO.qpf`
2. 检查目标器件与引脚分配
3. Full Compile
4. 生成并下载 `.sof`（或按项目流程生成 `.jic`）

## 备注

- 仓库中的 `db/`、`incremental_db/`、`output_files/` 等为构建产物，已通过 `.gitignore` 过滤。
- 若需要调参，请优先参考 `rtl/PARAM_TUNING_CN.md`。
