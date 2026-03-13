`timescale 1ns/1ps

/*
模块名称: digital_pps_gen

模块作用:
该模块负责在 FPGA 内部生成最终输出的本地 1PPS 信号。
它不是简单地把 GPS 1PPS 直通出去，而是根据上游给出的
“本地 1 秒应该是多少个 clk tick”来重新生成秒脉冲。

它支持三种典型工作方式:
1) 自由运行 / 守时模式
   条件: sync_to_gps = 0
   行为: 完全依赖本地 current_target_ticks 计数，到点输出 PPS。

2) 软跟踪模式
   条件: sync_to_gps = 1 且 hard_sync_en = 0
   行为: 仍以本地计数边界产生 PPS，但会根据 GPS PPS 到来时刻
        估算相位误差，并以小步长修正下一秒的周期长度。
   特点: 不直接把输出边沿“硬拉”到 GPS 边沿上，而是平滑调整。

3) 硬同步模式
   条件: sync_to_gps = 1 且 hard_sync_en = 1 且 gps_pps_alive = 1
   行为: 每当检测到 GPS PPS 上升沿，就在固定延时 FIXED_DELAY_CLKS
        之后输出本地 PPS。
   特点: 输出与 GPS 保持固定相位关系。

和其它模块的关系:
- tick_smoother 提供 nominal_ticks_q，表示估计的一秒长度。
- gpsdo_ctrl_fsm 提供 sync_to_gps / hard_sync_en，决定当前工作模式。
- pps_interval_meter 提供 gps_pps_rise，作为 GPS 相位参考。

核心思想:
- 用 tick_counter 统计本地已经走了多少个 clk。
- 用 current_target_ticks 表示“这一秒目标长度”。
- 到达目标边界后输出 sec_tick 和 pps_out，并装载下一秒目标长度。
- 如有小数秒长，则用 frac_acc 跨秒累计，避免长期量化误差。
*/
module digital_pps_gen #(
    // 与上游 tick_smoother 保持一致的固定小数位宽。
    parameter integer FRAC_BITS            = 16,
    // 输出 PPS 脉冲宽度，单位: clk 周期。
    parameter integer PULSE_WIDTH_CLKS     = 100000,
    // 硬同步模式下，从 GPS PPS 到本地输出 PPS 的固定延时。
    // 例如 100MHz 时，20 个 clk = 200ns。
    parameter integer FIXED_DELAY_CLKS     = 20,    // 200ns @100MHz
    // 相位误差比例项缩放: trim_raw = phase_err / 2^PHASE_SLEW_SHIFT
    parameter integer PHASE_SLEW_SHIFT     = 4,
    // 相位修正 IIR 平滑系数: phase_trim += (target - phase_trim) / 2^N
    parameter integer PHASE_TRIM_IIR_SHIFT = 2,
    // 每秒相位修正允许的最大绝对值，避免单次异常把周期拉得过猛。
    parameter [31:0] PHASE_TRIM_LIMIT      = 32'd20000,
    // nominal_valid 尚未建立时使用的默认秒长。
    parameter [31:0] INIT_TICKS            = 32'd100000000
)(
    input  wire              clk,
    input  wire              rst,
    // 上游给出的标称秒长，格式为 Q(32.FRAC_BITS)。
    input  wire [47:0]       nominal_ticks_q,
    // 标称秒长是否已经有效。
    input  wire              nominal_valid,
    // 是否允许参考 GPS 做同步。
    input  wire              sync_to_gps,
    // 是否启用硬同步。
    input  wire              hard_sync_en,
    // GPS PPS 是否仍然存活。
    input  wire              gps_pps_alive,
    // 同步到 clk 域后的 GPS PPS 上升沿单拍脉冲。
    input  wire              gps_pps_rise,
    // 最终输出的本地 PPS。
    output reg               pps_out,
    // 每逢本地“秒边界”输出一个单拍脉冲，供其它模块作为每秒步进信号。
    output reg               sec_tick,
    // 当前秒目标长度，单位: clk tick。
    output reg [31:0]        current_target_ticks
);

    // 本地秒内计数器，从 0 计到 current_target_ticks-1。
    reg [31:0] tick_counter;
    // 用于维持 pps_out 脉宽的倒计数器。
    reg [31:0] pulse_cnt;
    // 跨秒累计小数部分，避免只用整数 tick 造成长期误差。
    reg [FRAC_BITS-1:0] frac_acc;
    // 软跟踪模式下的相位修正量，单位: tick，可正可负。
    reg signed [32:0] phase_trim_s;
    // 硬同步模式下，收到 GPS PPS 后等待固定延时期间的挂起标志。
    reg        delay_pending;
    // 硬同步模式下的固定延时倒计数器。
    reg [15:0] delay_cnt;

    // 从 Q 格式中拆出整数和小数部分。
    wire [31:0] nominal_int;
    wire [FRAC_BITS-1:0] nominal_frac;
    assign nominal_int  = nominal_ticks_q[FRAC_BITS + 31 : FRAC_BITS];
    assign nominal_frac = nominal_ticks_q[FRAC_BITS-1:0];

    // 当 nominal_valid=0 时，退回默认秒长 INIT_TICKS。
    wire [31:0] period_int_sel;
    wire [FRAC_BITS-1:0] period_frac_sel;
    assign period_int_sel  = nominal_valid ? nominal_int  : INIT_TICKS;
    assign period_frac_sel = nominal_valid ? nominal_frac : {FRAC_BITS{1'b0}};

    // 保护: 秒长不能为 0，否则计数器边界失去意义。
    wire [31:0] period_int_clamped;
    assign period_int_clamped = (period_int_sel == 32'd0) ? 32'd1 : period_int_sel;

    // 小数累加:
    // 每秒把 period_frac_sel 加到 frac_acc，
    // 一旦产生进位，说明这一秒需要额外多加 1 个整数 tick。
    wire [FRAC_BITS:0] frac_sum_next;
    assign frac_sum_next = {1'b0, frac_acc} + {1'b0, period_frac_sel};

    // 仅考虑“小数进位”后的基础周期长度，尚未叠加相位修正。
    wire [31:0] period_base_ticks;
    assign period_base_ticks = frac_sum_next[FRAC_BITS] ? (period_int_clamped + 32'd1) : period_int_clamped;

    // 边界选择逻辑:
    // - boundary_due_counter: 本地计数器是否已经到达目标边界
    // - gps_delay_mode      : 当前是否进入“收到 GPS 后固定延时输出”的模式
    // - gps_delay_boundary  : 固定延时是否已经走完
    // - local_boundary      : 非硬同步模式下，由本地计数到点触发边界
    // - boundary_event      : 当前周期是否发生了“秒边界”
    wire boundary_due_counter;
    wire gps_delay_mode;
    wire gps_delay_boundary;
    wire local_boundary;
    wire boundary_event;
    assign boundary_due_counter = (tick_counter >= (current_target_ticks - 32'd1));
    assign gps_delay_mode       = sync_to_gps && hard_sync_en && gps_pps_alive;
    assign gps_delay_boundary   = delay_pending && (delay_cnt == 16'd1);
    assign local_boundary       = (!gps_delay_mode) && boundary_due_counter;
    assign boundary_event       = local_boundary || gps_delay_boundary;

    // 估算当前本地 PPS 相位误差。
    //
    // 思路:
    // 如果 GPS PPS 在当前秒前半段到来，则认为误差为正 tick_counter；
    // 如果在后半段到来，则认为当前本地边界已经“越过零点”，
    // 误差按负方向计算为 tick_counter - target_ticks。
    //
    // 这样可以把误差映射到约 [-T/2, +T/2] 的范围，便于做闭环修正。
    wire [31:0] half_target_ticks;
    wire signed [32:0] tick_counter_s;
    wire signed [32:0] target_ticks_s;
    wire signed [32:0] phase_err_ticks_s;
    assign half_target_ticks = current_target_ticks >> 1;
    assign tick_counter_s    = $signed({1'b0, tick_counter});
    assign target_ticks_s    = $signed({1'b0, current_target_ticks});
    assign phase_err_ticks_s = (tick_counter <= half_target_ticks) ?
                               tick_counter_s :
                               (tick_counter_s - target_ticks_s);

    // 相位误差先按比例缩小，形成候选修正量。
    // 使用算术右移保留符号，相当于 phase_err / 2^PHASE_SLEW_SHIFT。
    //
    // 注: 此处符号方向已按负反馈方向设计。
    wire signed [32:0] trim_raw_s;
    assign trim_raw_s = (phase_err_ticks_s >>> PHASE_SLEW_SHIFT);

    // 对相位修正量限幅，避免异常 PPS 或瞬时相位大跳把周期拉得过猛。
    wire signed [32:0] trim_limit_pos_s;
    wire signed [32:0] trim_limit_neg_s;
    wire signed [32:0] trim_clamped_s;
    assign trim_limit_pos_s = $signed({1'b0, PHASE_TRIM_LIMIT});
    assign trim_limit_neg_s = -$signed({1'b0, PHASE_TRIM_LIMIT});
    assign trim_clamped_s = (trim_raw_s > trim_limit_pos_s) ? trim_limit_pos_s :
                            (trim_raw_s < trim_limit_neg_s) ? trim_limit_neg_s :
                            trim_raw_s;

    // 对限幅后的修正量再做一层 IIR 平滑，
    // 避免 phase_trim_s 本身在秒与秒之间抖动太大。
    wire signed [32:0] trim_err_s;
    wire signed [32:0] trim_next_s;
    assign trim_err_s  = trim_clamped_s - phase_trim_s;
    assign trim_next_s = phase_trim_s + (trim_err_s >>> PHASE_TRIM_IIR_SHIFT);

    // 周期长度最终由三部分组成:
    // 1) 整数周期
    // 2) 小数累加进位
    // 3) 软跟踪模式下的相位修正
    //
    // 注意:
    // 只有 sync_to_gps=1 且 hard_sync_en=0 时，才使用 phase_trim_s。
    // 在自由运行或硬同步模式下，这里不叠加相位修正。
    wire signed [33:0] period_base_s;
    wire signed [33:0] phase_trim_ext_s;
    wire signed [33:0] period_with_trim_s;
    wire signed [33:0] period_max_s;
    wire [31:0] period_next_ticks;

    assign period_base_s      = $signed({2'b00, period_base_ticks});
    assign phase_trim_ext_s   = {phase_trim_s[32], phase_trim_s};
    assign period_with_trim_s = period_base_s + ((sync_to_gps && !hard_sync_en) ? phase_trim_ext_s : 34'sd0);
    assign period_max_s       = $signed({2'b00, 32'hFFFF_FFFF});

    // 对最终周期做上下限保护，避免出现 0 或溢出。
    assign period_next_ticks = (period_with_trim_s <= 34'sd1) ? 32'd1 :
                               (period_with_trim_s > period_max_s) ? 32'hFFFF_FFFF :
                               period_with_trim_s[31:0];

    always @(posedge clk) begin
        if (rst) begin
            // 复位时清除所有输出和内部状态，目标周期回到默认值。
            pps_out              <= 1'b0;
            sec_tick             <= 1'b0;
            tick_counter         <= 32'd0;
            pulse_cnt            <= 32'd0;
            frac_acc             <= {FRAC_BITS{1'b0}};
            phase_trim_s         <= 33'sd0;
            delay_pending        <= 1'b0;
            delay_cnt            <= 16'd0;
            current_target_ticks <= INIT_TICKS;
        end else begin
            // 默认每拍把 sec_tick 拉低，只在真正的秒边界打一拍。
            sec_tick <= 1'b0;

            // 维持输出 PPS 脉宽。
            // 当 pulse_cnt 非 0 时，持续输出高电平，直到倒计数结束。
            if (pulse_cnt != 32'd0) begin
                pulse_cnt <= pulse_cnt - 32'd1;
                pps_out   <= 1'b1;
            end else begin
                pps_out <= 1'b0;
            end

            // 仅在软跟踪模式下保留并更新 phase_trim_s。
            // 一旦不再 sync_to_gps，就把相位修正清零，回到纯本地运行。
            if (!sync_to_gps) begin
                phase_trim_s <= 33'sd0;
            end else if (gps_pps_rise && !hard_sync_en) begin
                phase_trim_s <= trim_next_s;
            end

            // 硬同步模式:
            // 收到 GPS PPS 后，启动一个固定延时计数器，
            // 等待 FIXED_DELAY_CLKS 个 clk 后，把这个时刻作为秒边界。
            if (!gps_delay_mode) begin
                // 不在硬同步模式时，关闭延时状态机。
                delay_pending <= 1'b0;
                delay_cnt     <= 16'd0;
            end else if (gps_pps_rise) begin
                // 收到 GPS PPS，开始固定延时。
                delay_pending <= 1'b1;
                if (FIXED_DELAY_CLKS <= 1) begin
                    delay_cnt <= 16'd1;
                end else begin
                    delay_cnt <= FIXED_DELAY_CLKS;
                end
            end else if (delay_pending) begin
                // 固定延时倒计数。
                if (delay_cnt > 16'd1) begin
                    delay_cnt <= delay_cnt - 16'd1;
                end else begin
                    // 倒计数走完，等待本拍 boundary_event 逻辑消费。
                    delay_pending <= 1'b0;
                    delay_cnt     <= 16'd0;
                end
            end

            // 真正的“秒边界”处理。
            // 无论边界来自本地计数到点，还是来自硬同步延时到点，
            // 都统一在这里:
            // 1) 清零 tick_counter
            // 2) 打 sec_tick
            // 3) 拉高 pps_out
            // 4) 装载新的 pulse_cnt
            // 5) 更新小数累加器 frac_acc
            // 6) 刷新下一秒目标长度 current_target_ticks
            if (boundary_event) begin
                tick_counter <= 32'd0;
                sec_tick     <= 1'b1;
                pps_out      <= 1'b1;

                if (PULSE_WIDTH_CLKS > 1) begin
                    pulse_cnt <= PULSE_WIDTH_CLKS - 1;
                end else begin
                    pulse_cnt <= 32'd0;
                end

                frac_acc             <= frac_sum_next[FRAC_BITS-1:0];
                current_target_ticks <= period_next_ticks;
            end else begin
                // 本拍未到边界，则继续在当前秒内累加 tick。
                tick_counter <= tick_counter + 32'd1;
            end
        end
    end

endmodule
