`timescale 1ns/1ps

/*
模块名称: tick_smoother

作用:
1) 对每秒测得的周期(meas_ticks)先做 boxcar 平均，再做 IIR 平滑，得到标称秒长 nominal_ticks_q。
2) 在 GPS 失锁进入守时(holdover)时，按 drift_per_sec_q 对 nominal 进行逐秒外推。
3) 输出 filter_locked，表示平滑器已完成足够次数的有效更新。

数据格式:
- nominal_q64 / drift_q64_per_sec 使用 Q(32.FRAC_BITS) 定点格式保存在 64 位寄存器中。
- 输出 nominal_ticks_q / drift_per_sec_q 取低 48 位，与下游 digital_pps_gen 接口匹配。
*/
module tick_smoother #(
    // 小数位宽。FRAC_BITS 越大，分辨率越高。
    parameter integer FRAC_BITS               = 16,
    // boxcar 平均窗口长度 = 2^AVG_SHIFT 个有效测量样本。
    parameter integer AVG_SHIFT               = 3,
    // 标称秒长 IIR 步长 = error / 2^IIR_SHIFT。
    parameter integer IIR_SHIFT               = 6,
    // 达到该更新次数后，filter_locked=1。
    parameter integer LOCK_UPDATES            = 16,
    // 漂移估计 IIR 步长 = slope_error / 2^DRIFT_IIR_SHIFT。
    parameter integer DRIFT_IIR_SHIFT         = 5,
    // 复位后秒长初值(整数 tick)。
    parameter [31:0] INIT_TICKS               = 32'd100000000
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        holdover_en,
    input  wire        holdover_step,
    input  wire [31:0] meas_ticks,
    input  wire        meas_valid,
    output wire [47:0] nominal_ticks_q,
    output reg         nominal_valid,
    output wire        filter_locked,
    output wire [47:0] drift_per_sec_q
);

    // 组成 64 位 Q 格式时，整数/小数拼接前面的补零位数。
    localparam integer PAD_BITS = 64 - 32 - FRAC_BITS;
    // INIT_TICKS 转为 Q(32.FRAC_BITS) 格式初值。
    localparam [63:0] INIT_Q64  = {{PAD_BITS{1'b0}}, INIT_TICKS, {FRAC_BITS{1'b0}}};
    // boxcar 计数终值(全 1)。
    localparam [AVG_SHIFT-1:0] AVG_LAST = {AVG_SHIFT{1'b1}};

    // boxcar 累加器与计数器。
    reg [32+AVG_SHIFT:0] boxcar_sum;
    reg [AVG_SHIFT-1:0]  boxcar_cnt;

    // 当前标称秒长(Q 格式)。
    reg signed [63:0] nominal_q64;
    // 每秒漂移估计(Q 格式，单位约为 tick/s)。
    reg signed [63:0] drift_q64_per_sec;
    // 上一轮更新后的 nominal，用于估算斜率。
    reg signed [63:0] prev_nominal_q64;
    reg               prev_nominal_valid;
    // 有效更新计数，用于产生 filter_locked。
    reg [15:0]        update_cnt;
    // holdover_en 打拍，用于检测进入/退出守时的边沿。
    reg               holdover_d;

    // boxcar 增量计算。
    wire [32+AVG_SHIFT:0] sum_plus_meas = boxcar_sum + meas_ticks;
    // boxcar 平均值 = sum / 2^AVG_SHIFT。
    wire [31:0]           avg_ticks_next = sum_plus_meas >> AVG_SHIFT;

    // 把平均值扩展为 Q 格式测量量。
    wire signed [63:0] meas_q64_next = $signed({{PAD_BITS{1'b0}}, avg_ticks_next, {FRAC_BITS{1'b0}}});
    // 标称误差。
    wire signed [63:0] err_q64_next  = meas_q64_next - nominal_q64;
    // 标称值 IIR 更新。
    wire signed [63:0] nominal_next_q64 = nominal_q64 + (err_q64_next >>> IIR_SHIFT);

    // 估算 nominal 的每秒变化斜率(由相邻两次 nominal 变化换算)。
    wire signed [63:0] delta_nominal_q64 = nominal_next_q64 - prev_nominal_q64;
    wire signed [63:0] slope_inst_q64_per_sec = delta_nominal_q64 >>> AVG_SHIFT;
    // 漂移估计误差。
    wire signed [63:0] slope_err_q64 = slope_inst_q64_per_sec - drift_q64_per_sec;

    assign nominal_ticks_q = nominal_q64[47:0];
    assign filter_locked   = (update_cnt >= LOCK_UPDATES);
    assign drift_per_sec_q = drift_q64_per_sec[47:0];

    always @(posedge clk) begin
        if (rst) begin
            boxcar_sum          <= {(33+AVG_SHIFT){1'b0}};
            boxcar_cnt          <= {AVG_SHIFT{1'b0}};
            nominal_q64         <= $signed(INIT_Q64);
            drift_q64_per_sec   <= 64'sd0;
            prev_nominal_q64    <= $signed(INIT_Q64);
            prev_nominal_valid  <= 1'b0;
            update_cnt          <= 16'd0;
            nominal_valid       <= 1'b0;
            holdover_d          <= 1'b0;
        end else begin
            // holdover_en 打拍，用于检测模式切换。
            holdover_d <= holdover_en;

            // 刚进入守时: 清 boxcar 累加状态，避免旧半窗口残留影响后续重锁。
            if (holdover_en && !holdover_d) begin
                boxcar_sum <= {(33+AVG_SHIFT){1'b0}};
                boxcar_cnt <= {AVG_SHIFT{1'b0}};
            end

            // 刚退出守时: 记录一次 prev_nominal，便于后续斜率计算连续。
            if (!holdover_en && holdover_d) begin
                prev_nominal_q64   <= nominal_q64;
                prev_nominal_valid <= 1'b1;
            end

            // 守时阶段: 每个本地秒步进一次 nominal = nominal + drift。
            if (holdover_en && holdover_step) begin
                nominal_q64 <= nominal_q64 + drift_q64_per_sec;
            end

            // 仅在非守时且测量有效时更新平滑器。
            if (meas_valid && !holdover_en) begin
                if (boxcar_cnt == AVG_LAST) begin
                    // 收满一个 boxcar 窗口，提交一次平滑更新。
                    boxcar_sum <= {(33+AVG_SHIFT){1'b0}};
                    boxcar_cnt <= {AVG_SHIFT{1'b0}};

                    nominal_q64   <= nominal_next_q64;
                    nominal_valid <= 1'b1;

                    // 仅在有上次 nominal 参考时更新漂移估计。
                    if (prev_nominal_valid) begin
                        drift_q64_per_sec <= drift_q64_per_sec + (slope_err_q64 >>> DRIFT_IIR_SHIFT);
                    end

                    prev_nominal_q64   <= nominal_next_q64;
                    prev_nominal_valid <= 1'b1;

                    // 更新次数计数，饱和到 0xFFFF。
                    if (update_cnt != 16'hFFFF) begin
                        update_cnt <= update_cnt + 16'd1;
                    end
                end else begin
                    // 累积 boxcar 窗口。
                    boxcar_sum <= sum_plus_meas;
                    boxcar_cnt <= boxcar_cnt + 1'b1;
                end
            end
        end
    end

endmodule
