`timescale 1ns/1ps

/*
模块名称: pps_quality_gate
功能概述:
1) 对 pps_interval_meter 输出的每秒 tick 测量值做异常点剔除。
2) 仅将“通过质量门控”的测量值送往后级滤波器。
3) 当连续异常次数过多时拉高 quality_bad，提示控制状态机降级处理。

为什么需要该模块:
1) 实际工程里，GPS 模块偶发 PPS 毛刺/跳变并不少见。
2) 如果异常点直接进入平滑器，会把标称值拉偏，影响 TRACK/HOLD 精度。

参数说明(可调):
1) THR_ACQ_TICKS
    - 含义: 未进入稳定跟踪时的宽松门限(单位: tick)。
    - 建议: 在 100MHz 系统时钟下，约 500~3000 之间按模块质量调整。
2) THR_TRACK_TICKS
    - 含义: 稳定跟踪时的严格门限(单位: tick)。
    - 建议: 在 100MHz 系统时钟下，约 80~300。
3) REF_IIR_SHIFT
   - 含义: 内部参考值更新速度(越大越慢)。
4) MAX_REJECT_STREAK
   - 含义: 连续拒绝多少次后触发 quality_bad。
*/
module pps_quality_gate #(
    parameter [31:0] INIT_TICKS        = 32'd100000000,
    parameter [31:0] THR_ACQ_TICKS     = 32'd200,
    parameter [31:0] THR_TRACK_TICKS   = 32'd16,
    parameter integer REF_IIR_SHIFT    = 4,
    parameter integer MAX_REJECT_STREAK = 4
)(
    input  wire       clk,
    input  wire       rst,           // 同步高电平复位
    input  wire [31:0] raw_ticks,
    input  wire       raw_valid,
    input  wire       track_mode,    // 1: 使用严格门限
    output reg [31:0] filt_ticks,
    output reg        filt_valid,
    output reg        reject_pulse,  // 当前样本被拒绝(1clk)
    output reg        quality_bad,   // 连续异常过多
    output reg [7:0]  reject_streak
);

    reg signed [32:0] ref_ticks_s;
    reg               ref_valid;

    wire [31:0] threshold_ticks = track_mode ? THR_TRACK_TICKS : THR_ACQ_TICKS;

    wire signed [32:0] raw_ticks_s = $signed({1'b0, raw_ticks});
    wire signed [32:0] err_s       = raw_ticks_s - ref_ticks_s;
    wire [32:0] abs_err_s          = err_s[32] ? (~err_s + 33'd1) : err_s;
    wire [32:0] threshold_s        = {1'b0, threshold_ticks};

    wire accept_meas = (!ref_valid) || (abs_err_s <= threshold_s);
    wire signed [32:0] ref_step_s = err_s >>> REF_IIR_SHIFT;

    always @(posedge clk) begin
        if (rst) begin
            ref_ticks_s    <= $signed({1'b0, INIT_TICKS});
            ref_valid      <= 1'b0;
            filt_ticks     <= INIT_TICKS;
            filt_valid     <= 1'b0;
            reject_pulse   <= 1'b0;
            quality_bad    <= 1'b0;
            reject_streak  <= 8'd0;
        end else begin
            filt_valid   <= 1'b0;
            reject_pulse <= 1'b0;

            if (raw_valid) begin
                if (accept_meas) begin
                    // 通过门控: 下发样本并更新参考
                    filt_ticks <= raw_ticks;
                    filt_valid <= 1'b1;

                    if (!ref_valid) begin
                        ref_valid   <= 1'b1;
                        ref_ticks_s <= raw_ticks_s;
                    end else begin
                        ref_ticks_s <= ref_ticks_s + ref_step_s;
                    end

                    reject_streak <= 8'd0;
                    quality_bad   <= 1'b0;
                end else begin
                    // 异常样本: 拒绝，不传递给后级滤波器
                    reject_pulse <= 1'b1;

                    if (reject_streak != 8'hFF) begin
                        reject_streak <= reject_streak + 8'd1;
                    end

                    if ((reject_streak + 8'd1) >= MAX_REJECT_STREAK) begin
                        quality_bad <= 1'b1;
                    end
                end
            end
        end
    end

endmodule
