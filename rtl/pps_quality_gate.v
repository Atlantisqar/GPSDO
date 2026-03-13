`timescale 1ns/1ps

/*
模块名称: pps_quality_gate

核心作用:
1) 对原始秒长测量 raw_ticks 做“质量门控”(accept/reject)。
2) 仅将通过门控的样本透传给后级滤波器(tick_smoother)。
3) 统计连续拒绝次数，达到阈值后输出 quality_bad 供状态机降级。

处理思路:
1) 维护一个内部参考值 ref_ticks_s(单位: tick)。
2) 计算当前样本误差 abs(raw_ticks - ref_ticks_s)。
3) 按模式选择门限:
   - track_mode=0: 使用 THR_ACQ_TICKS(宽松，利于收敛)
   - track_mode=1: 使用 THR_TRACK_TICKS(严格，利于稳态精度)
4) 若误差在门限内则接受样本并更新参考；否则拒绝样本并累计异常计数。

为什么需要:
1) GPS PPS 在实际环境中可能出现毛刺、跳变、瞬时干扰。
2) 异常样本若直接进入后级平滑环，会拖偏频率估计并影响守时精度。
3) 将“数据质量判定”和“频率平滑估计”分层，可显著提升系统鲁棒性。

参数说明:
- INIT_TICKS: 复位后参考秒长初值。
- THR_ACQ_TICKS: 收敛期容差门限(单位: tick)。
- THR_TRACK_TICKS: 跟踪期容差门限(单位: tick)。
- REF_IIR_SHIFT: 参考值更新速度，步长约为 error / 2^REF_IIR_SHIFT。
- MAX_REJECT_STREAK: 连续拒绝达到该值后拉高 quality_bad。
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
    input  wire       track_mode,    // 1: 使用严格门限(THR_TRACK_TICKS)
    output reg [31:0] filt_ticks,
    output reg        filt_valid,    // 对应 filt_ticks 的单拍有效脉冲
    output reg        reject_pulse,  // 当前样本被拒绝(1clk)
    output reg        quality_bad,   // 连续异常过多(告警/降级触发)
    output reg [7:0]  reject_streak
);

    // 内部参考秒长(33 位有符号，便于后续误差计算和符号扩展)。
    reg signed [32:0] ref_ticks_s;
    // 参考值是否已经建立。未建立时第一笔样本直接接受并作为参考。
    reg               ref_valid;

    // 根据当前模式选择门限:
    // acquisition(收敛)阶段宽松，track(跟踪)阶段严格。
    wire [31:0] threshold_ticks = track_mode ? THR_TRACK_TICKS : THR_ACQ_TICKS;

    // 转成有符号格式统一计算误差。
    wire signed [32:0] raw_ticks_s = $signed({1'b0, raw_ticks});
    // signed 误差: 正值=测量偏大，负值=测量偏小。
    wire signed [32:0] err_s       = raw_ticks_s - ref_ticks_s;
    // 误差绝对值，用于门限比较。
    wire [32:0] abs_err_s          = err_s[32] ? (~err_s + 33'd1) : err_s;
    // 门限零扩展到同位宽。
    wire [32:0] threshold_s        = {1'b0, threshold_ticks};

    // 接受判定:
    // - 参考未建立时，直接接受；
    // - 参考已建立时，要求误差绝对值不超过门限。
    wire accept_meas = (!ref_valid) || (abs_err_s <= threshold_s);

    // 参考更新步长(算术右移保留符号):
    // ref_next = ref + err / 2^REF_IIR_SHIFT
    // 步长越小，参考越稳；步长越大，参考跟踪越快。
    wire signed [32:0] ref_step_s = err_s >>> REF_IIR_SHIFT;

    always @(posedge clk) begin
        if (rst) begin
            // 复位:
            // - 参考值回 INIT
            // - 输出有效清零
            // - 异常统计清零
            ref_ticks_s    <= $signed({1'b0, INIT_TICKS});
            ref_valid      <= 1'b0;
            filt_ticks     <= INIT_TICKS;
            filt_valid     <= 1'b0;
            reject_pulse   <= 1'b0;
            quality_bad    <= 1'b0;
            reject_streak  <= 8'd0;
        end else begin
            // 默认脉冲信号拉低，仅在当前拍事件发生时置 1。
            filt_valid   <= 1'b0;
            reject_pulse <= 1'b0;

            // 仅在输入样本有效时执行门控逻辑。
            if (raw_valid) begin
                if (accept_meas) begin
                    // 通过门控:
                    // 1) 原样透传样本给后级
                    // 2) 更新/初始化参考值
                    // 3) 清空连续拒绝计数与质量告警
                    filt_ticks <= raw_ticks;
                    filt_valid <= 1'b1;

                    if (!ref_valid) begin
                        // 首次建立参考。
                        ref_valid   <= 1'b1;
                        ref_ticks_s <= raw_ticks_s;
                    end else begin
                        // IIR 小步更新，避免参考被单次样本剧烈拉动。
                        ref_ticks_s <= ref_ticks_s + ref_step_s;
                    end

                    // 一旦接受样本，认为拒绝链已中断。
                    reject_streak <= 8'd0;
                    quality_bad   <= 1'b0;
                end else begin
                    // 异常样本:
                    // - 不透传给后级
                    // - 打一拍 reject_pulse 便于调试观测
                    reject_pulse <= 1'b1;

                    // 连续拒绝计数(饱和到 8'hFF，避免溢出回卷)。
                    if (reject_streak != 8'hFF) begin
                        reject_streak <= reject_streak + 8'd1;
                    end

                    // 达到连续拒绝阈值后拉高 quality_bad。
                    // 注意: 这里用 (reject_streak + 1) 评估“本次拒绝之后”的计数值。
                    if ((reject_streak + 8'd1) >= MAX_REJECT_STREAK) begin
                        quality_bad <= 1'b1;
                    end
                end
            end
        end
    end

endmodule
