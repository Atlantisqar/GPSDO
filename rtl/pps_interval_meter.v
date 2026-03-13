`timescale 1ns/1ps

/*
模块名称: pps_interval_meter

设计目的:
1) 将异步输入的 GPS 1PPS 信号安全同步到系统时钟域。
2) 测量相邻两次 PPS 上升沿的间隔 tick 数，并给出有效脉冲。
3) 维护“期望秒长 expected_ticks”，据此判断 PPS 是否仍然存活(gps_pps_alive)。
4) 当发生 miss(超出允许到达窗口)时，丢弃旧参考并等待重新捕获。

典型时基:
- 若 clk=100MHz，则 1 tick=10ns，理想 1 秒约为 100,000,000 tick。
- 本模块输出的 interval_ticks 即“上一秒实际 tick 长度测量值”。
*/
module pps_interval_meter #(
    // 在 expected_valid=0 的阶段，alive 判定使用的粗超时窗口(单位: tick)。
    // 例如 100MHz 下 100,000,000 约等于 1 秒。
    parameter [31:0] PPS_TIMEOUT_CLKS   = 32'd100000000,
    // expected_ticks 的复位初值。仅作初始化占位，真正参与严格 alive 判定前
    // 需要 expected_valid 被置 1。
    parameter [31:0] INIT_EXPECTED_TICKS = 32'd100000000,
    // 严格跟踪阶段的迟到容差窗口(单位: tick)。
    // miss_deadline = expected_ticks + MISS_WINDOW_CLKS
    parameter [31:0] MISS_WINDOW_CLKS    = 32'd10,          // 100ns @100MHz
    // expected_ticks 追踪速度: 每次只修正 |error| / 2^EXPECT_IIR_SHIFT。
    // 值越大越稳但越慢，值越小越灵敏但更容易跟随噪声。
    parameter integer EXPECT_IIR_SHIFT   = 3
)(
    input  wire       clk,
    input  wire       rst,
    // 异步 PPS 输入(不与 clk 对齐)。
    input  wire       gps_pps_async,
    // 来自上层的“GPS 数据有效”使能。失效时本模块会清掉跟踪参考状态。
    input  wire       gps_valid_en,
    // 同步到 clk 域后的 PPS 上升沿单拍脉冲。
    output wire       gps_pps_rise,
    // 测得的相邻 PPS 间隔(单位: tick)。
    output reg [31:0] interval_ticks,
    // interval_ticks 有效指示，单拍脉冲。
    output reg        interval_valid,
    // PPS 存活指示: 1=认为仍在窗口内，0=认为丢失/失效。
    output wire       gps_pps_alive
);

    // 三级同步链:
    // - 主要目的是降低异步输入造成的亚稳态传播风险。
    // - 同时利用 ff2 与 ff3 比较得到上升沿单拍。
    reg pps_ff1;
    reg pps_ff2;
    reg pps_ff3;

    // sec_counter:
    // 从“上一个 PPS 边沿后”开始累加，到“当前 PPS 边沿到来”时输出为 interval_ticks。
    // 本质是秒长测量计数器。
    reg [31:0] sec_counter;
    // since_last_edge:
    // 距离最近一次 PPS 边沿已过去多少 tick，用于 alive/miss 判定。
    // 与 sec_counter 的区别: sec_counter用于“测量周期并在边沿处清零”，
    // since_last_edge更强调“距离最近边沿的年龄”，用于超窗判断。
    reg [31:0] since_last_edge;
    // expected_ticks:
    // 期望秒长(单位 tick)。每次得到新测量后，按小步长向测量值靠拢。
    reg [31:0] expected_ticks;
    // expected_valid:
    // 期望值是否已建立。为 0 时表示尚处于粗判定/重捕获阶段。
    reg        expected_valid;
    // miss_latched:
    // 一旦判定 miss 就锁存为 1，直到下一次真实 PPS 边沿到来再清零。
    // 用于让上层明确看到“曾经错过应到达窗口”。
    reg        miss_latched;
    // prev_valid_edge_seen:
    // 是否已经见过一个有效边沿。因为周期测量至少需要两个边沿，
    // 所以第一次边沿仅用于建参考，不输出 interval_valid。
    reg        prev_valid_edge_seen;

    // miss 截止点 = 期望秒长 + 容差窗口。
    // 扩到 33 位相加，避免 32 位加法溢出影响比较。
    wire [32:0] miss_deadline = {1'b0, expected_ticks} + {1'b0, MISS_WINDOW_CLKS};

    // 严格窗口超时判定:
    // 仅 expected_valid=1 时才启用，否则不进行严格 miss 判定。
    wire        miss_window_expired = expected_valid && ({1'b0, since_last_edge} > miss_deadline);

    // 当前测量值与期望值的绝对误差。
    wire [31:0] sec_abs_diff  = (sec_counter >= expected_ticks) ?
                                (sec_counter - expected_ticks) :
                                (expected_ticks - sec_counter);

    // IIR 修正步长: |error| / 2^EXPECT_IIR_SHIFT。
    wire [31:0] sec_step      = sec_abs_diff >> EXPECT_IIR_SHIFT;

    // 保底步长=1，避免误差很小时完全不更新 expected_ticks。
    wire [31:0] sec_step_safe = (sec_step == 32'd0) ? 32'd1 : sec_step;

    // 在 clk 域中生成上升沿脉冲(单拍)。
    assign gps_pps_rise = pps_ff2 & ~pps_ff3;

    // alive 判定策略:
    // 1) miss_latched=1 时，直接判 dead。
    // 2) expected_valid=1 时，使用严格窗口:
    //    since_last_edge <= expected_ticks + MISS_WINDOW_CLKS
    // 3) expected_valid=0 时，使用粗超时窗口:
    //    since_last_edge < PPS_TIMEOUT_CLKS
    assign gps_pps_alive = !miss_latched &&
                           (expected_valid ?
                           ({1'b0, since_last_edge} <= miss_deadline) :
                           ({1'b0, since_last_edge} < {1'b0, PPS_TIMEOUT_CLKS}));

    always @(posedge clk) begin
        if (rst) begin
            // 复位: 清同步链/计数器/状态机。
            pps_ff1              <= 1'b0;
            pps_ff2              <= 1'b0;
            pps_ff3              <= 1'b0;
            sec_counter          <= 32'd0;
            since_last_edge      <= 32'd0;
            expected_ticks       <= INIT_EXPECTED_TICKS;
            expected_valid       <= 1'b0;
            miss_latched         <= 1'b0;
            prev_valid_edge_seen <= 1'b0;
            interval_ticks       <= 32'd0;
            interval_valid       <= 1'b0;
        end else begin
            // 异步 PPS 三拍同步。
            pps_ff1 <= gps_pps_async;
            pps_ff2 <= pps_ff1;
            pps_ff3 <= pps_ff2;

            // 默认拉低，只有在检测到“完成一次有效周期测量”时才打一拍。
            interval_valid <= 1'b0;

            // 周期计数器自增，饱和保护。
            if (sec_counter != 32'hFFFF_FFFF) begin
                sec_counter <= sec_counter + 32'd1;
            end

            // 边沿年龄计数器自增，饱和保护。
            if (since_last_edge != 32'hFFFF_FFFF) begin
                since_last_edge <= since_last_edge + 32'd1;
            end

            // GPS 上层有效标志无效时:
            // - 清掉“已看到前一个有效边沿”标记
            // - 清 expected_valid，回到粗判定
            // - 清 miss_latched
            if (!gps_valid_en) begin
                prev_valid_edge_seen <= 1'b0;
                expected_valid       <= 1'b0;
                miss_latched         <= 1'b0;
            end

            if (miss_window_expired) begin
                // 严格窗口超时，视为 miss:
                // - 丢弃当前参考，等待重捕获
                // - 置 miss_latched，alive 将变为 0
                prev_valid_edge_seen <= 1'b0;
                expected_valid       <= 1'b0;
                miss_latched         <= 1'b1;
            end

            if (gps_pps_rise) begin
                // 任何 PPS 边沿到来，边沿年龄归零。
                since_last_edge <= 32'd0;

                // 边沿到来时清除 miss_latched，表示“重新看到 PPS”。
                if (miss_latched) begin
                    miss_latched <= 1'b0;
                end

                // 只有“GPS 有效”且“当前拍未判定 miss”时，才认为这次边沿可用于测量。
                if (gps_valid_en && !miss_window_expired) begin
                    if (prev_valid_edge_seen) begin
                        // 这是“第二个及以后”的有效边沿:
                        // 输出上一周期测量值，并打一拍有效脉冲。
                        interval_ticks <= sec_counter;
                        interval_valid <= 1'b1;

                        if (!expected_valid) begin
                            // 第一次建立 expected_ticks:
                            // 直接用当前测量值初始化期望周期。
                            expected_ticks <= sec_counter;
                            expected_valid <= 1'b1;
                        end else if (sec_counter >= expected_ticks) begin
                            // 当前测量偏大: 期望值向上小步修正。
                            expected_ticks <= expected_ticks + sec_step_safe;
                        end else if (expected_ticks > sec_step_safe) begin
                            // 当前测量偏小: 期望值向下小步修正，并防止无符号下溢。
                            expected_ticks <= expected_ticks - sec_step_safe;
                        end else begin
                            // 极端保护: 防止 expected_ticks 走到 0。
                            expected_ticks <= 32'd1;
                        end
                    end

                    // 记录“已看见至少一个有效边沿”。
                    prev_valid_edge_seen <= 1'b1;
                end else begin
                    // 当前边沿不满足有效条件:
                    // 取消“前一有效边沿”记忆，expected_valid 也清零，等待重新捕获。
                    prev_valid_edge_seen <= 1'b0;
                    expected_valid       <= 1'b0;
                end

                // 每次边沿到来都重置 sec_counter，开始测下一个周期。
                sec_counter <= 32'd0;
            end
        end
    end

endmodule
