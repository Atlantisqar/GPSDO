`timescale 1ns/1ps

module pps_interval_meter #(
    parameter [31:0] PPS_TIMEOUT_CLKS   = 32'd100000000,
    parameter [31:0] INIT_EXPECTED_TICKS = 32'd100000000,
    parameter [31:0] MISS_WINDOW_CLKS    = 32'd5,          // 50ns @100MHz
    parameter integer EXPECT_IIR_SHIFT   = 3
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       gps_pps_async,
    input  wire       gps_valid_en,
    output wire       gps_pps_rise,
    output reg [31:0] interval_ticks,
    output reg        interval_valid,
    output wire       gps_pps_alive
);

    reg pps_ff1;
    reg pps_ff2;
    reg pps_ff3;

    reg [31:0] sec_counter;
    reg [31:0] since_last_edge;
    reg [31:0] expected_ticks;
    reg        expected_valid;
    reg        miss_latched;
    reg        prev_valid_edge_seen;

    wire [32:0] miss_deadline = {1'b0, expected_ticks} + {1'b0, MISS_WINDOW_CLKS};
    wire        miss_window_expired = expected_valid && ({1'b0, since_last_edge} > miss_deadline);
    wire [31:0] sec_abs_diff  = (sec_counter >= expected_ticks) ?
                                (sec_counter - expected_ticks) :
                                (expected_ticks - sec_counter);
    wire [31:0] sec_step      = sec_abs_diff >> EXPECT_IIR_SHIFT;
    wire [31:0] sec_step_safe = (sec_step == 32'd0) ? 32'd1 : sec_step;

    assign gps_pps_rise = pps_ff2 & ~pps_ff3;

    // During tracking, use expected arrival + tolerance window as "alive" criterion.
    // During acquisition/fallback, use a coarse timeout.
    assign gps_pps_alive = !miss_latched &&
                           (expected_valid ?
                           ({1'b0, since_last_edge} <= miss_deadline) :
                           ({1'b0, since_last_edge} < {1'b0, PPS_TIMEOUT_CLKS}));

    always @(posedge clk) begin
        if (rst) begin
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
            pps_ff1 <= gps_pps_async;
            pps_ff2 <= pps_ff1;
            pps_ff3 <= pps_ff2;

            interval_valid <= 1'b0;

            if (sec_counter != 32'hFFFF_FFFF) begin
                sec_counter <= sec_counter + 32'd1;
            end

            if (since_last_edge != 32'hFFFF_FFFF) begin
                since_last_edge <= since_last_edge + 32'd1;
            end

            if (!gps_valid_en) begin
                prev_valid_edge_seen <= 1'b0;
                expected_valid       <= 1'b0;
                miss_latched         <= 1'b0;
            end

            if (miss_window_expired) begin
                // Miss detected: discard previous reference and re-acquire on new edges.
                prev_valid_edge_seen <= 1'b0;
                expected_valid       <= 1'b0;
                miss_latched         <= 1'b1;
            end

            if (gps_pps_rise) begin
                since_last_edge <= 32'd0;
                if (miss_latched) begin
                    miss_latched <= 1'b0;
                end

                if (gps_valid_en && !miss_window_expired) begin
                    if (prev_valid_edge_seen) begin
                        interval_ticks <= sec_counter;
                        interval_valid <= 1'b1;

                        if (!expected_valid) begin
                            expected_ticks <= sec_counter;
                            expected_valid <= 1'b1;
                        end else if (sec_counter >= expected_ticks) begin
                            expected_ticks <= expected_ticks + sec_step_safe;
                        end else if (expected_ticks > sec_step_safe) begin
                            expected_ticks <= expected_ticks - sec_step_safe;
                        end else begin
                            expected_ticks <= 32'd1;
                        end
                    end

                    prev_valid_edge_seen <= 1'b1;
                end else begin
                    prev_valid_edge_seen <= 1'b0;
                    expected_valid       <= 1'b0;
                end

                sec_counter <= 32'd0;
            end
        end
    end

endmodule
