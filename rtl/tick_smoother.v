`timescale 1ns/1ps

module tick_smoother #(
    parameter integer FRAC_BITS               = 16,
    parameter integer AVG_SHIFT               = 3,
    parameter integer IIR_SHIFT               = 6,
    parameter integer LOCK_UPDATES            = 16,
    parameter integer DRIFT_IIR_SHIFT         = 5,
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

    localparam integer PAD_BITS = 64 - 32 - FRAC_BITS;
    localparam [63:0] INIT_Q64  = {{PAD_BITS{1'b0}}, INIT_TICKS, {FRAC_BITS{1'b0}}};
    localparam [AVG_SHIFT-1:0] AVG_LAST = {AVG_SHIFT{1'b1}};

    reg [32+AVG_SHIFT:0] boxcar_sum;
    reg [AVG_SHIFT-1:0]  boxcar_cnt;

    reg signed [63:0] nominal_q64;
    reg signed [63:0] drift_q64_per_sec;
    reg signed [63:0] prev_nominal_q64;
    reg               prev_nominal_valid;
    reg [15:0]        update_cnt;
    reg               holdover_d;

    wire [32+AVG_SHIFT:0] sum_plus_meas = boxcar_sum + meas_ticks;
    wire [31:0]           avg_ticks_next = sum_plus_meas >> AVG_SHIFT;

    wire signed [63:0] meas_q64_next = $signed({{PAD_BITS{1'b0}}, avg_ticks_next, {FRAC_BITS{1'b0}}});
    wire signed [63:0] err_q64_next  = meas_q64_next - nominal_q64;
    wire signed [63:0] nominal_next_q64 = nominal_q64 + (err_q64_next >>> IIR_SHIFT);

    wire signed [63:0] delta_nominal_q64 = nominal_next_q64 - prev_nominal_q64;
    wire signed [63:0] slope_inst_q64_per_sec = delta_nominal_q64 >>> AVG_SHIFT;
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
            holdover_d <= holdover_en;

            if (holdover_en && !holdover_d) begin
                boxcar_sum <= {(33+AVG_SHIFT){1'b0}};
                boxcar_cnt <= {AVG_SHIFT{1'b0}};
            end

            if (!holdover_en && holdover_d) begin
                prev_nominal_q64   <= nominal_q64;
                prev_nominal_valid <= 1'b1;
            end

            if (holdover_en && holdover_step) begin
                nominal_q64 <= nominal_q64 + drift_q64_per_sec;
            end

            if (meas_valid && !holdover_en) begin
                if (boxcar_cnt == AVG_LAST) begin
                    boxcar_sum <= {(33+AVG_SHIFT){1'b0}};
                    boxcar_cnt <= {AVG_SHIFT{1'b0}};

                    nominal_q64   <= nominal_next_q64;
                    nominal_valid <= 1'b1;

                    if (prev_nominal_valid) begin
                        drift_q64_per_sec <= drift_q64_per_sec + (slope_err_q64 >>> DRIFT_IIR_SHIFT);
                    end

                    prev_nominal_q64   <= nominal_next_q64;
                    prev_nominal_valid <= 1'b1;

                    if (update_cnt != 16'hFFFF) begin
                        update_cnt <= update_cnt + 16'd1;
                    end
                end else begin
                    boxcar_sum <= sum_plus_meas;
                    boxcar_cnt <= boxcar_cnt + 1'b1;
                end
            end
        end
    end

endmodule
