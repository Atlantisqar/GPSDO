`timescale 1ns/1ps

module digital_pps_gen #(
    parameter integer FRAC_BITS            = 16,
    parameter integer PULSE_WIDTH_CLKS     = 100000,
    parameter integer FIXED_DELAY_CLKS     = 20,    // 200ns @100MHz
    parameter integer PHASE_SLEW_SHIFT     = 4,
    parameter integer PHASE_TRIM_IIR_SHIFT = 2,
    parameter [31:0] PHASE_TRIM_LIMIT      = 32'd20000,
    parameter [31:0] INIT_TICKS            = 32'd100000000
)(
    input  wire              clk,
    input  wire              rst,
    input  wire [47:0]       nominal_ticks_q,
    input  wire              nominal_valid,
    input  wire              sync_to_gps,
    input  wire              hard_sync_en,
    input  wire              gps_pps_alive,
    input  wire              gps_pps_rise,
    output reg               pps_out,
    output reg               sec_tick,
    output reg [31:0]        current_target_ticks
);

    reg [31:0] tick_counter;
    reg [31:0] pulse_cnt;
    reg [FRAC_BITS-1:0] frac_acc;
    reg signed [32:0] phase_trim_s;
    reg        delay_pending;
    reg [15:0] delay_cnt;

    wire [31:0] nominal_int;
    wire [FRAC_BITS-1:0] nominal_frac;
    assign nominal_int  = nominal_ticks_q[FRAC_BITS + 31 : FRAC_BITS];
    assign nominal_frac = nominal_ticks_q[FRAC_BITS-1:0];

    wire [31:0] period_int_sel;
    wire [FRAC_BITS-1:0] period_frac_sel;
    assign period_int_sel  = nominal_valid ? nominal_int  : INIT_TICKS;
    assign period_frac_sel = nominal_valid ? nominal_frac : {FRAC_BITS{1'b0}};

    wire [31:0] period_int_clamped;
    assign period_int_clamped = (period_int_sel == 32'd0) ? 32'd1 : period_int_sel;

    wire [FRAC_BITS:0] frac_sum_next;
    assign frac_sum_next = {1'b0, frac_acc} + {1'b0, period_frac_sel};

    wire [31:0] period_base_ticks;
    assign period_base_ticks = frac_sum_next[FRAC_BITS] ? (period_int_clamped + 32'd1) : period_int_clamped;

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

    // Keep phase loop in negative feedback direction.
    wire signed [32:0] trim_raw_s;
    assign trim_raw_s = (phase_err_ticks_s >>> PHASE_SLEW_SHIFT);

    wire signed [32:0] trim_limit_pos_s;
    wire signed [32:0] trim_limit_neg_s;
    wire signed [32:0] trim_clamped_s;
    assign trim_limit_pos_s = $signed({1'b0, PHASE_TRIM_LIMIT});
    assign trim_limit_neg_s = -$signed({1'b0, PHASE_TRIM_LIMIT});
    assign trim_clamped_s = (trim_raw_s > trim_limit_pos_s) ? trim_limit_pos_s :
                            (trim_raw_s < trim_limit_neg_s) ? trim_limit_neg_s :
                            trim_raw_s;

    wire signed [32:0] trim_err_s;
    wire signed [32:0] trim_next_s;
    assign trim_err_s  = trim_clamped_s - phase_trim_s;
    assign trim_next_s = phase_trim_s + (trim_err_s >>> PHASE_TRIM_IIR_SHIFT);

    wire signed [33:0] period_base_s;
    wire signed [33:0] phase_trim_ext_s;
    wire signed [33:0] period_with_trim_s;
    wire signed [33:0] period_max_s;
    wire [31:0] period_next_ticks;

    assign period_base_s      = $signed({2'b00, period_base_ticks});
    assign phase_trim_ext_s   = {phase_trim_s[32], phase_trim_s};
    assign period_with_trim_s = period_base_s + ((sync_to_gps && !hard_sync_en) ? phase_trim_ext_s : 34'sd0);
    assign period_max_s       = $signed({2'b00, 32'hFFFF_FFFF});

    assign period_next_ticks = (period_with_trim_s <= 34'sd1) ? 32'd1 :
                               (period_with_trim_s > period_max_s) ? 32'hFFFF_FFFF :
                               period_with_trim_s[31:0];

    always @(posedge clk) begin
        if (rst) begin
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
            sec_tick <= 1'b0;

            if (pulse_cnt != 32'd0) begin
                pulse_cnt <= pulse_cnt - 32'd1;
                pps_out   <= 1'b1;
            end else begin
                pps_out <= 1'b0;
            end

            if (!sync_to_gps) begin
                phase_trim_s <= 33'sd0;
            end else if (gps_pps_rise && !hard_sync_en) begin
                phase_trim_s <= trim_next_s;
            end

            // In hard-sync mode, schedule output edge at fixed delay after input PPS.
            if (!gps_delay_mode) begin
                delay_pending <= 1'b0;
                delay_cnt     <= 16'd0;
            end else if (gps_pps_rise) begin
                delay_pending <= 1'b1;
                if (FIXED_DELAY_CLKS <= 1) begin
                    delay_cnt <= 16'd1;
                end else begin
                    delay_cnt <= FIXED_DELAY_CLKS;
                end
            end else if (delay_pending) begin
                if (delay_cnt > 16'd1) begin
                    delay_cnt <= delay_cnt - 16'd1;
                end else begin
                    delay_pending <= 1'b0;
                    delay_cnt     <= 16'd0;
                end
            end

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
                tick_counter <= tick_counter + 32'd1;
            end
        end
    end

endmodule
