`timescale 1ns/1ps

module gpsdo_top (
    input  wire CLK_10M,
    input  wire RST,
    input  wire UART_GPS_RX,
    output wire UART_GPS_TX,
    input  wire GPS_PPS_F,
    output wire LED1,
    output wire LED2,
    output wire SMA_SEND
);

    localparam [31:0] INIT_TICKS_DEFAULT = 32'h05F5E0FB;

    wire clk_sys;
    wire pll_locked;
    reg  [2:0] rst_sync_ff;
    wire rst_sys;
    wire rst_req;

    wire [7:0] uart_byte;
    wire       uart_byte_valid;
    wire       gps_valid;

    wire [31:0] interval_ticks_raw;
    wire        interval_valid_raw;
    wire [31:0] interval_ticks;
    wire        interval_valid;
    wire        gps_pps_rise;
    wire        gps_pps_alive;
    wire        quality_bad;
    wire [7:0]  reject_streak;

    wire [47:0] nominal_ticks_q;
    wire        nominal_valid;
    wire        filter_locked;

    wire holdover_en;
    wire sync_to_gps;
    wire hard_sync_en;
    wire locked_once_seen;
    wire local_sec_tick;
    wire [1:0] state_code;
    wire track_mode;

    assign UART_GPS_TX = 1'b1;
    assign track_mode  = (state_code == 2'd2);
    assign rst_sys     = rst_sync_ff[2];
    assign rst_req     = ~RST;

    pll u_pll (
        .areset(rst_req),
        .inclk0(CLK_10M),
        .c0(clk_sys),
        .locked(pll_locked)
    );

    always @(posedge clk_sys or posedge rst_req) begin
        if (rst_req) begin
            rst_sync_ff <= 3'b111;
        end else if (!pll_locked) begin
            rst_sync_ff <= 3'b111;
        end else begin
            rst_sync_ff <= {rst_sync_ff[1:0], 1'b0};
        end
    end

    uart_rx #(             
        .CLK_HZ(100000000),
        .BAUD(115200)
    ) u_uart_rx (
        .clk(clk_sys),
        .rst(rst_sys),
        .rx(UART_GPS_RX),
        .data(uart_byte),
        .data_valid(uart_byte_valid)
    );

    nmea_rmc_parser u_nmea_rmc_parser (
        .clk(clk_sys),
        .rst(rst_sys),
        .byte_data(uart_byte),
        .byte_valid(uart_byte_valid),
        .gps_valid(gps_valid)
    );

    pps_interval_meter #(
        .PPS_TIMEOUT_CLKS(32'd100000000),
        .INIT_EXPECTED_TICKS(INIT_TICKS_DEFAULT),
        .MISS_WINDOW_CLKS(32'd5),
        .EXPECT_IIR_SHIFT(3)
    ) u_pps_interval_meter (
        .clk(clk_sys),
        .rst(rst_sys),
        .gps_pps_async(GPS_PPS_F),
        .gps_valid_en(gps_valid),
        .gps_pps_rise(gps_pps_rise),
        .interval_ticks(interval_ticks_raw),
        .interval_valid(interval_valid_raw),
        .gps_pps_alive(gps_pps_alive)
    );

    pps_quality_gate #(
        .INIT_TICKS(INIT_TICKS_DEFAULT),
        .THR_ACQ_TICKS(32'd2000),
        .THR_TRACK_TICKS(32'd160),
        .REF_IIR_SHIFT(4),
        .MAX_REJECT_STREAK(4)
    ) u_pps_quality_gate (
        .clk(clk_sys),
        .rst(rst_sys),
        .raw_ticks(interval_ticks_raw),
        .raw_valid(interval_valid_raw),
        .track_mode(track_mode),
        .filt_ticks(interval_ticks),
        .filt_valid(interval_valid),
        .reject_pulse(),
        .quality_bad(quality_bad),
        .reject_streak(reject_streak)
    );

    tick_smoother #(
        .FRAC_BITS(16),
        .AVG_SHIFT(3),
        .IIR_SHIFT(6),
        .DRIFT_IIR_SHIFT(5),
        .LOCK_UPDATES(16),
        .INIT_TICKS(INIT_TICKS_DEFAULT)
    ) u_tick_smoother (
        .clk(clk_sys),
        .rst(rst_sys),
        .holdover_en(holdover_en),
        .holdover_step(local_sec_tick),
        .meas_ticks(interval_ticks),
        .meas_valid(interval_valid),
        .nominal_ticks_q(nominal_ticks_q),
        .nominal_valid(nominal_valid),
        .filter_locked(filter_locked),
        .drift_per_sec_q()
    );

    gpsdo_ctrl_fsm #(
        .CLK_HZ(100000000),
        .HOLD_RELOCK_VALID_EDGES(4)
    ) u_gpsdo_ctrl_fsm (
        .clk(clk_sys),
        .rst(rst_sys),
        .gps_valid(gps_valid),
        .gps_pps_alive(gps_pps_alive),
        .gps_pps_rise(gps_pps_rise),
        .filter_locked(filter_locked),
        .quality_bad(quality_bad),
        .holdover_en(holdover_en),
        .sync_to_gps(sync_to_gps),
        .hard_sync_en(hard_sync_en),
        .led1(LED1),
        .led2(LED2),
        .state_code(state_code),
        .locked_once_seen(locked_once_seen)
    );

    digital_pps_gen #(
        .FRAC_BITS(16),
        .PULSE_WIDTH_CLKS(10000000),
        .FIXED_DELAY_CLKS(20),
        .PHASE_SLEW_SHIFT(4),
        .PHASE_TRIM_IIR_SHIFT(2),
        .PHASE_TRIM_LIMIT(32'd20000),
        .INIT_TICKS(INIT_TICKS_DEFAULT)
    ) u_digital_pps_gen (
        .clk(clk_sys),
        .rst(rst_sys),
        .nominal_ticks_q(nominal_ticks_q),
        .nominal_valid(nominal_valid),
        .sync_to_gps(sync_to_gps),
        .hard_sync_en(hard_sync_en),
        .gps_pps_alive(gps_pps_alive),
        .gps_pps_rise(gps_pps_rise),
        .pps_out(SMA_SEND),
        .sec_tick(local_sec_tick),
        .current_target_ticks()
    );

endmodule
