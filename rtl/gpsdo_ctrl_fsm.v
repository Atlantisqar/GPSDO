`timescale 1ns/1ps

module gpsdo_ctrl_fsm #(
    parameter integer CLK_HZ = 100000000,
    parameter integer HOLD_RELOCK_VALID_EDGES = 4
)(
    input  wire clk,
    input  wire rst,
    input  wire gps_valid,
    input  wire gps_pps_alive,
    input  wire gps_pps_rise,
    input  wire filter_locked,
    input  wire quality_bad,
    output reg  holdover_en,
    output reg  sync_to_gps,
    output reg  hard_sync_en,
    output reg  led1,
    output reg  led2,
    output wire [1:0] state_code,
    output wire locked_once_seen
);

    localparam [1:0] ST_COLD  = 2'd0;
    localparam [1:0] ST_MEAS  = 2'd1;
    localparam [1:0] ST_TRACK = 2'd2;
    localparam [1:0] ST_HOLD  = 2'd3;

    localparam [31:0] HOLD_BLINK_HALF_CLKS = (CLK_HZ / 4); // 2Hz blink

    reg [1:0]  state;
    reg        locked_once_r;
    reg [31:0] hold_blink_cnt;
    reg        hold_led2_r;
    reg [15:0] hold_relock_cnt;
    wire       gps_ok;

    assign gps_ok = gps_valid && gps_pps_alive && !quality_bad;

    assign state_code        = state;
    assign locked_once_seen  = locked_once_r;

    always @(posedge clk) begin
        if (rst) begin
            state          <= ST_COLD;
            locked_once_r  <= 1'b0;
            hold_relock_cnt <= 16'd0;
        end else begin
            case (state)
                ST_COLD: begin
                    hold_relock_cnt <= 16'd0;
                    if (gps_valid && gps_pps_alive) begin
                        state <= ST_MEAS;
                    end
                end

                ST_MEAS: begin
                    hold_relock_cnt <= 16'd0;
                    if (!gps_valid || !gps_pps_alive || quality_bad) begin
                        if (locked_once_r) begin
                            state <= ST_HOLD;
                        end else begin
                            state <= ST_COLD;
                        end
                    end else if (filter_locked) begin
                        state         <= ST_TRACK;
                        locked_once_r <= 1'b1;
                    end
                end

                ST_TRACK: begin
                    hold_relock_cnt <= 16'd0;
                    if (!gps_valid || !gps_pps_alive || quality_bad) begin
                        state <= ST_HOLD;
                    end
                end

                ST_HOLD: begin
                    if (HOLD_RELOCK_VALID_EDGES <= 1) begin
                        if (gps_ok) begin
                            hold_relock_cnt <= 16'd0;
                            state <= ST_MEAS;
                        end else begin
                            hold_relock_cnt <= 16'd0;
                        end
                    end else if (!gps_ok) begin
                        hold_relock_cnt <= 16'd0;
                    end else if (gps_pps_rise) begin
                        if (hold_relock_cnt >= (HOLD_RELOCK_VALID_EDGES - 1)) begin
                            hold_relock_cnt <= 16'd0;
                            state <= ST_MEAS;
                        end else begin
                            hold_relock_cnt <= hold_relock_cnt + 16'd1;
                        end
                    end
                end

                default: begin
                    state <= ST_COLD;
                    hold_relock_cnt <= 16'd0;
                end
            endcase
        end
    end

    // Active-low LED2 blink in holdover: 2 flashes per second.
    always @(posedge clk) begin
        if (rst) begin
            hold_blink_cnt <= 32'd0;
            hold_led2_r    <= 1'b1;
        end else if (state == ST_HOLD) begin
            if (HOLD_BLINK_HALF_CLKS <= 1) begin
                hold_led2_r <= ~hold_led2_r;
            end else if (hold_blink_cnt >= (HOLD_BLINK_HALF_CLKS - 1)) begin
                hold_blink_cnt <= 32'd0;
                hold_led2_r    <= ~hold_led2_r;
            end else begin
                hold_blink_cnt <= hold_blink_cnt + 32'd1;
            end
        end else begin
            hold_blink_cnt <= 32'd0;
            hold_led2_r    <= 1'b1;
        end
    end

    always @(*) begin
        holdover_en  = 1'b0;
        sync_to_gps  = 1'b0;
        hard_sync_en = 1'b0;

        led1 = !gps_ok;
        led2 = !(state == ST_TRACK);

        case (state)
            ST_MEAS: begin
                sync_to_gps  = 1'b1;
                hard_sync_en = !locked_once_r;
            end

            ST_TRACK: begin
                sync_to_gps = 1'b1;
                hard_sync_en = 1'b1;
            end

            ST_HOLD: begin
                holdover_en = 1'b1;
                led2        = hold_led2_r;
            end

            default: begin
            end
        endcase
    end

endmodule
