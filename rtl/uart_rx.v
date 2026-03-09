`timescale 1ns/1ps

/*
模块名称: uart_rx
功能概述:
1) 在 clk 时钟域内接收一路 UART 串口数据(8N1格式)。
2) 每收到 1 字节数据，输出 data，并拉高 data_valid 1 个 clk 周期。

参数说明(可调):
1) CLK_HZ
   - 含义: FPGA 系统时钟频率(Hz)。
   - 典型值: 100_000_000 (PLL c0 系统时钟)。
   - 影响: 决定每个波特位对应多少个 clk 周期。
2) BAUD
   - 含义: UART 波特率。
   - 典型值: 115200 (多数 GPS NMEA 默认值)。
   - 调大: 吞吐提升，但对采样误差和时钟误差更敏感。
   - 调小: 抗误差更强，但一帧报文接收更慢。

实现要点:
1) rx 是异步输入，先做 2 级同步，降低亚稳态传播风险。
2) 起始位在半位处再次确认，减少毛刺误触发。
3) 数据位在每个位周期末采样一次，共采样8位。
*/
module uart_rx #(
    parameter integer CLK_HZ = 100000000,
    parameter integer BAUD   = 115200
)(
    input  wire      clk,
    input  wire      rst,       // 同步高电平复位
    input  wire      rx,
    output reg [7:0] data,
    output reg       data_valid
);

    // 每个 UART bit 占用的 clk 周期数。
    // 注意: 这里是整数除法，若 CLK_HZ 与 BAUD 不能整除，会产生少量定时误差。
    localparam integer CLKS_PER_BIT = CLK_HZ / BAUD;

    localparam [1:0] ST_IDLE  = 2'd0;
    localparam [1:0] ST_START = 2'd1;
    localparam [1:0] ST_DATA  = 2'd2;
    localparam [1:0] ST_STOP  = 2'd3;

    reg       rx_ff1;
    reg       rx_ff2;
    reg [1:0] state;
    reg [15:0] clk_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;

    // UART RX 异步输入二级同步:
    // rx_ff2 是后续状态机使用的稳定版本。
    always @(posedge clk) begin
        if (rst) begin
            rx_ff1 <= 1'b1;
            rx_ff2 <= 1'b1;
        end else begin
            rx_ff1 <= rx;
            rx_ff2 <= rx_ff1;
        end
    end

    // 8N1 接收状态机
    // ST_IDLE : 等待起始位(低电平)
    // ST_START: 起始位半位确认，防止噪声误触发
    // ST_DATA : 采样 8 个数据位(LSB first)
    // ST_STOP : 等待停止位结束，并输出 data_valid
    always @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            clk_cnt    <= 16'd0;
            bit_idx    <= 3'd0;
            shift_reg  <= 8'd0;
            data       <= 8'd0;
            data_valid <= 1'b0;
        end else begin
            data_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    clk_cnt <= 16'd0;
                    bit_idx <= 3'd0;
                    // UART 空闲线为高，检测到低电平意味着可能是起始位
                    if (rx_ff2 == 1'b0) begin
                        state <= ST_START;
                    end
                end

                ST_START: begin
                    // 在半个 bit 位置确认起始位仍然为低，若不是则判定为毛刺
                    if (clk_cnt == (CLKS_PER_BIT / 2)) begin
                        if (rx_ff2 == 1'b0) begin
                            clk_cnt <= 16'd0;
                            state   <= ST_DATA;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    // 每经过 1 bit 周期采样一位
                    if (clk_cnt == (CLKS_PER_BIT - 1)) begin
                        clk_cnt <= 16'd0;
                        shift_reg[bit_idx] <= rx_ff2;
                        if (bit_idx == 3'd7) begin
                            bit_idx <= 3'd0;
                            state   <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    // 停止位结束，给出 1clk 宽度 data_valid 脉冲
                    if (clk_cnt == (CLKS_PER_BIT - 1)) begin
                        state      <= ST_IDLE;
                        clk_cnt    <= 16'd0;
                        data       <= shift_reg;
                        data_valid <= 1'b1;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
