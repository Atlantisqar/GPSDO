`timescale 1ns/1ps

/*
模块名称: nmea_rmc_parser
功能概述:
1) 从 UART 字节流中只提取 RMC 语句的状态字段(A/V)。
2) 输出 gps_valid:
   - 'A' -> gps_valid=1，表示定位/授时有效
   - 'V' -> gps_valid=0，表示无效

为什么选 RMC:
1) RMC 报文几乎所有 GPS 模块都会输出。
2) 包含状态位，足够用于“是否进入测量/保持模式”的控制。

实现策略:
1) 采用轻量级字符状态机，不做完整 NMEA 校验和解析，节省资源。
2) 仅匹配 "$GxRMC,..." 格式:
   - x 可以是 P/N/L/B 等 talker 的第二个字符(例如 GPRMC/GNRMC)。
3) 当接收到 '$' 时随时重启匹配，增强抗异常能力。

后续扩展建议:
1) 若要提高鲁棒性，可增加 '*' 后两位校验和验证。
2) 若要限制只接收 GPRMC，可把 ST_ID1/ST_ID2 改为固定 'G'+'P'。
*/
module nmea_rmc_parser (
    input  wire      clk,
    input  wire      rst,       // 同步高电平复位
    input  wire [7:0] byte_data,
    input  wire      byte_valid,
    output reg       gps_valid
);

    localparam [3:0] ST_IDLE      = 4'd0;
    localparam [3:0] ST_ID1       = 4'd1;
    localparam [3:0] ST_ID2       = 4'd2;
    localparam [3:0] ST_R         = 4'd3;
    localparam [3:0] ST_M         = 4'd4;
    localparam [3:0] ST_C         = 4'd5;
    localparam [3:0] ST_COMMA     = 4'd6;
    localparam [3:0] ST_SKIP_TIME = 4'd7;
    localparam [3:0] ST_STATUS    = 4'd8;

    reg [3:0] state;

    // 判断是否为大写英文字母 A~Z
    // 用于匹配 talker ID 的两个字符，例如 "GP" 或 "GN"。
    function is_ascii_upper;
        input [7:0] c;
        begin
            is_ascii_upper = (c >= 8'h41 && c <= 8'h5A);
        end
    endfunction

    // 仅解析 RMC 语句中的状态字段:
    // $GxRMC,hhmmss.ss,A/V,...
    //                ^ 第2个字段, A=有效, V=无效
    always @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            gps_valid  <= 1'b0;
        end else if (byte_valid) begin
            // 任意时刻遇到 '$' 代表新语句开始，直接重启匹配
            if (byte_data == 8'h24) begin
                state <= ST_ID1;
            end else begin
                case (state)
                    ST_IDLE: begin
                        // 空闲态: 等待 '$'，其余字符忽略
                        state <= ST_IDLE;
                    end

                    ST_ID1: begin
                        // '$' 后第1个 talker 字符
                        if (is_ascii_upper(byte_data)) begin
                            state <= ST_ID2;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_ID2: begin
                        // '$' 后第2个 talker 字符
                        if (is_ascii_upper(byte_data)) begin
                            state <= ST_R;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_R: begin
                        // 匹配 "RMC" 第1个字符 'R'
                        if (byte_data == 8'h52) begin // 'R'
                            state <= ST_M;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_M: begin
                        // 匹配 "RMC" 第2个字符 'M'
                        if (byte_data == 8'h4D) begin // 'M'
                            state <= ST_C;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_C: begin
                        // 匹配 "RMC" 第3个字符 'C'
                        if (byte_data == 8'h43) begin // 'C'
                            state <= ST_COMMA;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_COMMA: begin
                        // "RMC" 后应紧跟 ','，否则放弃本次匹配
                        if (byte_data == 8'h2C) begin // ','
                            state <= ST_SKIP_TIME;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end

                    ST_SKIP_TIME: begin
                        // 第1字段是 UTC 时间，持续跳过直到遇到逗号
                        // 示例: 092204.999
                        if (byte_data == 8'h2C) begin
                            state <= ST_STATUS;
                        end
                    end

                    ST_STATUS: begin
                        // 只在此处更新 gps_valid，避免其它字段干扰
                        if (byte_data == 8'h41) begin // 'A'
                            gps_valid <= 1'b1;
                        end else if (byte_data == 8'h56) begin // 'V'
                            gps_valid <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end

endmodule
