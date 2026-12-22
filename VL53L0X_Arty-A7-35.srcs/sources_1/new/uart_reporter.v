`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: uart_reporter
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: Formats distance readings into ASCII strings ("Dist: 0245 mm [OK]\r\n")
//////////////////////////////////////////////////////////////////////////////////

module uart_reporter (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trigger,
    input  wire [19:0] bcd_dist,
    input  wire        out_of_range,
    input  wire        i2c_err,
    input  wire        cal_active,

    output reg         uart_start,
    output reg  [7:0]  uart_data,
    input  wire        uart_busy,
    input  wire        uart_done
);

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_SEND = 2'd1,
                     ST_WAIT = 2'd2;

    reg [1:0]  state;
    reg [4:0]  char_idx;
    reg [19:0] bcd_latched;
    reg        oor_latched;
    reg        err_latched;
    reg        cal_latched;

    wire [7:0] ascii_d3 = 8'h30 + {4'd0, bcd_latched[15:12]};
    wire [7:0] ascii_d2 = 8'h30 + {4'd0, bcd_latched[11:8]};
    wire [7:0] ascii_d1 = 8'h30 + {4'd0, bcd_latched[7:4]};
    wire [7:0] ascii_d0 = 8'h30 + {4'd0, bcd_latched[3:0]};

    localparam [4:0] MSG_LEN = 5'd21;

    reg [7:0] current_char;
    always @(*) begin
        if (err_latched) begin
            case (char_idx)
                5'd0:  current_char = "E";
                5'd1:  current_char = "r";
                5'd2:  current_char = "r";
                5'd3:  current_char = " ";
                5'd4:  current_char = ":";
                5'd5:  current_char = " ";
                5'd6:  current_char = "I";
                5'd7:  current_char = "2";
                5'd8:  current_char = "C";
                5'd9:  current_char = " ";
                5'd10: current_char = "N";
                5'd11: current_char = "A";
                5'd12: current_char = "C";
                5'd13: current_char = "K";
                5'd14: current_char = "/";
                5'd15: current_char = "T";
                5'd16: current_char = "O";
                5'd17: current_char = "!";
                5'd18: current_char = " ";
                5'd19: current_char = 8'h0D;
                5'd20: current_char = 8'h0A;
                default: current_char = " ";
            endcase
        end else begin
            case (char_idx)
                5'd0:  current_char = "D";
                5'd1:  current_char = "i";
                5'd2:  current_char = "s";
                5'd3:  current_char = "t";
                5'd4:  current_char = ":";
                5'd5:  current_char = " ";
                5'd6:  current_char = oor_latched ? "-" : ascii_d3;
                5'd7:  current_char = oor_latched ? "-" : ascii_d2;
                5'd8:  current_char = oor_latched ? "-" : ascii_d1;
                5'd9:  current_char = oor_latched ? "-" : ascii_d0;
                5'd10: current_char = " ";
                5'd11: current_char = "m";
                5'd12: current_char = "m";
                5'd13: current_char = " ";
                5'd14: current_char = "[";
                5'd15: current_char = cal_latched ? "C" : "O";
                5'd16: current_char = cal_latched ? "L" : (oor_latched ? "R" : "K");
                5'd17: current_char = "]";
                5'd18: current_char = " ";
                5'd19: current_char = 8'h0D;
                5'd20: current_char = 8'h0A;
                default: current_char = " ";
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            char_idx    <= 5'd0;
            bcd_latched <= 20'd0;
            oor_latched <= 1'b0;
            err_latched <= 1'b0;
            cal_latched <= 1'b0;
            uart_start  <= 1'b0;
            uart_data   <= 8'd0;
        end else begin
            uart_start <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (trigger) begin
                        bcd_latched <= bcd_dist;
                        oor_latched <= out_of_range;
                        err_latched <= i2c_err;
                        cal_latched <= cal_active;
                        char_idx    <= 5'd0;
                        state       <= ST_SEND;
                    end
                end

                ST_SEND: begin
                    if (!uart_busy) begin
                        uart_data  <= current_char;
                        uart_start <= 1'b1;
                        state      <= ST_WAIT;
                    end
                end

                ST_WAIT: begin
                    if (uart_done) begin
                        if (char_idx == MSG_LEN - 1) begin
                            state <= ST_IDLE;
                        end else begin
                            char_idx <= char_idx + 1'b1;
                            state    <= ST_SEND;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule