`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: bin16_to_bcd
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: Synchronous 16-bit Binary to 5-digit BCD converter using
//              Double Dabble (Shift-and-Add-3) algorithm in 16 clock cycles.
//////////////////////////////////////////////////////////////////////////////////

module bin16_to_bcd (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [15:0] bin_in,
    output reg  [19:0] bcd_out,   // {ten_thousands, thousands, hundreds, tens, ones}
    output reg         done
);

    localparam [1:0] ST_IDLE  = 2'd0,
                     ST_SHIFT = 2'd1,
                     ST_DONE  = 2'd2;

    reg [1:0]  state;
    reg [4:0]  bit_idx;
    reg [35:0] shift_reg; // [35:16] = 5 BCD digits, [15:0] = binary input

    wire [3:0] d0 = (shift_reg[19:16] >= 4'd5) ? (shift_reg[19:16] + 4'd3) : shift_reg[19:16];
    wire [3:0] d1 = (shift_reg[23:20] >= 4'd5) ? (shift_reg[23:20] + 4'd3) : shift_reg[23:20];
    wire [3:0] d2 = (shift_reg[27:24] >= 4'd5) ? (shift_reg[27:24] + 4'd3) : shift_reg[27:24];
    wire [3:0] d3 = (shift_reg[31:28] >= 4'd5) ? (shift_reg[31:28] + 4'd3) : shift_reg[31:28];
    wire [3:0] d4 = (shift_reg[35:32] >= 4'd5) ? (shift_reg[35:32] + 4'd3) : shift_reg[35:32];
    wire [35:0] corrected = {d4, d3, d2, d1, d0, shift_reg[15:0]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            bit_idx   <= 5'd0;
            shift_reg <= 36'd0;
            bcd_out   <= 20'd0;
            done      <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        shift_reg <= {20'd0, bin_in};
                        bit_idx   <= 5'd0;
                        state     <= ST_SHIFT;
                    end
                end

                ST_SHIFT: begin
                    shift_reg <= {corrected[34:0], 1'b0};
                    if (bit_idx == 5'd15) begin
                        state <= ST_DONE;
                    end else begin
                        bit_idx <= bit_idx + 1'b1;
                    end
                end

                ST_DONE: begin
                    bcd_out <= shift_reg[35:16];
                    done    <= 1'b1;
                    state   <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule