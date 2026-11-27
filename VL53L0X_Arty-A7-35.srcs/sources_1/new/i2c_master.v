`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: i2c_master
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: Synthesizable I2C Master Controller (Standard Mode 100 kHz @ 100 MHz clk)
//              Supports START, REPEATED START, WRITE (with ACK check), READ (with ACK/NACK), STOP.
//////////////////////////////////////////////////////////////////////////////////

module i2c_master #(
    parameter integer CLK_FREQ_HZ = 100_000_000,
    parameter integer I2C_FREQ_HZ = 100_000
)(
    input  wire       clk,
    input  wire       rst_n,

    // Control Interface
    input  wire       cmd_valid,     // Pulse/level to execute command when ready
    input  wire [2:0] cmd_type,      // 0:START, 1:WRITE, 2:READ, 3:STOP, 4:RESTART
    input  wire [7:0] tx_data,       // Byte to transmit during WRITE
    input  wire       ack_in,        // 0: Send ACK, 1: Send NACK during READ
    output reg  [7:0] rx_data,       // Byte received during READ
    output reg        ack_error,     // High if Slave NACKed a WRITE byte
    output reg        cmd_done,      // 1-clock pulse when command finishes
    output wire       busy,          // High while executing an I2C phase

    // Open-Drain I2C Physical Lines
    inout  wire       scl,
    inout  wire       sda
);

    // Command encodings
    localparam [2:0] CMD_START   = 3'd0,
                     CMD_WRITE   = 3'd1,
                     CMD_READ    = 3'd2,
                     CMD_STOP    = 3'd3,
                     CMD_RESTART = 3'd4;

    // Quarter-bit period tick generator (4 phases per SCL clock)
    localparam integer QUARTER_DIV = (CLK_FREQ_HZ / (I2C_FREQ_HZ * 4));
    localparam integer CNT_WIDTH   = $clog2(QUARTER_DIV + 1);

    reg [CNT_WIDTH-1:0] div_cnt;
    wire quarter_tick = (div_cnt == QUARTER_DIV - 1);

    // Open-drain output enables (1 = drive LOW, 0 = release High-Z)
    reg scl_oe;
    reg sda_oe;

    assign scl = scl_oe ? 1'b0 : 1'bz;
    assign sda = sda_oe ? 1'b0 : 1'bz;

    // Synchronize external SDA and SCL lines (supports clock stretching)
    reg [1:0] sda_sync;
    reg [1:0] scl_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_sync <= 2'b11;
            scl_sync <= 2'b11;
        end else begin
            sda_sync <= {sda_sync[0], (sda !== 1'b0)};
            scl_sync <= {scl_sync[0], (scl !== 1'b0)};
        end
    end
    wire sda_in = sda_sync[1];
    wire scl_in = scl_sync[1];

    // FSM states
    localparam [3:0] ST_IDLE      = 4'd0,
                     ST_START_1   = 4'd1,
                     ST_START_2   = 4'd2,
                     ST_WR_1      = 4'd3,
                     ST_WR_2      = 4'd4,
                     ST_WR_3      = 4'd5,
                     ST_WR_4      = 4'd6,
                     ST_RD_1      = 4'd7,
                     ST_RD_2      = 4'd8,
                     ST_RD_3      = 4'd9,
                     ST_RD_4      = 4'd10,
                     ST_STOP_1    = 4'd11,
                     ST_STOP_2    = 4'd12,
                     ST_STOP_3    = 4'd13,
                     ST_RESTART_1 = 4'd14;

    reg [3:0] state;
    reg [3:0] bit_cnt;      // Counts 0..7 for data bits, 8 for ACK bit
    reg [7:0] shift_reg;
    reg       ack_bit_reg;

    assign busy = (state != ST_IDLE);

    // Clock divider runs whenever FSM is active (pauses if slave stretches SCL)
    wire scl_stretched = (!scl_oe && !scl_in);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_cnt <= 0;
        end else if (state == ST_IDLE) begin
            div_cnt <= 0;
        end else if (!scl_stretched) begin
            if (quarter_tick)
                div_cnt <= 0;
            else
                div_cnt <= div_cnt + 1'b1;
        end
    end

    // Main I2C FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            scl_oe      <= 1'b0;
            sda_oe      <= 1'b0;
            bit_cnt     <= 4'd0;
            shift_reg   <= 8'd0;
            rx_data     <= 8'd0;
            ack_bit_reg <= 1'b0;
            ack_error   <= 1'b0;
            cmd_done    <= 1'b0;
        end else begin
            cmd_done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (cmd_valid) begin
                        case (cmd_type)
                            CMD_START: begin
                                scl_oe <= 1'b0; // Ensure SCL High
                                sda_oe <= 1'b0; // Ensure SDA High
                                state  <= ST_START_1;
                            end
                            CMD_RESTART: begin
                                scl_oe <= 1'b1; // SCL Low first
                                sda_oe <= 1'b0; // Release SDA High
                                state  <= ST_RESTART_1;
                            end
                            CMD_WRITE: begin
                                shift_reg <= tx_data;
                                bit_cnt   <= 4'd0;
                                scl_oe    <= 1'b1;
                                state     <= ST_WR_1;
                            end
                            CMD_READ: begin
                                shift_reg   <= 8'd0;
                                ack_bit_reg <= ack_in;
                                bit_cnt     <= 4'd0;
                                scl_oe      <= 1'b1;
                                sda_oe      <= 1'b0; // Release SDA for slave to drive
                                state       <= ST_RD_1;
                            end
                            CMD_STOP: begin
                                scl_oe <= 1'b1;
                                sda_oe <= 1'b1; // Pull SDA Low before releasing SCL
                                state  <= ST_STOP_1;
                            end
                            default: state <= ST_IDLE;
                        endcase
                    end
                end

                // Repeated START setup: release SCL high while SDA is high
                ST_RESTART_1: begin
                    if (quarter_tick) begin
                        scl_oe <= 1'b0; // SCL goes High
                        state  <= ST_START_1;
                    end
                end

                // START condition: pull SDA Low while SCL is High
                ST_START_1: begin
                    if (quarter_tick) begin
                        sda_oe <= 1'b1; // SDA goes Low -> START edge
                        state  <= ST_START_2;
                    end
                end
                ST_START_2: begin
                    if (quarter_tick) begin
                        scl_oe   <= 1'b1; // Pull SCL Low to prepare data transfer
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end
                end

                // WRITE 8 bits + 1 ACK read
                ST_WR_1: begin
                    if (bit_cnt < 4'd8)
                        sda_oe <= ~shift_reg[7]; // Drive Low if bit is 0, release if 1
                    else
                        sda_oe <= 1'b0;          // Release SDA for Slave ACK
                    if (quarter_tick) begin
                        scl_oe <= 1'b0;          // Release SCL High
                        state  <= ST_WR_2;
                    end
                end
                ST_WR_2: begin
                    if (quarter_tick) begin
                        if (bit_cnt == 4'd8) begin
                            ack_error <= sda_in; // 0 = ACK (good), 1 = NACK (error)
                        end
                        state <= ST_WR_3;
                    end
                end
                ST_WR_3: begin
                    if (quarter_tick) begin
                        scl_oe <= 1'b1;          // Pull SCL Low
                        state  <= ST_WR_4;
                    end
                end
                ST_WR_4: begin
                    if (quarter_tick) begin
                        if (bit_cnt == 4'd8) begin
                            cmd_done <= 1'b1;
                            state    <= ST_IDLE;
                        end else begin
                            shift_reg <= {shift_reg[6:0], 1'b0};
                            bit_cnt   <= bit_cnt + 1'b1;
                            state     <= ST_WR_1;
                        end
                    end
                end

                // READ 8 bits + 1 ACK/NACK write
                ST_RD_1: begin
                    if (bit_cnt < 4'd8)
                        sda_oe <= 1'b0;          // Release SDA for slave data
                    else
                        sda_oe <= ~ack_bit_reg;  // Drive 0 for ACK, release for NACK
                    if (quarter_tick) begin
                        scl_oe <= 1'b0;          // Release SCL High
                        state  <= ST_RD_2;
                    end
                end
                ST_RD_2: begin
                    if (quarter_tick) begin
                        if (bit_cnt < 4'd8) begin
                            shift_reg <= {shift_reg[6:0], sda_in};
                        end
                        state <= ST_RD_3;
                    end
                end
                ST_RD_3: begin
                    if (quarter_tick) begin
                        scl_oe <= 1'b1;          // Pull SCL Low
                        state  <= ST_RD_4;
                    end
                end
                ST_RD_4: begin
                    if (quarter_tick) begin
                        if (bit_cnt == 4'd8) begin
                            rx_data  <= shift_reg;
                            sda_oe   <= 1'b0;
                            cmd_done <= 1'b1;
                            state    <= ST_IDLE;
                        end else begin
                            bit_cnt <= bit_cnt + 1'b1;
                            state   <= ST_RD_1;
                        end
                    end
                end

                // STOP condition: release SCL High, then release SDA High
                ST_STOP_1: begin
                    if (quarter_tick) begin
                        scl_oe <= 1'b0; // Release SCL High
                        state  <= ST_STOP_2;
                    end
                end
                ST_STOP_2: begin
                    if (quarter_tick) begin
                        sda_oe <= 1'b0; // Release SDA High -> STOP edge
                        state  <= ST_STOP_3;
                    end
                end
                ST_STOP_3: begin
                    if (quarter_tick) begin
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule