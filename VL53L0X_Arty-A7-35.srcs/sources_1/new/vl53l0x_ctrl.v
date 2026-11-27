`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: vl53l0x_ctrl
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: High-level FSM controller for ST VL53L0X Time-of-Flight sensor.
//              1. Verifies Model ID register (0xC0 == 0xEE)
//              2. Initializes sensor registers for single-ranging mode
//              3. Triggers measurements (0x00 <= 0x01), polls status (0x13),
//                 reads 16-bit distance (0x1E:0x1F), and clears interrupt (0x0B <= 0x01)
//////////////////////////////////////////////////////////////////////////////////

module vl53l0x_ctrl #(
    parameter integer CLK_FREQ_HZ       = 100_000_000,
    parameter integer BOOT_DELAY_CLKS   = 200_000,     // 2 ms boot delay at 100 MHz
    parameter integer SAMPLE_DELAY_CLKS = 5_000_000,   // 50 ms measurement interval (20 Hz)
    parameter integer POLL_DELAY_CLKS   = 100_000,     // 1 ms polling interval
    parameter integer TIMEOUT_CLKS      = 15_000_000   // 150 ms timeout guard
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        hold_en,        // 1: Pause new measurements and hold last reading

    // Sensor Physical Control
    output reg         xshut_n,        // Active-low hardware shutdown (kept high)

    // Measurement Outputs
    output reg  [15:0] distance_mm,    // Measured distance in millimeters
    output reg         data_valid,     // 1-clock pulse when new measurement is ready
    output reg         sensor_ready,   // High after Model ID 0xEE verified & init done
    output reg         out_of_range,   // High when target is > 2000mm or invalid phase
    output reg         i2c_err,        // High if I2C NACK or timeout occurred

    // Interface to I2C Master
    output reg         i2c_cmd_valid,
    output reg  [2:0]  i2c_cmd_type,
    output reg  [7:0]  i2c_tx_data,
    output reg         i2c_ack_in,
    input  wire [7:0]  i2c_rx_data,
    input  wire        i2c_ack_error,
    input  wire        i2c_cmd_done,
    input  wire        i2c_busy
);

    // VL53L0X 7-bit I2C Address = 0x29
    localparam [7:0] VL53_ADDR_WR = 8'h52; // (0x29 << 1) | 0
    localparam [7:0] VL53_ADDR_RD = 8'h53; // (0x29 << 1) | 1

    // Key VL53L0X Registers
    localparam [7:0] REG_SYSRANGE_START          = 8'h00,
                     REG_SYSTEM_INTERRUPT_CONFIG = 8'h0A,
                     REG_SYSTEM_INTERRUPT_CLEAR  = 8'h0B,
                     REG_RESULT_INTERRUPT_STATUS = 8'h13,
                     REG_RESULT_RANGE_STATUS     = 8'h14,
                     REG_RESULT_RANGE_MM_MSB     = 8'h1E,
                     REG_RESULT_RANGE_MM_LSB     = 8'h1F,
                     REG_GPIO_HV_MUX_ACTIVE_HIGH = 8'h84,
                     REG_IDENTIFICATION_MODEL_ID = 8'hC0;

    // I2C Master Commands
    localparam [2:0] CMD_START   = 3'd0,
                     CMD_WRITE   = 3'd1,
                     CMD_READ    = 3'd2,
                     CMD_STOP    = 3'd3,
                     CMD_RESTART = 3'd4;

    // Transaction Sub-tasks
    localparam [1:0] OP_WRITE_REG   = 2'd0,
                     OP_READ_REG_1B = 2'd1,
                     OP_READ_REG_2B = 2'd2;

    // Main Controller States
    localparam [4:0] S_BOOT_WAIT    = 5'd0,
                     S_CHECK_ID     = 5'd1,
                     S_VERIFY_ID    = 5'd2,
                     S_INIT_STEP    = 5'd3,
                     S_TRIG_STEP    = 5'd4,
                     S_POLL_WAIT    = 5'd5,
                     S_POLL_READ    = 5'd6,
                     S_POLL_CHECK   = 5'd7,
                     S_READ_STATUS  = 5'd8,
                     S_SAVE_STATUS  = 5'd9,
                     S_READ_DIST    = 5'd10,
                     S_SAVE_DIST    = 5'd11,
                     S_CLEAR_INT    = 5'd12,
                     S_SAMPLE_WAIT  = 5'd13,
                     S_ERROR_WAIT   = 5'd14,
                     // Sub-FSM states for I2C register transactions
                     S_XFER_START   = 5'd16,
                     S_XFER_ADDR_W  = 5'd17,
                     S_XFER_REG     = 5'd18,
                     S_XFER_WDATA   = 5'd19,
                     S_XFER_RESTART = 5'd20,
                     S_XFER_ADDR_R  = 5'd21,
                     S_XFER_RDATA1  = 5'd22,
                     S_XFER_RDATA2  = 5'd23,
                     S_XFER_STOP    = 5'd24;

    reg [4:0]  state;
    reg [4:0]  ret_state;
    reg [1:0]  op_mode;
    reg [7:0]  target_reg;
    reg [7:0]  write_val;
    reg [7:0]  read_byte_0;
    reg [7:0]  read_byte_1;
    reg [7:0]  range_status_reg;
    reg [3:0]  step_idx;
    reg [31:0] timer_cnt;
    reg [31:0] timeout_cnt;

    task start_i2c_op;
        input [1:0] mode;
        input [7:0] reg_addr;
        input [7:0] wdata;
        input [4:0] next_st;
        begin
            op_mode    <= mode;
            target_reg <= reg_addr;
            write_val  <= wdata;
            ret_state  <= next_st;
            state      <= S_XFER_START;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= S_BOOT_WAIT;
            ret_state        <= S_BOOT_WAIT;
            op_mode          <= OP_WRITE_REG;
            target_reg       <= 8'd0;
            write_val        <= 8'd0;
            read_byte_0      <= 8'd0;
            read_byte_1      <= 8'd0;
            range_status_reg <= 8'd0;
            step_idx         <= 4'd0;
            timer_cnt        <= 32'd0;
            timeout_cnt      <= 32'd0;
            xshut_n          <= 1'b1;
            distance_mm      <= 16'd0;
            data_valid       <= 1'b0;
            sensor_ready     <= 1'b0;
            out_of_range     <= 1'b0;
            i2c_err          <= 1'b0;
            i2c_cmd_valid    <= 1'b0;
            i2c_cmd_type     <= CMD_START;
            i2c_tx_data      <= 8'd0;
            i2c_ack_in       <= 1'b0;
        end else begin
            data_valid    <= 1'b0;
            i2c_cmd_valid <= 1'b0;

            case (state)
                // 1. Power-on Boot Wait (2 ms)
                S_BOOT_WAIT: begin
                    xshut_n      <= 1'b1;
                    sensor_ready <= 1'b0;
                    if (timer_cnt >= BOOT_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        state     <= S_CHECK_ID;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

                // 2. Verify VL53L0X Model ID (Register 0xC0 == 0xEE)
                S_CHECK_ID: begin
                    start_i2c_op(OP_READ_REG_1B, REG_IDENTIFICATION_MODEL_ID, 8'h00, S_VERIFY_ID);
                end

                S_VERIFY_ID: begin
                    if (i2c_err || (read_byte_0 != 8'hEE)) begin
                        i2c_err   <= 1'b1;
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        i2c_err  <= 1'b0;
                        step_idx <= 4'd0;
                        state    <= S_INIT_STEP;
                    end
                end

                // 3. Configure VL53L0X Standard I2C & Interrupt Registers
                S_INIT_STEP: begin
                    case (step_idx)
                        4'd0: begin step_idx <= 4'd1; start_i2c_op(OP_WRITE_REG, 8'h88, 8'h00, S_INIT_STEP); end
                        4'd1: begin step_idx <= 4'd2; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h01, S_INIT_STEP); end
                        4'd2: begin step_idx <= 4'd3; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h01, S_INIT_STEP); end
                        4'd3: begin step_idx <= 4'd4; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h00, S_INIT_STEP); end
                        4'd4: begin step_idx <= 4'd5; start_i2c_op(OP_WRITE_REG, 8'h91, 8'h3C, S_INIT_STEP); end
                        4'd5: begin step_idx <= 4'd6; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h01, S_INIT_STEP); end
                        4'd6: begin step_idx <= 4'd7; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h00, S_INIT_STEP); end
                        4'd7: begin step_idx <= 4'd8; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h00, S_INIT_STEP); end
                        4'd8: begin step_idx <= 4'd9; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CONFIG, 8'h04, S_INIT_STEP); end
                        4'd9: begin step_idx <= 4'd10; start_i2c_op(OP_WRITE_REG, REG_GPIO_HV_MUX_ACTIVE_HIGH, 8'h10, S_INIT_STEP); end
                        4'd10: begin step_idx <= 4'd11; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CLEAR, 8'h01, S_INIT_STEP); end
                        default: begin
                            sensor_ready <= 1'b1;
                            step_idx     <= 4'd0;
                            state        <= S_TRIG_STEP;
                        end
                    endcase
                end

                // 4. Trigger Single Ranging Measurement
                S_TRIG_STEP: begin
                    if (hold_en) begin
                        state <= S_TRIG_STEP;
                    end else begin
                        case (step_idx)
                            4'd0: begin step_idx <= 4'd1; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h01, S_TRIG_STEP); end
                            4'd1: begin step_idx <= 4'd2; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h01, S_TRIG_STEP); end
                            4'd2: begin step_idx <= 4'd3; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h00, S_TRIG_STEP); end
                            4'd3: begin step_idx <= 4'd4; start_i2c_op(OP_WRITE_REG, 8'h91, 8'h3C, S_TRIG_STEP); end
                            4'd4: begin step_idx <= 4'd5; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h01, S_TRIG_STEP); end
                            4'd5: begin step_idx <= 4'd6; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h00, S_TRIG_STEP); end
                            4'd6: begin step_idx <= 4'd7; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h00, S_TRIG_STEP); end
                            4'd7: begin
                                step_idx    <= 4'd8;
                                timeout_cnt <= 32'd0;
                                timer_cnt   <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h01, S_POLL_WAIT);
                            end
                            default: step_idx <= 4'd0;
                        endcase
                    end
                end

                // 5. Poll RESULT_INTERRUPT_STATUS (0x13) until sample ready
                S_POLL_WAIT: begin
                    if (timeout_cnt >= TIMEOUT_CLKS) begin
                        i2c_err   <= 1'b1;
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (timer_cnt >= POLL_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        state     <= S_POLL_READ;
                    end else begin
                        timer_cnt   <= timer_cnt + 1'b1;
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                end

                S_POLL_READ: begin
                    start_i2c_op(OP_READ_REG_1B, REG_RESULT_INTERRUPT_STATUS, 8'h00, S_POLL_CHECK);
                end

                S_POLL_CHECK: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if ((read_byte_0 & 8'h07) != 8'h00) begin
                        state <= S_READ_STATUS;
                    end else begin
                        state <= S_POLL_WAIT;
                    end
                end

                // 6. Read Range Status (0x14) and 16-bit Distance (0x1E..0x1F)
                S_READ_STATUS: begin
                    start_i2c_op(OP_READ_REG_1B, REG_RESULT_RANGE_STATUS, 8'h00, S_SAVE_STATUS);
                end

                S_SAVE_STATUS: begin
                    range_status_reg <= read_byte_0;
                    state            <= S_READ_DIST;
                end

                S_READ_DIST: begin
                    start_i2c_op(OP_READ_REG_2B, REG_RESULT_RANGE_MM_MSB, 8'h00, S_SAVE_DIST);
                end

                S_SAVE_DIST: begin
                    distance_mm <= {read_byte_0, read_byte_1};
                    if (({read_byte_0, read_byte_1} >= 16'd2000) ||
                        ({read_byte_0, read_byte_1} == 16'd0) ||
                        (range_status_reg[7:3] != 5'd11 && range_status_reg[7:3] != 5'd0)) begin
                        out_of_range <= 1'b1;
                    end else begin
                        out_of_range <= 1'b0;
                    end
                    data_valid <= 1'b1;
                    state      <= S_CLEAR_INT;
                end

                // 7. Clear Interrupt (0x0B <= 0x01) & Wait Sample Period
                S_CLEAR_INT: begin
                    timer_cnt <= 32'd0;
                    start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CLEAR, 8'h01, S_SAMPLE_WAIT);
                end

                S_SAMPLE_WAIT: begin
                    if (timer_cnt >= SAMPLE_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        step_idx  <= 4'd0;
                        state     <= S_TRIG_STEP;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

                // 8. Error Recovery State
                S_ERROR_WAIT: begin
                    sensor_ready <= 1'b0;
                    if (timer_cnt >= SAMPLE_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        i2c_err   <= 1'b0;
                        state     <= S_CHECK_ID;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

                // Sub-FSM: Low-Level I2C Register Read / Write Sequences
                S_XFER_START: begin
                    if (!i2c_busy) begin
                        i2c_cmd_type  <= CMD_START;
                        i2c_cmd_valid <= 1'b1;
                        state         <= S_XFER_ADDR_W;
                    end
                end

                S_XFER_ADDR_W: begin
                    if (i2c_cmd_done) begin
                        i2c_cmd_type  <= CMD_WRITE;
                        i2c_tx_data   <= VL53_ADDR_WR;
                        i2c_cmd_valid <= 1'b1;
                        state         <= S_XFER_REG;
                    end
                end

                S_XFER_REG: begin
                    if (i2c_cmd_done) begin
                        if (i2c_ack_error) begin
                            i2c_err       <= 1'b1;
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end else begin
                            i2c_cmd_type  <= CMD_WRITE;
                            i2c_tx_data   <= target_reg;
                            i2c_cmd_valid <= 1'b1;
                            if (op_mode == OP_WRITE_REG)
                                state <= S_XFER_WDATA;
                            else
                                state <= S_XFER_RESTART;
                        end
                    end
                end

                S_XFER_WDATA: begin
                    if (i2c_cmd_done) begin
                        if (i2c_ack_error) begin
                            i2c_err       <= 1'b1;
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end else begin
                            i2c_cmd_type  <= CMD_WRITE;
                            i2c_tx_data   <= write_val;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end
                    end
                end

                S_XFER_RESTART: begin
                    if (i2c_cmd_done) begin
                        if (i2c_ack_error) begin
                            i2c_err       <= 1'b1;
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end else begin
                            i2c_cmd_type  <= CMD_RESTART;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_ADDR_R;
                        end
                    end
                end

                S_XFER_ADDR_R: begin
                    if (i2c_cmd_done) begin
                        i2c_cmd_type  <= CMD_WRITE;
                        i2c_tx_data   <= VL53_ADDR_RD;
                        i2c_cmd_valid <= 1'b1;
                        state         <= S_XFER_RDATA1;
                    end
                end

                S_XFER_RDATA1: begin
                    if (i2c_cmd_done) begin
                        if (i2c_ack_error) begin
                            i2c_err       <= 1'b1;
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end else begin
                            i2c_cmd_type  <= CMD_READ;
                            i2c_ack_in    <= (op_mode == OP_READ_REG_2B) ? 1'b0 : 1'b1;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_RDATA2;
                        end
                    end
                end

                S_XFER_RDATA2: begin
                    if (i2c_cmd_done) begin
                        read_byte_0 <= i2c_rx_data;
                        if (op_mode == OP_READ_REG_2B) begin
                            i2c_cmd_type  <= CMD_READ;
                            i2c_ack_in    <= 1'b1; // Send NACK after second byte
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end else begin
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                            state         <= S_XFER_STOP;
                        end
                    end
                end

                S_XFER_STOP: begin
                    if (i2c_cmd_done) begin
                        if (i2c_cmd_type != CMD_STOP) begin
                            if (op_mode == OP_READ_REG_2B && !i2c_err)
                                read_byte_1 <= i2c_rx_data;
                            if (i2c_ack_error)
                                i2c_err <= 1'b1;
                            i2c_cmd_type  <= CMD_STOP;
                            i2c_cmd_valid <= 1'b1;
                        end else begin
                            state <= ret_state;
                        end
                    end
                end

                default: state <= S_BOOT_WAIT;
            endcase
        end
    end

endmodule