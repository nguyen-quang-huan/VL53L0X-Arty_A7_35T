`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: vl53l0x_ctrl
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: Full ST-API-compliant FSM controller for ST VL53L0X ToF sensor.
//              Implements the complete calibration & initialization flow:
//                1. Clean XSHUT hardware reset pulse + boot delay (>1.2 ms)
//                2. Verify Model ID register (0xC0 == 0xEE)
//                3. VL53L0X_DataInit: 2.8V I/O mode (0x89|=0x01), I2C standard
//                   mode, READ real stop_variable (0x91), MSRC config (0x60|=0x12),
//                   Signal Rate Limit 0.25 MCPS (0x44:0x45 = 0x0020)
//                4. VL53L0X_StaticInit (SPAD + NVM 400mm Offset Adjustment):
//                   getSpadInfo() + read factory 400mm NVM (0x75/0x76) -> apply
//                   ST VL53L0X_apply_offset_adjustment() to reg 0x28:0x29, read
//                   ref_spad_map (0xB0..0xB5), mask 48-bit SPAD enables, write back
//                5. VL53L0X_load_tuning_settings: All 80 ST default tuning writes
//                6. GPIO active-low interrupt config (0x84 &= ~0x10) & High-Accuracy
//                   Measurement Timing Budget (default 200 ms: 0x71:0x72 = 0x059A)
//                7. VL53L0X_PerformRefCalibration: VHV (0x01=0x01, 0x00=0x41)
//                   and Phase Calibration (0x01=0x02, 0x00=0x01), restore 0x01=0xE8
//                8. Single-shot ranging with captured stop_variable, start-bit
//                   clear poll, interrupt poll, accurate RangeStatus[6:3]==11 check
//////////////////////////////////////////////////////////////////////////////////

module vl53l0x_ctrl #(
    parameter integer CLK_FREQ_HZ        = 100_000_000,
    parameter integer XSHUT_LOW_CLKS     = 100_000,    // 1 ms hardware reset pulse
    parameter integer BOOT_DELAY_CLKS    = 300_000,    // 3 ms boot wait (spec max 1.2 ms)
    parameter integer SAMPLE_DELAY_CLKS  = 500_000,    // 5 ms gap between measurements
    parameter integer POLL_DELAY_CLKS    = 100_000,    // 1 ms polling interval
    parameter integer TIMEOUT_CLKS       = 40_000_000, // 400 ms timeout guard (> 200 ms budget)
    // High-Accuracy Timing Budget encoding for FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI/LO (0x71:0x72)
    //   16'h059A = 200 ms (ST High Accuracy Mode - lowest error/jitter, ~4.9 Hz)
    //   16'h0490 = 100 ms (Balanced High Accuracy, ~9.5 Hz)
    //   16'h028A =  33 ms (Default Mode, ~26 Hz)
    parameter [15:0]  FINAL_RANGE_TO_ENC = 16'h059A
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        hold_en,        // 1: Pause new measurements and hold last reading

    // Sensor Physical Control
    output reg         xshut_n,        // Active-low hardware shutdown

    // Measurement Outputs (Raw calibrated sensor output in mm)
    output reg  [15:0] distance_mm,    // Measured distance in millimeters
    output reg         data_valid,     // 1-clock pulse when new measurement is ready
    output reg         sensor_ready,   // High after full init + VHV + Phase calibration
    output reg         out_of_range,   // High when target invalid or >= 2000 mm
    output reg         i2c_err,        // High if I2C NACK, bad ID, or timeout occurred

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
                     REG_SYSTEM_SEQUENCE_CONFIG  = 8'h01,
                     REG_SYSTEM_INTERRUPT_CONFIG = 8'h0A,
                     REG_SYSTEM_INTERRUPT_CLEAR  = 8'h0B,
                     REG_RESULT_INTERRUPT_STATUS = 8'h13,
                     REG_RESULT_RANGE_STATUS     = 8'h14,
                     REG_RESULT_RANGE_MM_MSB     = 8'h1E,
                     REG_ALGO_PART_TO_PART_OFF   = 8'h28,
                     REG_FINAL_RANGE_MIN_RATE_HI = 8'h44,
                     REG_FINAL_RANGE_MIN_RATE_LO = 8'h45,
                     REG_DYN_SPAD_NUM_REQ        = 8'h4E,
                     REG_DYN_SPAD_REF_START_OFF  = 8'h4F,
                     REG_MSRC_CONFIG_CONTROL     = 8'h60,
                     REG_FINAL_RANGE_TO_HI       = 8'h71,
                     REG_FINAL_RANGE_TO_LO       = 8'h72,
                     REG_GPIO_HV_MUX_ACTIVE_HIGH = 8'h84,
                     REG_VHV_CONFIG_PAD_EXTSUP   = 8'h89,
                     REG_GLOBAL_SPAD_EN_REF_0    = 8'hB0,
                     REG_GLOBAL_REF_EN_START_SEL = 8'hB6,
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
    localparam [5:0] S_XSHUT_LOW       = 6'd0,
                     S_BOOT_WAIT       = 6'd1,
                     S_CHECK_ID        = 6'd2,
                     S_VERIFY_ID       = 6'd3,
                     S_DATA_INIT       = 6'd4,
                     S_SPAD_INFO       = 6'd5,
                     S_SPAD_POLL_WAIT  = 6'd6,
                     S_SPAD_POLL_READ  = 6'd7,
                     S_SPAD_POLL_CHECK = 6'd8,
                     S_SPAD_READ_MAP   = 6'd9,
                     S_SPAD_MASK       = 6'd10,
                     S_SPAD_WRITE_CFG  = 6'd11,
                     S_LOAD_TUNING     = 6'd12,
                     S_GPIO_BUDGET     = 6'd13,
                     S_REF_CAL         = 6'd14,
                     S_CAL_POLL_WAIT   = 6'd15,
                     S_CAL_POLL_READ   = 6'd16,
                     S_CAL_POLL_CHECK  = 6'd17,
                     S_TRIG_STEP       = 6'd18,
                     S_START_WAIT      = 6'd19,
                     S_START_READ      = 6'd20,
                     S_START_CHECK     = 6'd21,
                     S_POLL_WAIT       = 6'd22,
                     S_POLL_READ       = 6'd23,
                     S_POLL_CHECK      = 6'd24,
                     S_READ_STATUS     = 6'd25,
                     S_SAVE_STATUS     = 6'd26,
                     S_READ_DIST       = 6'd27,
                     S_SAVE_DIST       = 6'd28,
                     S_CLEAR_INT       = 6'd29,
                     S_SAMPLE_WAIT     = 6'd30,
                     S_ERROR_WAIT      = 6'd31,
                     // Sub-FSM states for I2C register transactions
                     S_XFER_START      = 6'd32,
                     S_XFER_ADDR_W     = 6'd33,
                     S_XFER_REG        = 6'd34,
                     S_XFER_WDATA      = 6'd35,
                     S_XFER_RESTART    = 6'd36,
                     S_XFER_ADDR_R     = 6'd37,
                     S_XFER_RDATA1     = 6'd38,
                     S_XFER_RDATA2     = 6'd39,
                     S_XFER_STOP       = 6'd40,
                     S_APPLY_NVM_OFF   = 6'd41;

    reg [5:0]  state;
    reg [5:0]  ret_state;
    reg [1:0]  op_mode;
    reg [7:0]  target_reg;
    reg [7:0]  write_val;
    reg [7:0]  read_byte_0;
    reg [7:0]  read_byte_1;
    reg [7:0]  range_status_reg;
    reg [7:0]  stop_variable;

    // SPAD & NVM factory offset calibration state
    reg [6:0]  spad_count;
    reg        spad_is_aperture;
    reg [47:0] ref_spad_map;
    reg [5:0]  spad_bit_idx;
    reg [6:0]  spads_enabled;
    reg [15:0] nvm_dist400_q4;   // Factory 400mm NVM measurement (Q11.4, 400mm = 6400)
    reg [11:0] nvm_new_off_12;   // Computed 12-bit signed Q10.2 offset for reg 0x28:0x29

    // Sequence counters & timers
    reg [4:0]  step_idx;
    reg [6:0]  tune_idx;
    reg [31:0] timer_cnt;
    reg [31:0] timeout_cnt;

    // ST Default Tuning Settings ROM (80 register writes from VL53L0X_load_tuning_settings)
    reg [15:0] tuning_pair;
    always @(*) begin
        case (tune_idx)
            7'd0:  tuning_pair = 16'hFF01;
            7'd1:  tuning_pair = 16'h0000;
            7'd2:  tuning_pair = 16'hFF00;
            7'd3:  tuning_pair = 16'h0900;
            7'd4:  tuning_pair = 16'h1000;
            7'd5:  tuning_pair = 16'h1100;
            7'd6:  tuning_pair = 16'h2401;
            7'd7:  tuning_pair = 16'h25FF;
            7'd8:  tuning_pair = 16'h7500;
            7'd9:  tuning_pair = 16'hFF01;
            7'd10: tuning_pair = 16'h4E2C;
            7'd11: tuning_pair = 16'h4800;
            7'd12: tuning_pair = 16'h3020;
            7'd13: tuning_pair = 16'hFF00;
            7'd14: tuning_pair = 16'h3009;
            7'd15: tuning_pair = 16'h5400;
            7'd16: tuning_pair = 16'h3104;
            7'd17: tuning_pair = 16'h3203;
            7'd18: tuning_pair = 16'h4083;
            7'd19: tuning_pair = 16'h4625;
            7'd20: tuning_pair = 16'h6000;
            7'd21: tuning_pair = 16'h2700;
            7'd22: tuning_pair = 16'h5006;
            7'd23: tuning_pair = 16'h5100;
            7'd24: tuning_pair = 16'h5296;
            7'd25: tuning_pair = 16'h5608;
            7'd26: tuning_pair = 16'h5730;
            7'd27: tuning_pair = 16'h6100;
            7'd28: tuning_pair = 16'h6200;
            7'd29: tuning_pair = 16'h6400;
            7'd30: tuning_pair = 16'h6500;
            7'd31: tuning_pair = 16'h66A0;
            7'd32: tuning_pair = 16'hFF01;
            7'd33: tuning_pair = 16'h2232;
            7'd34: tuning_pair = 16'h4714;
            7'd35: tuning_pair = 16'h49FF;
            7'd36: tuning_pair = 16'h4A00;
            7'd37: tuning_pair = 16'hFF00;
            7'd38: tuning_pair = 16'h7A0A;
            7'd39: tuning_pair = 16'h7B00;
            7'd40: tuning_pair = 16'h7821;
            7'd41: tuning_pair = 16'hFF01;
            7'd42: tuning_pair = 16'h2334;
            7'd43: tuning_pair = 16'h4200;
            7'd44: tuning_pair = 16'h44FF;
            7'd45: tuning_pair = 16'h4526;
            7'd46: tuning_pair = 16'h4605;
            7'd47: tuning_pair = 16'h4040;
            7'd48: tuning_pair = 16'h0E06;
            7'd49: tuning_pair = 16'h201A;
            7'd50: tuning_pair = 16'h4340;
            7'd51: tuning_pair = 16'hFF00;
            7'd52: tuning_pair = 16'h3403;
            7'd53: tuning_pair = 16'h3544;
            7'd54: tuning_pair = 16'hFF01;
            7'd55: tuning_pair = 16'h3104;
            7'd56: tuning_pair = 16'h4B09;
            7'd57: tuning_pair = 16'h4C05;
            7'd58: tuning_pair = 16'h4D04;
            7'd59: tuning_pair = 16'hFF00;
            7'd60: tuning_pair = 16'h4400;
            7'd61: tuning_pair = 16'h4520;
            7'd62: tuning_pair = 16'h4708;
            7'd63: tuning_pair = 16'h4828;
            7'd64: tuning_pair = 16'h6700;
            7'd65: tuning_pair = 16'h7004;
            7'd66: tuning_pair = 16'h7101;
            7'd67: tuning_pair = 16'h72FE;
            7'd68: tuning_pair = 16'h7600;
            7'd69: tuning_pair = 16'h7700;
            7'd70: tuning_pair = 16'hFF01;
            7'd71: tuning_pair = 16'h0D01;
            7'd72: tuning_pair = 16'hFF00;
            7'd73: tuning_pair = 16'h8001;
            7'd74: tuning_pair = 16'h01F8;
            7'd75: tuning_pair = 16'hFF01;
            7'd76: tuning_pair = 16'h8E01;
            7'd77: tuning_pair = 16'h0001;
            7'd78: tuning_pair = 16'hFF00;
            7'd79: tuning_pair = 16'h8000;
            default: tuning_pair = 16'h0000;
        endcase
    end

    task start_i2c_op;
        input [1:0] mode;
        input [7:0] reg_addr;
        input [7:0] wdata;
        input [5:0] next_st;
        begin
            op_mode    <= mode;
            target_reg <= reg_addr;
            write_val  <= wdata;
            ret_state  <= next_st;
            state      <= S_XFER_START;
        end
    endtask

    wire [5:0] first_spad_to_enable = spad_is_aperture ? 6'd12 : 6'd0;

    // ST VL53L0X_apply_offset_adjustment() math (Q11.4 -> Q10.2):
    //   delta_q4 = 6400 - nvm_dist400_q4  (in 1/16 mm units)
    //   adj_q2   = delta_q4 >>> 2         (in 1/4 mm = 250 um units, exact!)
    //   new_off  = sign_ext(reg_0x28[11:0]) + adj_q2, clamped to [-2048, +2044]
    wire signed [16:0] nvm_delta_q4   = 17'sd6400 - $signed({1'b0, nvm_dist400_q4});
    wire signed [14:0] nvm_adj_q2     = nvm_delta_q4[16:2];
    wire        [11:0] cur_off_12     = {read_byte_0[3:0], read_byte_1};
    wire signed [14:0] cur_off_s15    = {{3{cur_off_12[11]}}, cur_off_12};
    wire signed [15:0] new_off_s16    = $signed({cur_off_s15[14], cur_off_s15}) + $signed({nvm_adj_q2[14], nvm_adj_q2});
    wire        [11:0] calc_new_off12 = (new_off_s16 < -16'sd2048) ? 12'h800 :
                                        (new_off_s16 >  16'sd2044) ? 12'h7FC :
                                                                     new_off_s16[11:0];
    wire               nvm_dist_valid = (nvm_dist400_q4 >= 16'd4800) && (nvm_dist400_q4 <= 16'd8000);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= S_XSHUT_LOW;
            ret_state        <= S_XSHUT_LOW;
            op_mode          <= OP_WRITE_REG;
            target_reg       <= 8'd0;
            write_val        <= 8'd0;
            read_byte_0      <= 8'd0;
            read_byte_1      <= 8'd0;
            range_status_reg <= 8'd0;
            stop_variable    <= 8'd0;
            spad_count       <= 7'd0;
            spad_is_aperture <= 1'b0;
            ref_spad_map     <= 48'd0;
            spad_bit_idx     <= 6'd0;
            spads_enabled    <= 7'd0;
            nvm_dist400_q4   <= 16'd0;
            nvm_new_off_12   <= 12'd0;
            step_idx         <= 5'd0;
            tune_idx         <= 7'd0;
            timer_cnt        <= 32'd0;
            timeout_cnt      <= 32'd0;
            xshut_n          <= 1'b0;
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
                // -------------------------------------------------------------
                // 1. Clean Hardware Reset Pulse on XSHUT + Boot Wait
                // -------------------------------------------------------------
                S_XSHUT_LOW: begin
                    xshut_n      <= 1'b0;
                    sensor_ready <= 1'b0;
                    if (timer_cnt >= XSHUT_LOW_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        xshut_n   <= 1'b1;
                        state     <= S_BOOT_WAIT;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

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

                // -------------------------------------------------------------
                // 2. Verify VL53L0X Model ID (Register 0xC0 == 0xEE)
                // -------------------------------------------------------------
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
                        step_idx <= 5'd0;
                        state    <= S_DATA_INIT;
                    end
                end

                // -------------------------------------------------------------
                // 3. VL53L0X_DataInit(): 2.8V I/O, stop_variable, MSRC, Rate Limit
                // -------------------------------------------------------------
                S_DATA_INIT: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            // Switch I/O pad to 2.8V mode (0x89 |= 0x01) for 3.3V FPGA
                            5'd0:  begin step_idx <= 5'd1;  start_i2c_op(OP_READ_REG_1B, REG_VHV_CONFIG_PAD_EXTSUP, 8'h00, S_DATA_INIT); end
                            5'd1:  begin step_idx <= 5'd2;  start_i2c_op(OP_WRITE_REG,   REG_VHV_CONFIG_PAD_EXTSUP, read_byte_0 | 8'h01, S_DATA_INIT); end
                            // Set I2C standard mode & READ real chip stop_variable (0x91)
                            5'd2:  begin step_idx <= 5'd3;  start_i2c_op(OP_WRITE_REG,   8'h88, 8'h00, S_DATA_INIT); end
                            5'd3:  begin step_idx <= 5'd4;  start_i2c_op(OP_WRITE_REG,   8'h80, 8'h01, S_DATA_INIT); end
                            5'd4:  begin step_idx <= 5'd5;  start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h01, S_DATA_INIT); end
                            5'd5:  begin step_idx <= 5'd6;  start_i2c_op(OP_WRITE_REG,   8'h00, 8'h00, S_DATA_INIT); end
                            5'd6:  begin step_idx <= 5'd7;  start_i2c_op(OP_READ_REG_1B, 8'h91, 8'h00, S_DATA_INIT); end
                            5'd7:  begin
                                stop_variable <= read_byte_0;
                                step_idx      <= 5'd8;
                                start_i2c_op(OP_WRITE_REG, 8'h00, 8'h01, S_DATA_INIT);
                            end
                            5'd8:  begin step_idx <= 5'd9;  start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h00, S_DATA_INIT); end
                            5'd9:  begin step_idx <= 5'd10; start_i2c_op(OP_WRITE_REG,   8'h80, 8'h00, S_DATA_INIT); end
                            // Disable SIGNAL_RATE_MSRC (bit 1) and SIGNAL_RATE_PRE_RANGE (bit 4)
                            5'd10: begin step_idx <= 5'd11; start_i2c_op(OP_READ_REG_1B, REG_MSRC_CONFIG_CONTROL, 8'h00, S_DATA_INIT); end
                            5'd11: begin step_idx <= 5'd12; start_i2c_op(OP_WRITE_REG,   REG_MSRC_CONFIG_CONTROL, read_byte_0 | 8'h12, S_DATA_INIT); end
                            // Set final range signal rate limit to 0.25 MCPS (Q9.7 = 0x0020)
                            5'd12: begin step_idx <= 5'd13; start_i2c_op(OP_WRITE_REG,   REG_FINAL_RANGE_MIN_RATE_HI, 8'h00, S_DATA_INIT); end
                            5'd13: begin step_idx <= 5'd14; start_i2c_op(OP_WRITE_REG,   REG_FINAL_RANGE_MIN_RATE_LO, 8'h20, S_DATA_INIT); end
                            // Enable all sequence steps temporarily
                            5'd14: begin step_idx <= 5'd15; start_i2c_op(OP_WRITE_REG,   REG_SYSTEM_SEQUENCE_CONFIG, 8'hFF, S_DATA_INIT); end
                            default: begin
                                step_idx <= 5'd0;
                                state    <= S_SPAD_INFO;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // 4. VL53L0X_StaticInit(): getSpadInfo() from NVM
                // -------------------------------------------------------------
                S_SPAD_INFO: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            5'd0:  begin step_idx <= 5'd1;  start_i2c_op(OP_WRITE_REG,   8'h80, 8'h01, S_SPAD_INFO); end
                            5'd1:  begin step_idx <= 5'd2;  start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h01, S_SPAD_INFO); end
                            5'd2:  begin step_idx <= 5'd3;  start_i2c_op(OP_WRITE_REG,   8'h00, 8'h00, S_SPAD_INFO); end
                            5'd3:  begin step_idx <= 5'd4;  start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h06, S_SPAD_INFO); end
                            5'd4:  begin step_idx <= 5'd5;  start_i2c_op(OP_READ_REG_1B, 8'h83, 8'h00, S_SPAD_INFO); end
                            5'd5:  begin step_idx <= 5'd6;  start_i2c_op(OP_WRITE_REG,   8'h83, read_byte_0 | 8'h04, S_SPAD_INFO); end
                            5'd6:  begin step_idx <= 5'd7;  start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h07, S_SPAD_INFO); end
                            5'd7:  begin step_idx <= 5'd8;  start_i2c_op(OP_WRITE_REG,   8'h81, 8'h01, S_SPAD_INFO); end
                            5'd8:  begin step_idx <= 5'd9;  start_i2c_op(OP_WRITE_REG,   8'h80, 8'h01, S_SPAD_INFO); end
                            5'd9:  begin step_idx <= 5'd10; start_i2c_op(OP_WRITE_REG,   8'h94, 8'h6B, S_SPAD_INFO); end
                            5'd10: begin
                                step_idx    <= 5'd11;
                                timer_cnt   <= 32'd0;
                                timeout_cnt <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, 8'h83, 8'h00, S_SPAD_POLL_WAIT);
                            end
                            5'd11: begin step_idx <= 5'd12; start_i2c_op(OP_WRITE_REG,   8'h83, 8'h01, S_SPAD_INFO); end
                            5'd12: begin step_idx <= 5'd13; start_i2c_op(OP_READ_REG_1B, 8'h92, 8'h00, S_SPAD_INFO); end
                            5'd13: begin
                                spad_count       <= read_byte_0[6:0];
                                spad_is_aperture <= read_byte_0[7];
                                // Read factory 400mm calibration distance MSB from NVM 0x75 (reg 0x93)
                                step_idx         <= 5'd14;
                                start_i2c_op(OP_WRITE_REG, 8'h94, 8'h75, S_SPAD_INFO);
                            end
                            5'd14: begin
                                step_idx    <= 5'd15;
                                timer_cnt   <= 32'd0;
                                timeout_cnt <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, 8'h83, 8'h00, S_SPAD_POLL_WAIT);
                            end
                            5'd15: begin step_idx <= 5'd16; start_i2c_op(OP_WRITE_REG,   8'h83, 8'h01, S_SPAD_INFO); end
                            5'd16: begin step_idx <= 5'd17; start_i2c_op(OP_READ_REG_1B, 8'h93, 8'h00, S_SPAD_INFO); end
                            5'd17: begin
                                nvm_dist400_q4[15:8] <= read_byte_0;
                                // Read factory 400mm calibration distance LSB from NVM 0x76 (reg 0x90)
                                step_idx             <= 5'd18;
                                start_i2c_op(OP_WRITE_REG, 8'h94, 8'h76, S_SPAD_INFO);
                            end
                            5'd18: begin
                                step_idx    <= 5'd19;
                                timer_cnt   <= 32'd0;
                                timeout_cnt <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, 8'h83, 8'h00, S_SPAD_POLL_WAIT);
                            end
                            5'd19: begin step_idx <= 5'd20; start_i2c_op(OP_WRITE_REG,   8'h83, 8'h01, S_SPAD_INFO); end
                            5'd20: begin step_idx <= 5'd21; start_i2c_op(OP_READ_REG_1B, 8'h90, 8'h00, S_SPAD_INFO); end
                            5'd21: begin
                                nvm_dist400_q4[7:0] <= read_byte_0;
                                step_idx            <= 5'd22;
                                start_i2c_op(OP_WRITE_REG, 8'h81, 8'h00, S_SPAD_INFO);
                            end
                            5'd22: begin step_idx <= 5'd23; start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h06, S_SPAD_INFO); end
                            5'd23: begin step_idx <= 5'd24; start_i2c_op(OP_READ_REG_1B, 8'h83, 8'h00, S_SPAD_INFO); end
                            5'd24: begin step_idx <= 5'd25; start_i2c_op(OP_WRITE_REG,   8'h83, read_byte_0 & 8'hFB, S_SPAD_INFO); end
                            5'd25: begin step_idx <= 5'd26; start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h01, S_SPAD_INFO); end
                            5'd26: begin step_idx <= 5'd27; start_i2c_op(OP_WRITE_REG,   8'h00, 8'h01, S_SPAD_INFO); end
                            5'd27: begin step_idx <= 5'd28; start_i2c_op(OP_WRITE_REG,   8'hFF, 8'h00, S_SPAD_INFO); end
                            5'd28: begin step_idx <= 5'd29; start_i2c_op(OP_WRITE_REG,   8'h80, 8'h00, S_SPAD_INFO); end
                            default: begin
                                step_idx <= 5'd0;
                                state    <= S_APPLY_NVM_OFF;
                            end
                        endcase
                    end
                end

                // Apply ST VL53L0X_apply_offset_adjustment() to reg 0x28:0x29
                S_APPLY_NVM_OFF: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (!nvm_dist_valid) begin
                        // NVM 400mm field empty or out of valid range -> keep default 0x28:0x29
                        step_idx <= 5'd0;
                        state    <= S_SPAD_READ_MAP;
                    end else begin
                        case (step_idx)
                            5'd0: begin
                                step_idx <= 5'd1;
                                start_i2c_op(OP_READ_REG_2B, REG_ALGO_PART_TO_PART_OFF, 8'h00, S_APPLY_NVM_OFF);
                            end
                            5'd1: begin
                                // 1-cycle pipeline register for clean 100 MHz timing closure
                                nvm_new_off_12 <= calc_new_off12;
                                step_idx       <= 5'd2;
                            end
                            5'd2: begin
                                step_idx <= 5'd3;
                                start_i2c_op(OP_WRITE_REG, REG_ALGO_PART_TO_PART_OFF, {4'b0000, nvm_new_off_12[11:8]}, S_APPLY_NVM_OFF);
                            end
                            5'd3: begin
                                step_idx <= 5'd4;
                                start_i2c_op(OP_WRITE_REG, REG_ALGO_PART_TO_PART_OFF + 8'd1, nvm_new_off_12[7:0], S_APPLY_NVM_OFF);
                            end
                            default: begin
                                step_idx <= 5'd0;
                                state    <= S_SPAD_READ_MAP;
                            end
                        endcase
                    end
                end

                S_SPAD_POLL_WAIT: begin
                    if (i2c_err || (timeout_cnt >= TIMEOUT_CLKS)) begin
                        i2c_err   <= 1'b1;
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (timer_cnt >= POLL_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        state     <= S_SPAD_POLL_READ;
                    end else begin
                        timer_cnt   <= timer_cnt + 1'b1;
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                end

                S_SPAD_POLL_READ: begin
                    start_i2c_op(OP_READ_REG_1B, 8'h83, 8'h00, S_SPAD_POLL_CHECK);
                end

                S_SPAD_POLL_CHECK: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (read_byte_0 != 8'h00) begin
                        state <= S_SPAD_INFO; // Continues at step_idx == 11
                    end else begin
                        state <= S_SPAD_POLL_WAIT;
                    end
                end

                // Read 6-byte factory RefGoodSpadMap from 0xB0..0xB5
                S_SPAD_READ_MAP: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            5'd0: begin
                                step_idx <= 5'd1;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0, 8'h00, S_SPAD_READ_MAP);
                            end
                            5'd1: begin
                                ref_spad_map[7:0] <= read_byte_0;
                                step_idx          <= 5'd2;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0 + 8'd1, 8'h00, S_SPAD_READ_MAP);
                            end
                            5'd2: begin
                                ref_spad_map[15:8] <= read_byte_0;
                                step_idx           <= 5'd3;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0 + 8'd2, 8'h00, S_SPAD_READ_MAP);
                            end
                            5'd3: begin
                                ref_spad_map[23:16] <= read_byte_0;
                                step_idx            <= 5'd4;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0 + 8'd3, 8'h00, S_SPAD_READ_MAP);
                            end
                            5'd4: begin
                                ref_spad_map[31:24] <= read_byte_0;
                                step_idx            <= 5'd5;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0 + 8'd4, 8'h00, S_SPAD_READ_MAP);
                            end
                            5'd5: begin
                                ref_spad_map[39:32] <= read_byte_0;
                                step_idx            <= 5'd6;
                                start_i2c_op(OP_READ_REG_1B, REG_GLOBAL_SPAD_EN_REF_0 + 8'd5, 8'h00, S_SPAD_READ_MAP);
                            end
                            default: begin
                                ref_spad_map[47:40] <= read_byte_0;
                                spad_bit_idx        <= 6'd0;
                                spads_enabled       <= 7'd0;
                                state               <= S_SPAD_MASK;
                            end
                        endcase
                    end
                end

                // Compute masked 48-bit Reference SPAD Enable Map (48 clocks)
                S_SPAD_MASK: begin
                    if ((spad_bit_idx < first_spad_to_enable) || (spads_enabled == spad_count)) begin
                        ref_spad_map[spad_bit_idx] <= 1'b0;
                    end else if (ref_spad_map[spad_bit_idx]) begin
                        spads_enabled <= spads_enabled + 1'b1;
                    end

                    if (spad_bit_idx == 6'd47) begin
                        step_idx <= 5'd0;
                        state    <= S_SPAD_WRITE_CFG;
                    end else begin
                        spad_bit_idx <= spad_bit_idx + 1'b1;
                    end
                end

                // Write Reference SPAD registers and masked 6-byte SPAD map
                S_SPAD_WRITE_CFG: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            5'd0:  begin step_idx <= 5'd1;  start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h01, S_SPAD_WRITE_CFG); end
                            5'd1:  begin step_idx <= 5'd2;  start_i2c_op(OP_WRITE_REG, REG_DYN_SPAD_REF_START_OFF, 8'h00, S_SPAD_WRITE_CFG); end
                            5'd2:  begin step_idx <= 5'd3;  start_i2c_op(OP_WRITE_REG, REG_DYN_SPAD_NUM_REQ, 8'h2C, S_SPAD_WRITE_CFG); end
                            5'd3:  begin step_idx <= 5'd4;  start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h00, S_SPAD_WRITE_CFG); end
                            5'd4:  begin step_idx <= 5'd5;  start_i2c_op(OP_WRITE_REG, REG_GLOBAL_REF_EN_START_SEL, 8'hB4, S_SPAD_WRITE_CFG); end
                            5'd5:  begin step_idx <= 5'd6;  start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0,        ref_spad_map[7:0],   S_SPAD_WRITE_CFG); end
                            5'd6:  begin step_idx <= 5'd7;  start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0 + 8'd1, ref_spad_map[15:8],  S_SPAD_WRITE_CFG); end
                            5'd7:  begin step_idx <= 5'd8;  start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0 + 8'd2, ref_spad_map[23:16], S_SPAD_WRITE_CFG); end
                            5'd8:  begin step_idx <= 5'd9;  start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0 + 8'd3, ref_spad_map[31:24], S_SPAD_WRITE_CFG); end
                            5'd9:  begin step_idx <= 5'd10; start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0 + 8'd4, ref_spad_map[39:32], S_SPAD_WRITE_CFG); end
                            5'd10: begin step_idx <= 5'd11; start_i2c_op(OP_WRITE_REG, REG_GLOBAL_SPAD_EN_REF_0 + 8'd5, ref_spad_map[47:40], S_SPAD_WRITE_CFG); end
                            default: begin
                                tune_idx <= 7'd0;
                                state    <= S_LOAD_TUNING;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // 5. VL53L0X_load_tuning_settings(): All 80 ST Default Registers
                // -------------------------------------------------------------
                S_LOAD_TUNING: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (tune_idx < 7'd80) begin
                        tune_idx <= tune_idx + 1'b1;
                        start_i2c_op(OP_WRITE_REG, tuning_pair[15:8], tuning_pair[7:0], S_LOAD_TUNING);
                    end else begin
                        step_idx <= 5'd0;
                        state    <= S_GPIO_BUDGET;
                    end
                end

                // -------------------------------------------------------------
                // 6. GPIO Interrupt Config + High-Accuracy Timing Budget
                // -------------------------------------------------------------
                S_GPIO_BUDGET: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            5'd0: begin step_idx <= 5'd1; start_i2c_op(OP_WRITE_REG,   REG_SYSTEM_INTERRUPT_CONFIG, 8'h04, S_GPIO_BUDGET); end
                            5'd1: begin step_idx <= 5'd2; start_i2c_op(OP_READ_REG_1B, REG_GPIO_HV_MUX_ACTIVE_HIGH, 8'h00, S_GPIO_BUDGET); end
                            5'd2: begin step_idx <= 5'd3; start_i2c_op(OP_WRITE_REG,   REG_GPIO_HV_MUX_ACTIVE_HIGH, read_byte_0 & 8'hEF, S_GPIO_BUDGET); end
                            5'd3: begin step_idx <= 5'd4; start_i2c_op(OP_WRITE_REG,   REG_SYSTEM_INTERRUPT_CLEAR,  8'h01, S_GPIO_BUDGET); end
                            // Enable DSS + Pre-Range + Final-Range (disable MSRC & TCC)
                            5'd4: begin step_idx <= 5'd5; start_i2c_op(OP_WRITE_REG,   REG_SYSTEM_SEQUENCE_CONFIG,  8'hE8, S_GPIO_BUDGET); end
                            // Apply High-Accuracy Measurement Timing Budget (0x71:0x72)
                            5'd5: begin step_idx <= 5'd6; start_i2c_op(OP_WRITE_REG,   REG_FINAL_RANGE_TO_HI, FINAL_RANGE_TO_ENC[15:8], S_GPIO_BUDGET); end
                            5'd6: begin step_idx <= 5'd7; start_i2c_op(OP_WRITE_REG,   REG_FINAL_RANGE_TO_LO, FINAL_RANGE_TO_ENC[7:0],  S_GPIO_BUDGET); end
                            default: begin
                                step_idx <= 5'd0;
                                state    <= S_REF_CAL;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // 7. VL53L0X_PerformRefCalibration(): VHV + Phase Calibration
                // -------------------------------------------------------------
                S_REF_CAL: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        case (step_idx)
                            // VHV Calibration (0x01=0x01, 0x00=0x41)
                            5'd0: begin step_idx <= 5'd1; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_SEQUENCE_CONFIG, 8'h01, S_REF_CAL); end
                            5'd1: begin
                                step_idx    <= 5'd2;
                                timer_cnt   <= 32'd0;
                                timeout_cnt <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h41, S_CAL_POLL_WAIT);
                            end
                            5'd2: begin step_idx <= 5'd3; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CLEAR, 8'h01, S_REF_CAL); end
                            5'd3: begin step_idx <= 5'd4; start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h00, S_REF_CAL); end
                            // Phase Calibration (0x01=0x02, 0x00=0x01)
                            5'd4: begin step_idx <= 5'd5; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_SEQUENCE_CONFIG, 8'h02, S_REF_CAL); end
                            5'd5: begin
                                step_idx    <= 5'd6;
                                timer_cnt   <= 32'd0;
                                timeout_cnt <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h01, S_CAL_POLL_WAIT);
                            end
                            5'd6: begin step_idx <= 5'd7; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CLEAR, 8'h01, S_REF_CAL); end
                            5'd7: begin step_idx <= 5'd8; start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h00, S_REF_CAL); end
                            // Restore operational sequence config (0xE8)
                            5'd8: begin step_idx <= 5'd9; start_i2c_op(OP_WRITE_REG, REG_SYSTEM_SEQUENCE_CONFIG, 8'hE8, S_REF_CAL); end
                            default: begin
                                sensor_ready <= 1'b1;
                                step_idx     <= 5'd0;
                                state        <= S_TRIG_STEP;
                            end
                        endcase
                    end
                end

                S_CAL_POLL_WAIT: begin
                    if (i2c_err || (timeout_cnt >= TIMEOUT_CLKS)) begin
                        i2c_err   <= 1'b1;
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (timer_cnt >= POLL_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        state     <= S_CAL_POLL_READ;
                    end else begin
                        timer_cnt   <= timer_cnt + 1'b1;
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                end

                S_CAL_POLL_READ: begin
                    start_i2c_op(OP_READ_REG_1B, REG_RESULT_INTERRUPT_STATUS, 8'h00, S_CAL_POLL_CHECK);
                end

                S_CAL_POLL_CHECK: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if ((read_byte_0 & 8'h07) != 8'h00) begin
                        state <= S_REF_CAL;
                    end else begin
                        state <= S_CAL_POLL_WAIT;
                    end
                end

                // -------------------------------------------------------------
                // 8. Trigger Single-Shot Ranging Measurement (with stop_variable)
                // -------------------------------------------------------------
                S_TRIG_STEP: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (hold_en && (step_idx == 5'd0)) begin
                        state <= S_TRIG_STEP;
                    end else begin
                        case (step_idx)
                            5'd0: begin step_idx <= 5'd1; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h01, S_TRIG_STEP); end
                            5'd1: begin step_idx <= 5'd2; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h01, S_TRIG_STEP); end
                            5'd2: begin step_idx <= 5'd3; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h00, S_TRIG_STEP); end
                            5'd3: begin step_idx <= 5'd4; start_i2c_op(OP_WRITE_REG, 8'h91, stop_variable, S_TRIG_STEP); end
                            5'd4: begin step_idx <= 5'd5; start_i2c_op(OP_WRITE_REG, 8'h00, 8'h01, S_TRIG_STEP); end
                            5'd5: begin step_idx <= 5'd6; start_i2c_op(OP_WRITE_REG, 8'hFF, 8'h00, S_TRIG_STEP); end
                            5'd6: begin step_idx <= 5'd7; start_i2c_op(OP_WRITE_REG, 8'h80, 8'h00, S_TRIG_STEP); end
                            5'd7: begin
                                step_idx    <= 5'd8;
                                timeout_cnt <= 32'd0;
                                timer_cnt   <= 32'd0;
                                start_i2c_op(OP_WRITE_REG, REG_SYSRANGE_START, 8'h01, S_START_WAIT);
                            end
                            default: step_idx <= 5'd0;
                        endcase
                    end
                end

                // Wait until SYSRANGE_START bit 0 clears (confirms trigger latched)
                S_START_WAIT: begin
                    if (i2c_err || (timeout_cnt >= TIMEOUT_CLKS)) begin
                        i2c_err   <= 1'b1;
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (timer_cnt >= POLL_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        state     <= S_START_READ;
                    end else begin
                        timer_cnt   <= timer_cnt + 1'b1;
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                end

                S_START_READ: begin
                    start_i2c_op(OP_READ_REG_1B, REG_SYSRANGE_START, 8'h00, S_START_CHECK);
                end

                S_START_CHECK: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if ((read_byte_0 & 8'h01) == 8'h00) begin
                        timer_cnt   <= 32'd0;
                        timeout_cnt <= 32'd0;
                        state       <= S_POLL_WAIT;
                    end else begin
                        state <= S_START_WAIT;
                    end
                end

                // -------------------------------------------------------------
                // 9. Poll RESULT_INTERRUPT_STATUS (0x13) until sample ready
                // -------------------------------------------------------------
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

                // -------------------------------------------------------------
                // 10. Read Range Status (0x14) and 16-bit Distance (0x1E..0x1F)
                // -------------------------------------------------------------
                S_READ_STATUS: begin
                    start_i2c_op(OP_READ_REG_1B, REG_RESULT_RANGE_STATUS, 8'h00, S_SAVE_STATUS);
                end

                S_SAVE_STATUS: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        range_status_reg <= read_byte_0;
                        state            <= S_READ_DIST;
                    end
                end

                S_READ_DIST: begin
                    start_i2c_op(OP_READ_REG_2B, REG_RESULT_RANGE_MM_MSB, 8'h00, S_SAVE_DIST);
                end

                S_SAVE_DIST: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else begin
                        distance_mm <= {read_byte_0, read_byte_1};
                        // ST RangeStatus internal code is bits [6:3] == 4'd11 (0x0B = Valid)
                        // Ignore bit 7 (DeviceReady) to prevent false out-of-range
                        if (({read_byte_0, read_byte_1} >= 16'd2000) ||
                            ({read_byte_0, read_byte_1} == 16'd0) ||
                            (range_status_reg[6:3] != 4'd11)) begin
                            out_of_range <= 1'b1;
                        end else begin
                            out_of_range <= 1'b0;
                        end
                        data_valid <= 1'b1;
                        state      <= S_CLEAR_INT;
                    end
                end

                // -------------------------------------------------------------
                // 11. Clear Interrupt (0x0B <= 0x01) & Wait Sample Period
                // -------------------------------------------------------------
                S_CLEAR_INT: begin
                    timer_cnt <= 32'd0;
                    start_i2c_op(OP_WRITE_REG, REG_SYSTEM_INTERRUPT_CLEAR, 8'h01, S_SAMPLE_WAIT);
                end

                S_SAMPLE_WAIT: begin
                    if (i2c_err) begin
                        timer_cnt <= 32'd0;
                        state     <= S_ERROR_WAIT;
                    end else if (timer_cnt >= SAMPLE_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        step_idx  <= 5'd0;
                        state     <= S_TRIG_STEP;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // 12. Error Recovery State (Full XSHUT Reset + Re-Init)
                // -------------------------------------------------------------
                S_ERROR_WAIT: begin
                    sensor_ready <= 1'b0;
                    if (timer_cnt >= SAMPLE_DELAY_CLKS - 1) begin
                        timer_cnt <= 32'd0;
                        i2c_err   <= 1'b0;
                        state     <= S_XSHUT_LOW;
                    end else begin
                        timer_cnt <= timer_cnt + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // Sub-FSM: Low-Level I2C Register Read / Write Sequences
                // -------------------------------------------------------------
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

                default: state <= S_XSHUT_LOW;
            endcase
        end
    end

endmodule
