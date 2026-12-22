`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: vl53l0x_i2c_slave_model
// Description: Behavioral VL53L0X I2C Slave Model supporting full ST init flow:
//              - Model ID 0xC0 == 0xEE
//              - Dynamic stop_variable 0x91 == 0x5A (verifies real readback!)
//              - NVM getSpadInfo() strobe (0x94=0x6B -> 0x92=0x86)
//              - NVM 400mm factory offset calibration (0x94=0x75 -> 0x93=0x1A,
//                0x94=0x76 -> 0x90=0x40 => 420.0mm => +20mm factory bias!)
//              - Hardware offset register 0x28:0x29 (Q10.2 signed 12-bit) applied
//                directly inside sensor ranging output (sim_distance + 20 + reg0x28/4)
//              - 6-byte factory RefGoodSpadMap (0xB0..0xB5 = 0xFF)
//              - VHV (0x01=0x01, 0x00=0x41) and Phase (0x01=0x02, 0x00=0x01) calibration
//              - Auto-clearing SYSRANGE_START bit 0 and RangeStatus=0xD8 (bit7=1, code=11)
//////////////////////////////////////////////////////////////////////////////////

module vl53l0x_i2c_slave_model (
    input  wire        xshut_n,
    input  wire [15:0] sim_distance_mm,
    inout  wire        scl,
    inout  wire        sda,
    // Verification telemetry outputs
    output reg         vhv_cal_done,
    output reg         phase_cal_done,
    output reg         io_2v8_enabled,
    output reg         spad_configured,
    output reg  [7:0]  last_stop_var_written,
    output reg  [15:0] timing_budget_reg,
    output reg  [15:0] offset_reg_0x28
);

    localparam [6:0] SLAVE_ADDR = 7'h29;
    // Simulate a sensor with +20 mm raw hardware bias recorded in ST NVM 400mm (420 << 4 = 0x1A40)
    localparam signed [15:0] FACTORY_RAW_BIAS_MM = 16'sd20;

    reg [7:0] reg_file [0:255];
    reg       sda_oe;
    reg       start_pending;

    assign sda = (xshut_n && sda_oe) ? 1'b0 : 1'bz;

    // Helper: compute hardware-compensated distance using sensor's own 0x28:0x29 (Q10.2 signed 12-bit)
    function [15:0] calc_sensor_output_mm;
        input [15:0] true_mm;
        input [15:0] reg28_val;
        reg signed [11:0] off_q2;
        reg signed [15:0] off_mm;
        reg signed [16:0] result;
        begin
            off_q2 = reg28_val[11:0];
            off_mm = off_q2 >>> 2; // 10.2 fixed point -> integer mm
            result = $signed({1'b0, true_mm}) + FACTORY_RAW_BIAS_MM + off_mm;
            if (result < 17'sd0)
                calc_sensor_output_mm = 16'd0;
            else
                calc_sensor_output_mm = result[15:0];
        end
    endfunction

    integer i;
    initial begin
        sda_oe                = 1'b0;
        start_pending         = 1'b0;
        vhv_cal_done          = 1'b0;
        phase_cal_done        = 1'b0;
        io_2v8_enabled        = 1'b0;
        spad_configured       = 1'b0;
        last_stop_var_written = 8'h00;
        timing_budget_reg     = 16'h0000;
        offset_reg_0x28       = 16'h0000;

        for (i = 0; i < 256; i = i + 1)
            reg_file[i] = 8'h00;
        reg_file[8'hC0] = 8'hEE; // VL53L0X Model ID
        reg_file[8'h91] = 8'h5A; // Non-0x3C factory stop_variable to verify readback!
        reg_file[8'h92] = 8'h86; // Aperture SPAD (bit7=1), count=6
        reg_file[8'h84] = 8'h11; // GPIO_HV_MUX_ACTIVE_HIGH default (bit4=1, bit0=1)
        reg_file[8'hB0] = 8'hFF; // Factory RefGoodSpadMap
        reg_file[8'hB1] = 8'hFF;
        reg_file[8'hB2] = 8'hFF;
        reg_file[8'hB3] = 8'hFF;
        reg_file[8'hB4] = 8'hFF;
        reg_file[8'hB5] = 8'hFF;
        reg_file[8'h14] = 8'hD8; // Bit7=1 + RangeStatus=11
    end

    // Latch START / REPEATED START persistently
    always @(negedge sda) begin
        if (scl !== 1'b0 && xshut_n) begin
            sda_oe        <= 1'b0;
            start_pending <= 1'b1;
            disable i2c_transaction;
        end
    end

    // Detect STOP condition immediately
    always @(posedge sda) begin
        if (scl !== 1'b0) begin
            sda_oe        <= 1'b0;
            start_pending <= 1'b0;
            disable i2c_transaction;
        end
    end

    reg [7:0]  rx_shift;
    reg [7:0]  tx_shift;
    reg [7:0]  reg_ptr;
    reg        got_reg_ptr;
    reg        rw_bit;
    reg        master_ack;
    reg [15:0] measured_mm;
    integer    bit_cnt;

    initial begin
        got_reg_ptr = 1'b0;
        reg_ptr     = 8'h00;

        forever begin
            wait (start_pending == 1'b1);
            start_pending = 1'b0;

            begin : i2c_transaction
                // 1. Capture 7-bit Slave Address + R/W bit
                for (bit_cnt = 7; bit_cnt >= 0; bit_cnt = bit_cnt - 1) begin
                    @(posedge scl);
                    rx_shift[bit_cnt] = sda;
                end

                if (rx_shift[7:1] == SLAVE_ADDR) begin
                    rw_bit = rx_shift[0];
                    // Send ACK on 9th clock
                    @(negedge scl);
                    sda_oe = 1'b1;
                    @(negedge scl);
                    sda_oe = 1'b0;

                    if (rw_bit == 1'b0) begin
                        // WRITE mode
                        got_reg_ptr = 1'b0;
                        forever begin
                            for (bit_cnt = 7; bit_cnt >= 0; bit_cnt = bit_cnt - 1) begin
                                @(posedge scl);
                                rx_shift[bit_cnt] = sda;
                            end
                            if (!got_reg_ptr) begin
                                reg_ptr     = rx_shift;
                                got_reg_ptr = 1'b1;
                            end else begin
                                reg_file[reg_ptr] = rx_shift;

                                // Track 2.8V I/O pad enable (0x89 bit 0)
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h89 && rx_shift[0])
                                    io_2v8_enabled = 1'b1;

                                // Track stop_variable written during trigger (bank 1, reg 0x91)
                                if (reg_file[8'hFF] == 8'h01 && reg_ptr == 8'h91)
                                    last_stop_var_written = rx_shift;

                                // Track ALGO_PART_TO_PART_RANGE_OFFSET_MM (bank 0, 0x28:0x29)
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h28)
                                    offset_reg_0x28[15:8] = rx_shift;
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h29)
                                    offset_reg_0x28[7:0] = rx_shift;

                                // NVM strobe: 0x83 <= 0x00 in bank 7 loads selected 0x94 NVM word into 0x90..0x93
                                if (reg_file[8'hFF] == 8'h07 && reg_ptr == 8'h83 && rx_shift == 8'h00) begin
                                    reg_file[8'h83] = 8'h01;
                                    case (reg_file[8'h94])
                                        8'h6B: reg_file[8'h92] = 8'h86; // Aperture SPAD, count=6
                                        8'h75: reg_file[8'h93] = 8'h1A; // 420mm Q11.4 = 6720 = 0x1A40 (MSB)
                                        8'h76: reg_file[8'h90] = 8'h40; // 420mm Q11.4 = 6720 = 0x1A40 (LSB)
                                        default: ;
                                    endcase
                                end

                                // Verify masked SPAD map write (bank 0, reg 0xB5 = last byte)
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'hB5)
                                    spad_configured = 1'b1;

                                // Track High-Accuracy timing budget writes (bank 0, 0x71:0x72)
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h71)
                                    timing_budget_reg[15:8] = rx_shift;
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h72)
                                    timing_budget_reg[7:0] = rx_shift;

                                // Bank 0 SYSRANGE_START handling
                                if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h00) begin
                                    if (rx_shift == 8'h41 && reg_file[8'h01] == 8'h01) begin
                                        // VHV Reference Calibration
                                        vhv_cal_done    = 1'b1;
                                        reg_file[8'h00] = 8'h00;
                                        reg_file[8'h13] = 8'h04;
                                    end else if (rx_shift == 8'h01 && reg_file[8'h01] == 8'h02) begin
                                        // Phase Reference Calibration
                                        phase_cal_done  = 1'b1;
                                        reg_file[8'h00] = 8'h00;
                                        reg_file[8'h13] = 8'h04;
                                    end else if (rx_shift == 8'h01) begin
                                        // Normal Single-Shot Ranging with internal 0x28:0x29 offset applied
                                        measured_mm     = calc_sensor_output_mm(sim_distance_mm, offset_reg_0x28);
                                        reg_file[8'h00] = 8'h00; // Start bit auto-clears
                                        reg_file[8'h13] = 8'h04; // Sample ready interrupt
                                        reg_file[8'h14] = 8'hD8; // Bit7=1, RangeStatus[6:3]=11
                                        reg_file[8'h1E] = measured_mm[15:8];
                                        reg_file[8'h1F] = measured_mm[7:0];
                                    end
                                end else if (reg_file[8'hFF] == 8'h00 && reg_ptr == 8'h0B && rx_shift == 8'h01) begin
                                    reg_file[8'h13] = 8'h00;
                                end

                                reg_ptr = reg_ptr + 1'b1;
                            end
                            @(negedge scl);
                            sda_oe = 1'b1; // ACK
                            @(negedge scl);
                            sda_oe = 1'b0;
                        end
                    end else begin
                        // READ mode
                        master_ack = 1'b0;
                        while (!master_ack) begin
                            tx_shift = reg_file[reg_ptr];
                            for (bit_cnt = 7; bit_cnt >= 0; bit_cnt = bit_cnt - 1) begin
                                sda_oe = ~tx_shift[bit_cnt];
                                @(negedge scl);
                            end
                            sda_oe = 1'b0;
                            @(posedge scl);
                            master_ack = sda;
                            @(negedge scl);
                            reg_ptr = reg_ptr + 1'b1;
                        end
                    end
                end
            end
        end
    end

endmodule
