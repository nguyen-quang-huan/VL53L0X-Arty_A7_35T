`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: top_vl53l0x_arty_a7
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Target:      Xilinx Artix-7 XC7A35TICSG324-1L (Digilent Arty A7-35T)
// Description: Top-level integration with full ST-calibrated VL53L0X controller,
//              High-Accuracy timing budget (200 ms), adaptive Median-3 + Q16.3 EMA
//              digital filter, and 1-button 100mm reference offset calibration.
//////////////////////////////////////////////////////////////////////////////////

module top_vl53l0x_arty_a7 #(
    parameter integer       CLK_FREQ_HZ        = 100_000_000,
    parameter integer       I2C_FREQ_HZ        = 100_000,
    parameter integer       BAUD_RATE          = 115_200,
    parameter integer       XSHUT_LOW_CLKS     = 100_000,    // 1 ms hardware reset pulse
    parameter integer       BOOT_DELAY_CLKS    = 300_000,    // 3 ms sensor boot wait
    parameter integer       SAMPLE_DELAY_CLKS  = 500_000,    // 5 ms gap between samples
    parameter integer       POLL_DELAY_CLKS    = 100_000,    // 1 ms poll interval
    parameter integer       TIMEOUT_CLKS       = 40_000_000, // 400 ms timeout guard
    parameter integer       DEBOUNCE_CLKS      = 2_000_000,  // 20 ms button debounce
    parameter        [15:0] FINAL_RANGE_TO_ENC = 16'h059A,   // 200 ms High Accuracy Mode
    parameter signed [15:0] DEFAULT_OFFSET_MM  = 16'sd0      // 0: Auto-calibrated via ST NVM (0x75/0x76 -> 0x28)
)(
    input  wire       clk,           // 100 MHz System Clock (Pin E3)
    input  wire       ck_rst,        // Active-Low Board Reset Button (Pin C2)
    input  wire [1:0] sw,            // sw[0]: Hold measurement, sw[1]: Mute UART
    input  wire [1:0] btn,           // btn[0]: Soft reset (D9), btn[1]: 100mm Calibrate (C9)

    // Pmod JA Header -> VL53L0X Sensor
    inout  wire       ja_scl,        // JA1 (Pin G13) -> VL53L0X SCL
    inout  wire       ja_sda,        // JA2 (Pin B11) -> VL53L0X SDA
    output wire       ja_xshut,      // JA3 (Pin A11) -> VL53L0X XSHUT

    // On-board USB-UART Bridge
    output wire       uart_txd_in,   // FPGA TX -> PC RX (Pin D10)

    // On-board Status & Proximity LEDs
    output reg  [3:0] led,           // 4 Green LEDs: Distance level bargraph / Cal progress
    output reg        led0_r,        // RGB LED0 Red:   Close (< 150 mm) or Error
    output reg        led0_g,        // RGB LED0 Green: Medium (150 - 500 mm) / Cyan=Cal
    output reg        led0_b         // RGB LED0 Blue:  Far (> 500 mm) / Cyan=Cal
);

    // -------------------------------------------------------------------------
    // 1. Synchronized Active-Low Reset & Synchronized Board Inputs
    // -------------------------------------------------------------------------
    wire raw_rst_n = ck_rst & (~btn[0]);
    reg [1:0] rst_sync;
    always @(posedge clk or negedge raw_rst_n) begin
        if (!raw_rst_n)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    // 2-FF Synchronizers for sw[1:0] and btn[1]
    reg [1:0] sw0_sync, sw1_sync, btn1_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sw0_sync  <= 2'b00;
            sw1_sync  <= 2'b00;
            btn1_sync <= 2'b00;
        end else begin
            sw0_sync  <= {sw0_sync[0],  sw[0]};
            sw1_sync  <= {sw1_sync[0],  sw[1]};
            btn1_sync <= {btn1_sync[0], btn[1]};
        end
    end
    wire hold_en   = sw0_sync[1];
    wire uart_mute = sw1_sync[1];

    // Debouncer + Rising-Edge Detector for BTN1 (100mm Reference Calibration)
    reg [21:0] btn1_db_cnt;
    reg        btn1_stable;
    reg        btn1_prev;
    reg        cal_trigger;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn1_db_cnt <= 22'd0;
            btn1_stable <= 1'b0;
            btn1_prev   <= 1'b0;
            cal_trigger <= 1'b0;
        end else begin
            if (btn1_sync[1] != btn1_stable) begin
                if (btn1_db_cnt >= DEBOUNCE_CLKS - 1) begin
                    btn1_stable <= btn1_sync[1];
                    btn1_db_cnt <= 22'd0;
                end else begin
                    btn1_db_cnt <= btn1_db_cnt + 1'b1;
                end
            end else begin
                btn1_db_cnt <= 22'd0;
            end
            btn1_prev   <= btn1_stable;
            cal_trigger <= btn1_stable & (~btn1_prev);
        end
    end

    // -------------------------------------------------------------------------
    // 2. I2C Master Instance
    // -------------------------------------------------------------------------
    wire       i2c_cmd_valid;
    wire [2:0] i2c_cmd_type;
    wire [7:0] i2c_tx_data;
    wire       i2c_ack_in;
    wire [7:0] i2c_rx_data;
    wire       i2c_ack_error;
    wire       i2c_cmd_done;
    wire       i2c_busy;

    i2c_master #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .I2C_FREQ_HZ (I2C_FREQ_HZ)
    ) u_i2c_master (
        .clk       (clk),
        .rst_n     (rst_n),
        .cmd_valid (i2c_cmd_valid),
        .cmd_type  (i2c_cmd_type),
        .tx_data   (i2c_tx_data),
        .ack_in    (i2c_ack_in),
        .rx_data   (i2c_rx_data),
        .ack_error (i2c_ack_error),
        .cmd_done  (i2c_cmd_done),
        .busy      (i2c_busy),
        .scl       (ja_scl),
        .sda       (ja_sda)
    );

    // -------------------------------------------------------------------------
    // 3. Full ST-Calibrated VL53L0X Sensor Controller Instance
    // -------------------------------------------------------------------------
    wire [15:0] raw_distance_mm;
    wire        raw_data_valid;
    wire        sensor_ready;
    wire        raw_out_of_range;
    wire        i2c_err;

    vl53l0x_ctrl #(
        .CLK_FREQ_HZ        (CLK_FREQ_HZ),
        .XSHUT_LOW_CLKS     (XSHUT_LOW_CLKS),
        .BOOT_DELAY_CLKS    (BOOT_DELAY_CLKS),
        .SAMPLE_DELAY_CLKS  (SAMPLE_DELAY_CLKS),
        .POLL_DELAY_CLKS    (POLL_DELAY_CLKS),
        .TIMEOUT_CLKS       (TIMEOUT_CLKS),
        .FINAL_RANGE_TO_ENC (FINAL_RANGE_TO_ENC)
    ) u_vl53l0x_ctrl (
        .clk           (clk),
        .rst_n         (rst_n),
        .hold_en       (hold_en),
        .xshut_n       (ja_xshut),
        .distance_mm   (raw_distance_mm),
        .data_valid    (raw_data_valid),
        .sensor_ready  (sensor_ready),
        .out_of_range  (raw_out_of_range),
        .i2c_err       (i2c_err),
        .i2c_cmd_valid (i2c_cmd_valid),
        .i2c_cmd_type  (i2c_cmd_type),
        .i2c_tx_data   (i2c_tx_data),
        .i2c_ack_in    (i2c_ack_in),
        .i2c_rx_data   (i2c_rx_data),
        .i2c_ack_error (i2c_ack_error),
        .i2c_cmd_done  (i2c_cmd_done),
        .i2c_busy      (i2c_busy)
    );

    // -------------------------------------------------------------------------
    // 4. Adaptive Median-3 + Q16.3 EMA Filter & 100mm Offset Calibration
    // -------------------------------------------------------------------------
    wire [15:0] distance_mm;
    wire        data_valid;
    wire        out_of_range;
    wire        cal_active;
    wire [2:0]  cal_progress;

    dist_filter #(
        .DEFAULT_OFFSET_MM (DEFAULT_OFFSET_MM),
        .CAL_REF_MM        (16'd100),
        .JUMP_THRESH_MM    (16'd15)
    ) u_dist_filter (
        .clk          (clk),
        .rst_n        (rst_n),
        .raw_valid    (raw_data_valid),
        .raw_dist_mm  (raw_distance_mm),
        .raw_oor      (raw_out_of_range),
        .cal_trigger  (cal_trigger & sensor_ready & (~i2c_err)),
        .filt_dist_mm (distance_mm),
        .filt_valid   (data_valid),
        .filt_oor     (out_of_range),
        .cal_active   (cal_active),
        .cal_progress (cal_progress)
    );

    // -------------------------------------------------------------------------
    // 5. Binary-to-BCD Converter (Double Dabble)
    // -------------------------------------------------------------------------
    wire [19:0] bcd_dist;
    wire        bcd_done;

    bin16_to_bcd u_bin16_to_bcd (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (data_valid),
        .bin_in  (distance_mm),
        .bcd_out (bcd_dist),
        .done    (bcd_done)
    );

    // -------------------------------------------------------------------------
    // 6. Periodic Error Heartbeat & UART Reporter + Transmitter
    // -------------------------------------------------------------------------
    reg [26:0] err_timer;
    reg        err_pulse;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            err_timer <= 27'd0;
            err_pulse <= 1'b0;
        end else begin
            err_pulse <= 1'b0;
            if (i2c_err) begin
                if (err_timer >= (CLK_FREQ_HZ / 2) - 1) begin
                    err_timer <= 27'd0;
                    err_pulse <= 1'b1;
                end else begin
                    err_timer <= err_timer + 1'b1;
                end
            end else begin
                err_timer <= 27'd0;
            end
        end
    end

    wire       uart_tx_start;
    wire [7:0] uart_tx_data;
    wire       uart_tx_busy;
    wire       uart_tx_done;

    uart_reporter u_uart_reporter (
        .clk          (clk),
        .rst_n        (rst_n),
        .trigger      ((bcd_done | err_pulse) & (~uart_mute)),
        .bcd_dist     (bcd_dist),
        .out_of_range (out_of_range),
        .i2c_err      (i2c_err),
        .cal_active   (cal_active),
        .uart_start   (uart_tx_start),
        .uart_data    (uart_tx_data),
        .uart_busy    (uart_tx_busy),
        .uart_done    (uart_tx_done)
    );

    uart_tx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart_tx (
        .clk      (clk),
        .rst_n    (rst_n),
        .tx_start (uart_tx_start),
        .tx_data  (uart_tx_data),
        .tx       (uart_txd_in),
        .tx_busy  (uart_tx_busy),
        .tx_done  (uart_tx_done)
    );

    // -------------------------------------------------------------------------
    // 7. Visual Proximity & Calibration Indicators on Arty A7 LEDs
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            led    <= 4'b0000;
            led0_r <= 1'b0;
            led0_g <= 1'b0;
            led0_b <= 1'b0;
        end else if (i2c_err || !sensor_ready) begin
            led    <= 4'b1001;
            led0_r <= 1'b1;
            led0_g <= 1'b0;
            led0_b <= 1'b0;
        end else if (cal_active) begin
            // Cyan RGB + 4-step progress bar during 100mm offset calibration
            led0_r <= 1'b0;
            led0_g <= 1'b1;
            led0_b <= 1'b1;
            case (cal_progress[2:1])
                2'd0: led <= 4'b0001;
                2'd1: led <= 4'b0011;
                2'd2: led <= 4'b0111;
                2'd3: led <= 4'b1111;
            endcase
        end else if (out_of_range) begin
            led    <= 4'b0000;
            led0_r <= 1'b0;
            led0_g <= 1'b0;
            led0_b <= 1'b1;
        end else begin
            if (distance_mm < 16'd100)
                led <= 4'b1111;
            else if (distance_mm < 16'd250)
                led <= 4'b0111;
            else if (distance_mm < 16'd500)
                led <= 4'b0011;
            else
                led <= 4'b0001;

            if (distance_mm < 16'd150) begin
                led0_r <= 1'b1; // Close (< 15 cm)
                led0_g <= 1'b0;
                led0_b <= 1'b0;
            end else if (distance_mm <= 16'd500) begin
                led0_r <= 1'b0; // Medium (15 - 50 cm)
                led0_g <= 1'b1;
                led0_b <= 1'b0;
            end else begin
                led0_r <= 1'b0; // Far (> 50 cm)
                led0_g <= 1'b0;
                led0_b <= 1'b1;
            end
        end
    end

endmodule
