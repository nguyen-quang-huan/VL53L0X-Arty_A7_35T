`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: top_vl53l0x_arty_a7
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Target:      Xilinx Artix-7 XC7A35TICSG324-1L (Digilent Arty A7-35T)
//////////////////////////////////////////////////////////////////////////////////

module top_vl53l0x_arty_a7 #(
    parameter integer CLK_FREQ_HZ       = 100_000_000,
    parameter integer I2C_FREQ_HZ       = 100_000,
    parameter integer BAUD_RATE         = 115_200,
    parameter integer BOOT_DELAY_CLKS   = 200_000,
    parameter integer SAMPLE_DELAY_CLKS = 5_000_000,
    parameter integer POLL_DELAY_CLKS   = 100_000,
    parameter integer TIMEOUT_CLKS      = 15_000_000
)(
    input  wire       clk,           // 100 MHz System Clock (Pin E3)
    input  wire       ck_rst,        // Active-Low Board Reset Button (Pin C2)
    input  wire [1:0] sw,            // sw[0]: Hold measurement, sw[1]: Mute UART
    input  wire [0:0] btn,           // btn[0]: Manual soft reset (Pin D9)

    // Pmod JA Header -> VL53L0X Sensor
    inout  wire       ja_scl,        // JA1 (Pin G13) -> VL53L0X SCL
    inout  wire       ja_sda,        // JA2 (Pin B11) -> VL53L0X SDA
    output wire       ja_xshut,      // JA3 (Pin A11) -> VL53L0X XSHUT

    // On-board USB-UART Bridge
    output wire       uart_txd_in,   // FPGA TX -> PC RX (Pin D10)

    // On-board Status & Proximity LEDs
    output reg  [3:0] led,           // 4 Green LEDs: Distance level bargraph
    output reg        led0_r,        // RGB LED0 Red:   Close (< 150 mm) or Error
    output reg        led0_g,        // RGB LED0 Green: Medium (150 - 500 mm)
    output reg        led0_b         // RGB LED0 Blue:  Far (> 500 mm)
);

    // 1. Synchronized Active-Low Reset
    wire raw_rst_n = ck_rst & (~btn[0]);
    reg [1:0] rst_sync;
    always @(posedge clk or negedge raw_rst_n) begin
        if (!raw_rst_n)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    // 2. I2C Master Instance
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

    // 3. VL53L0X Sensor Controller Instance
    wire [15:0] distance_mm;
    wire        data_valid;
    wire        sensor_ready;
    wire        out_of_range;
    wire        i2c_err;

    vl53l0x_ctrl #(
        .CLK_FREQ_HZ       (CLK_FREQ_HZ),
        .BOOT_DELAY_CLKS   (BOOT_DELAY_CLKS),
        .SAMPLE_DELAY_CLKS (SAMPLE_DELAY_CLKS),
        .POLL_DELAY_CLKS   (POLL_DELAY_CLKS),
        .TIMEOUT_CLKS      (TIMEOUT_CLKS)
    ) u_vl53l0x_ctrl (
        .clk           (clk),
        .rst_n         (rst_n),
        .hold_en       (sw[0]),
        .xshut_n       (ja_xshut),
        .distance_mm   (distance_mm),
        .data_valid    (data_valid),
        .sensor_ready  (sensor_ready),
        .out_of_range  (out_of_range),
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

    // 4. Binary-to-BCD Converter (Double Dabble)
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

    // 5. Periodic Error Heartbeat & UART Reporter + Transmitter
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
        .trigger      ((bcd_done | err_pulse) & (~sw[1])),
        .bcd_dist     (bcd_dist),
        .out_of_range (out_of_range),
        .i2c_err      (i2c_err),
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

    // 6. Visual Proximity Indicators on Arty A7 LEDs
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