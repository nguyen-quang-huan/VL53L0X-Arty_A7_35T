`timescale 1ns / 1ps

module tb_top_vl53l0x_system;

    localparam integer CLK_FREQ_HZ  = 100_000_000;
    localparam integer BAUD_RATE    = 2_000_000; // Fast baud for quick simulation only
    localparam integer CLKS_PER_BIT = CLK_FREQ_HZ / BAUD_RATE;
    localparam time    BIT_PERIOD   = CLKS_PER_BIT * 10;

    reg         clk;
    reg         ck_rst;
    reg  [1:0]  sw;
    reg  [0:0]  btn;
    reg  [15:0] sim_distance_mm;

    tri1        ja_scl;
    tri1        ja_sda;
    wire        ja_xshut;
    wire        uart_txd_in;
    wire [3:0]  led;
    wire        led0_r;
    wire        led0_g;
    wire        led0_b;

    top_vl53l0x_arty_a7 #(
        .CLK_FREQ_HZ       (CLK_FREQ_HZ),
        .I2C_FREQ_HZ       (2_000_000), // Fast I2C for quick simulation only
        .BAUD_RATE         (BAUD_RATE),
        .BOOT_DELAY_CLKS   (200),
        .SAMPLE_DELAY_CLKS (1_000),
        .POLL_DELAY_CLKS   (100),
        .TIMEOUT_CLKS      (200_000)
    ) dut (
        .clk         (clk),
        .ck_rst      (ck_rst),
        .sw          (sw),
        .btn         (btn),
        .ja_scl      (ja_scl),
        .ja_sda      (ja_sda),
        .ja_xshut    (ja_xshut),
        .uart_txd_in (uart_txd_in),
        .led         (led),
        .led0_r      (led0_r),
        .led0_g      (led0_g),
        .led0_b      (led0_b)
    );

    vl53l0x_i2c_slave_model u_sensor_model (
        .xshut_n         (ja_xshut),
        .sim_distance_mm (sim_distance_mm),
        .scl             (ja_scl),
        .sda             (ja_sda)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [7:0] rx_char;
    integer   rx_bit;
    integer   msg_count = 0;

    initial begin
        forever begin
            @(negedge uart_txd_in);
            #(BIT_PERIOD / 2);
            if (uart_txd_in === 1'b0) begin
                for (rx_bit = 0; rx_bit < 8; rx_bit = rx_bit + 1) begin
                    #(BIT_PERIOD);
                    rx_char[rx_bit] = uart_txd_in;
                end
                #(BIT_PERIOD);
                $write("%c", rx_char);
                if (rx_char == 8'h0A) begin
                    msg_count = msg_count + 1;
                end
            end
        end
    end

    initial begin
        $dumpfile("tb_top_vl53l0x_system.vcd");
        $dumpvars(0, tb_top_vl53l0x_system);

        ck_rst          = 1'b0;
        sw              = 2'b00;
        btn             = 1'b0;
        sim_distance_mm = 16'd120; // Scenario 1: Close (120 mm)

        #200;
        ck_rst = 1'b1;

        $display("=== Starting VL53L0X + Arty A7-35T End-to-End Simulation ===");

        wait (msg_count == 1);
        #500;
        $display("[CHECK 1] Dist=120mm | LED=%b | RGB=(%b,%b,%b) [Expected LED=0111, RGB=100]",
                 led, led0_r, led0_g, led0_b);

        sim_distance_mm = 16'd380; // Scenario 2: Medium (380 mm)
        wait (msg_count == 3);
        #500;
        $display("[CHECK 2] Dist=380mm | LED=%b | RGB=(%b,%b,%b) [Expected LED=0011, RGB=010]",
                 led, led0_r, led0_g, led0_b);

        sim_distance_mm = 16'd750; // Scenario 3: Far (750 mm)
        wait (msg_count == 5);
        #500;
        $display("[CHECK 3] Dist=750mm | LED=%b | RGB=(%b,%b,%b) [Expected LED=0001, RGB=001]",
                 led, led0_r, led0_g, led0_b);

        $display("=============================================================");
        $display("Full System Simulation Completed Successfully!");
        $display("=============================================================");
        $finish;
    end

    // Watchdog timeout (10 ms)
    initial begin
        #10_000_000;
        $display("[TIMEOUT] Simulation exceeded 10 ms!");
        $finish;
    end

endmodule