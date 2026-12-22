`timescale 1ns / 1ps

module tb_top_vl53l0x_system;

    localparam integer CLK_FREQ_HZ  = 100_000_000;
    localparam integer BAUD_RATE    = 5_000_000; // Fast baud for quick simulation only
    localparam integer CLKS_PER_BIT = CLK_FREQ_HZ / BAUD_RATE;
    localparam time    BIT_PERIOD   = CLKS_PER_BIT * 10;

    reg         clk;
    reg         ck_rst;
    reg  [1:0]  sw;
    reg  [1:0]  btn;
    reg  [15:0] sim_distance_mm;

    tri1        ja_scl;
    tri1        ja_sda;
    wire        ja_xshut;
    wire        uart_txd_in;
    wire [3:0]  led;
    wire        led0_r;
    wire        led0_g;
    wire        led0_b;

    wire        vhv_cal_done;
    wire        phase_cal_done;
    wire        io_2v8_enabled;
    wire        spad_configured;
    wire [7:0]  last_stop_var_written;
    wire [15:0] timing_budget_reg;
    wire [15:0] offset_reg_0x28;

    // Top-level observable signals (automatically shown in Vivado Waveform Viewer)
    wire        [15:0] tb_raw_distance_mm;
    wire        [15:0] tb_filt_distance_mm;
    wire signed [15:0] tb_offset_mm;
    wire               tb_sensor_ready;
    wire               tb_cal_active;

    top_vl53l0x_arty_a7 #(
        .CLK_FREQ_HZ        (CLK_FREQ_HZ),
        .I2C_FREQ_HZ        (5_000_000), // Fast I2C for quick Vivado GUI simulation
        .BAUD_RATE          (BAUD_RATE),
        .XSHUT_LOW_CLKS     (20),
        .BOOT_DELAY_CLKS    (30),
        .SAMPLE_DELAY_CLKS  (200),
        .POLL_DELAY_CLKS    (10),
        .TIMEOUT_CLKS       (100_000),
        .DEBOUNCE_CLKS      (5),
        .FINAL_RANGE_TO_ENC (16'h059A)
        // Uses top-level DEFAULT_OFFSET_MM = 0 (no manual FPGA offset needed!)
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

    assign tb_raw_distance_mm  = dut.raw_distance_mm;
    assign tb_filt_distance_mm = dut.distance_mm;
    assign tb_offset_mm        = dut.u_dist_filter.offset_mm;
    assign tb_sensor_ready     = dut.sensor_ready;
    assign tb_cal_active       = dut.cal_active;

    vl53l0x_i2c_slave_model u_sensor_model (
        .xshut_n               (ja_xshut),
        .sim_distance_mm       (sim_distance_mm),
        .scl                   (ja_scl),
        .sda                   (ja_sda),
        .vhv_cal_done          (vhv_cal_done),
        .phase_cal_done        (phase_cal_done),
        .io_2v8_enabled        (io_2v8_enabled),
        .spad_configured       (spad_configured),
        .last_stop_var_written (last_stop_var_written),
        .timing_budget_reg     (timing_budget_reg),
        .offset_reg_0x28       (offset_reg_0x28)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [7:0] rx_char;
    integer   rx_bit;
    integer   msg_count = 0;
    integer   pass_cnt  = 0;
    integer   fail_cnt  = 0;

    task check_cond;
        input            cond;
        input [8*64-1:0] label;
        begin
            if (cond) begin
                $display("[PASS] %0s", label);
                pass_cnt = pass_cnt + 1;
            end else begin
                $display("[FAIL] %0s", label);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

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
        ck_rst          = 1'b0;
        sw              = 2'b00;
        btn             = 2'b00;
        // True obstacle distance = 50 mm (sensor model has +20mm factory bias in NVM 0x75/0x76!)
        sim_distance_mm = 16'd50;

        #100;
        ck_rst = 1'b1;

        $display("=== Starting Auto-Calibrated VL53L0X Verification (DEFAULT_OFFSET_MM=0) ===");

        // Wait for first calibrated measurement after ST NVM offset + SPAD + VHV + Phase cal
        wait (msg_count == 1);
        #200;
        check_cond(io_2v8_enabled  === 1'b1,       "2.8V I/O mode enabled (0x89 bit0)");
        check_cond(offset_reg_0x28 === 16'h0FB0,   "ST NVM 0x75/0x76 auto-wrote -20mm (0x0FB0) to reg 0x28");
        check_cond(tb_offset_mm    === 16'sd0,     "FPGA manual offset is 0 mm (fully sensor-compensated)");
        check_cond(spad_configured === 1'b1,       "Reference SPAD map read, masked & written");
        check_cond(vhv_cal_done    === 1'b1,       "VHV reference calibration executed");
        check_cond(phase_cal_done  === 1'b1,       "Phase reference calibration executed");
        check_cond(timing_budget_reg === 16'h059A, "High-Accuracy 200ms budget written (0x059A)");
        check_cond(last_stop_var_written === 8'h5A,"Real stop_variable (0x5A) read & restored");
        check_cond(dut.distance_mm == 16'd50,      "50mm true target -> sensor auto-outputs exact 50mm");
        check_cond(led === 4'b1111 && led0_r === 1'b1 && led0_g === 1'b0 && led0_b === 1'b0,
                   "50mm target: LED=1111, RGB=Red");

        // Verify masked SPAD map: aperture=1 (start=12), count=6 -> bits 12..17 = 1, rest 0
        check_cond(u_sensor_model.reg_file[8'hB0] === 8'h00 &&
                   u_sensor_model.reg_file[8'hB1] === 8'hF0 &&
                   u_sensor_model.reg_file[8'hB2] === 8'h03 &&
                   u_sensor_model.reg_file[8'hB3] === 8'h00,
                   "SPAD bitmask exact match (aperture start=12, count=6)");

        // Scenario 2: Single-sample laser glitch spike (50 -> 500 -> 50) rejected by Median-3
        sim_distance_mm = 16'd500;
        wait (msg_count == 2);
        #100;
        check_cond(dut.distance_mm == 16'd50, "Median-3 rejected single-sample spike (500mm)");
        sim_distance_mm = 16'd50;
        wait (msg_count == 3);
        #100;
        check_cond(dut.distance_mm == 16'd50, "Output remained rock-solid at 50mm after spike");

        // Scenario 3: Medium distance (True 380 mm)
        sim_distance_mm = 16'd380;
        wait (msg_count == 5);
        #200;
        check_cond(dut.distance_mm == 16'd380 && led === 4'b0011 && led0_g === 1'b1,
                   "380mm target: fast snap, LED=0011, RGB=Green");

        // Scenario 4: Far distance (True 750 mm)
        sim_distance_mm = 16'd750;
        wait (msg_count == 7);
        #200;
        check_cond(dut.distance_mm == 16'd750 && led === 4'b0001 && led0_b === 1'b1,
                   "750mm target: fast snap, LED=0001, RGB=Blue");

        // Scenario 5: Optional BTN1 100mm live calibration (e.g. cover glass adds +12 mm)
        sim_distance_mm = 16'd112;
        #100;
        btn[1] = 1'b1;
        #200;
        btn[1] = 1'b0;
        wait (msg_count == 15);
        #100;
        sim_distance_mm = 16'd62; // True 50 mm + 12 mm cover glass = 62 mm
        wait (msg_count == 17);
        #200;
        check_cond(dut.distance_mm == 16'd50 && led === 4'b1111 && led0_r === 1'b1,
                   "Optional BTN1 100mm cal (+12mm cover glass) -> exact 50mm");

        $display("=============================================================");
        $display("Verification Summary: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("=============================================================");
        $stop; // Clean pause in Vivado GUI Waveform Viewer
    end

    // Watchdog timeout (15 ms)
    initial begin
        #15_000_000;
        $display("[TIMEOUT] Simulation exceeded 15 ms!");
        $stop;
    end

endmodule
