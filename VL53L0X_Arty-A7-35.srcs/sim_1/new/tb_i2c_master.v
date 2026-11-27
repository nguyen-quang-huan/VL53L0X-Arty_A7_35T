`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: tb_i2c_master
// Description: Pure Verilog-2001 self-checking testbench for I2C Master
//              Tests START -> WRITE (0x52) -> ACK -> RESTART -> WRITE (0x53)
//              -> ACK -> READ (0xEE) -> NACK -> STOP
//////////////////////////////////////////////////////////////////////////////////

module tb_i2c_master;

    reg        clk;
    reg        rst_n;
    reg        cmd_valid;
    reg  [2:0] cmd_type;
    reg  [7:0] tx_data;
    reg        ack_in;
    wire [7:0] rx_data;
    wire       ack_error;
    wire       cmd_done;
    wire       busy;

    tri1 scl; // Open-drain pull-up
    tri1 sda; // Open-drain pull-up

    reg slave_sda_oe;
    assign sda = slave_sda_oe ? 1'b0 : 1'bz;

    i2c_master #(
        .CLK_FREQ_HZ (100_000_000),
        .I2C_FREQ_HZ (400_000)
    ) dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .cmd_valid (cmd_valid),
        .cmd_type  (cmd_type),
        .tx_data   (tx_data),
        .ack_in    (ack_in),
        .rx_data   (rx_data),
        .ack_error (ack_error),
        .cmd_done  (cmd_done),
        .busy      (busy),
        .scl       (scl),
        .sda       (sda)
    );

    // 100 MHz system clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

    localparam [2:0] CMD_START   = 3'd0,
                     CMD_WRITE   = 3'd1,
                     CMD_READ    = 3'd2,
                     CMD_STOP    = 3'd3,
                     CMD_RESTART = 3'd4;

    integer pass_cnt = 0;
    integer fail_cnt = 0;

    // Task execute 1 I2C Master command
    task exec_cmd;
        input [2:0] ctype;
        input [7:0] wdata;
        input       ack;
        begin
            @(posedge clk);
            cmd_type  <= ctype;
            tx_data   <= wdata;
            ack_in    <= ack;
            cmd_valid <= 1'b1;
            @(posedge clk);
            cmd_valid <= 1'b0;
            wait (cmd_done == 1'b1);
            @(posedge clk);
        end
    endtask

    // Pure Verilog-2001 I2C START / REPEATED START detector (replaces SystemVerilog 'iff')
    task wait_i2c_start;
        reg detected;
        begin
            detected = 1'b0;
            while (!detected) begin
                @(negedge sda);
                if (scl === 1'b1)
                    detected = 1'b1;
            end
        end
    endtask

    // Behavioral I2C Slave Responder
    integer   bit_i;
    reg [7:0] slave_tx_byte;
    reg [7:0] captured_wr_byte;
    reg [7:0] captured_rd_addr;

    initial begin
        slave_sda_oe     = 1'b0;
        slave_tx_byte    = 8'hEE; // Expected VL53L0X Model ID
        captured_wr_byte = 8'h00;
        captured_rd_addr = 8'h00;

        // 1. Wait for initial START condition
        wait_i2c_start();

        // 2. Capture 8-bit WRITE address (0x52)
        for (bit_i = 7; bit_i >= 0; bit_i = bit_i - 1) begin
            @(posedge scl);
            captured_wr_byte[bit_i] = sda;
        end
        // Drive ACK on 9th clock
        @(negedge scl);
        slave_sda_oe = 1'b1;
        @(negedge scl);
        slave_sda_oe = 1'b0;

        // 3. Wait for REPEATED START condition
        wait_i2c_start();

        // 4. Capture 8-bit READ address (0x53)
        for (bit_i = 7; bit_i >= 0; bit_i = bit_i - 1) begin
            @(posedge scl);
            captured_rd_addr[bit_i] = sda;
        end
        // Drive ACK on 9th clock
        @(negedge scl);
        slave_sda_oe = 1'b1;
        @(negedge scl);

        // 5. Immediately drive 8 bits of 0xEE onto SDA from 9th negedge scl
        for (bit_i = 7; bit_i >= 0; bit_i = bit_i - 1) begin
            slave_sda_oe = ~slave_tx_byte[bit_i];
            @(negedge scl);
        end
        slave_sda_oe = 1'b0; // Release SDA on 9th clock for Master NACK
    end

    // Main Stimulus & Verification
    initial begin
        $dumpfile("tb_i2c_master.vcd");
        $dumpvars(0, tb_i2c_master);

        rst_n     = 1'b0;
        cmd_valid = 1'b0;
        cmd_type  = CMD_START;
        tx_data   = 8'h00;
        ack_in    = 1'b0;
        #100;
        rst_n = 1'b1;
        #200;

        exec_cmd(CMD_START,   8'h00, 1'b0);
        exec_cmd(CMD_WRITE,   8'h52, 1'b0);
        if (ack_error === 1'b0 && captured_wr_byte === 8'h52) begin
            $display("[PASS] WRITE byte 0x%h ACKed properly", captured_wr_byte);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("[FAIL] WRITE byte mismatch or NACK: wr=0x%h ack_err=%b", captured_wr_byte, ack_error);
            fail_cnt = fail_cnt + 1;
        end

        exec_cmd(CMD_RESTART, 8'h00, 1'b0);
        exec_cmd(CMD_WRITE,   8'h53, 1'b0);
        if (ack_error === 1'b0 && captured_rd_addr === 8'h53) begin
            $display("[PASS] READ address 0x%h ACKed properly", captured_rd_addr);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("[FAIL] READ address mismatch or NACK: rd_addr=0x%h ack_err=%b", captured_rd_addr, ack_error);
            fail_cnt = fail_cnt + 1;
        end

        exec_cmd(CMD_READ,    8'h00, 1'b1); // Master sends NACK after 1 byte
        exec_cmd(CMD_STOP,    8'h00, 1'b0);

        if (rx_data === 8'hEE) begin
            $display("[PASS] READ data 0x%h matched expected 0xEE", rx_data);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("[FAIL] READ data 0x%h != expected 0xEE", rx_data);
            fail_cnt = fail_cnt + 1;
        end

        #500;
        $display("========================================");
        $display("tb_i2c_master Summary: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("========================================");
        $finish;
    end

    // Watchdog timeout guard (prevents infinite hang if bus stalls)
    initial begin
        #500_000;
        $display("[TIMEOUT] Simulation exceeded 500 us without finishing!");
        $finish;
    end

endmodule