`timescale 1ns / 1ps

module tb_uart_tx;

    localparam integer CLK_FREQ_HZ  = 100_000_000;
    localparam integer BAUD_RATE    = 115_200;
    localparam integer CLKS_PER_BIT = CLK_FREQ_HZ / BAUD_RATE;
    localparam time    BIT_PERIOD   = CLKS_PER_BIT * 10;

    reg        clk;
    reg        rst_n;
    reg        tx_start;
    reg  [7:0] tx_data;
    wire       tx;
    wire       tx_busy;
    wire       tx_done;

    uart_tx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .tx_start (tx_start),
        .tx_data  (tx_data),
        .tx       (tx),
        .tx_busy  (tx_busy),
        .tx_done  (tx_done)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer pass_cnt = 0;
    integer fail_cnt = 0;

    task send_and_verify;
        input [7:0] byte_val;
        reg   [7:0] sampled_byte;
        integer i;
        begin
            @(posedge clk);
            tx_data  <= byte_val;
            tx_start <= 1'b1;
            @(posedge clk);
            tx_start <= 1'b0;

            @(negedge tx);
            #(BIT_PERIOD / 2);
            if (tx !== 1'b0) begin
                $display("[FAIL] Start bit not 0!");
                fail_cnt = fail_cnt + 1;
            end

            for (i = 0; i < 8; i = i + 1) begin
                #(BIT_PERIOD);
                sampled_byte[i] = tx;
            end

            #(BIT_PERIOD);
            if (tx !== 1'b1) begin
                $display("[FAIL] Stop bit not 1!");
                fail_cnt = fail_cnt + 1;
            end

            wait (tx_done == 1'b1);
            @(posedge clk);

            if (sampled_byte === byte_val) begin
                $display("[PASS] UART TX sent 0x%h ('%c') -> sampled 0x%h", byte_val, byte_val, sampled_byte);
                pass_cnt = pass_cnt + 1;
            end else begin
                $display("[FAIL] UART TX sent 0x%h -> sampled 0x%h", byte_val, sampled_byte);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb_uart_tx.vcd");
        $dumpvars(0, tb_uart_tx);

        rst_n    = 1'b0;
        tx_start = 1'b0;
        tx_data  = 8'h00;
        #50;
        rst_n = 1'b1;
        #100;

        send_and_verify("V");
        send_and_verify("L");
        send_and_verify(8'h55);
        send_and_verify(8'hAA);

        $display("========================================");
        $display("tb_uart_tx Summary: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("========================================");
        $finish;
    end

endmodule