`timescale 1ns / 1ps

module tb_bin16_to_bcd;

    reg         clk;
    reg         rst_n;
    reg         start;
    reg  [15:0] bin_in;
    wire [19:0] bcd_out;
    wire        done;

    bin16_to_bcd dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (start),
        .bin_in  (bin_in),
        .bcd_out (bcd_out),
        .done    (done)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer pass_cnt = 0;
    integer fail_cnt = 0;

    task test_value;
        input [15:0] val;
        input [19:0] expected_bcd;
        begin
            @(posedge clk);
            bin_in <= val;
            start  <= 1'b1;
            @(posedge clk);
            start  <= 1'b0;
            wait (done == 1'b1);
            @(posedge clk);
            if (bcd_out === expected_bcd) begin
                $display("[PASS] bin_in = %5d -> bcd_out = %h", val, bcd_out);
                pass_cnt = pass_cnt + 1;
            end else begin
                $display("[FAIL] bin_in = %5d -> bcd_out = %h (expected %h)", val, bcd_out, expected_bcd);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb_bin16_to_bcd.vcd");
        $dumpvars(0, tb_bin16_to_bcd);

        rst_n  = 1'b0;
        start  = 1'b0;
        bin_in = 16'd0;
        #30;
        rst_n  = 1'b1;
        #20;

        test_value(16'd0,     20'h00000);
        test_value(16'd9,     20'h00009);
        test_value(16'd42,    20'h00042);
        test_value(16'd245,   20'h00245);
        test_value(16'd1200,  20'h01200);
        test_value(16'd8190,  20'h08190);
        test_value(16'd65535, 20'h65535);

        $display("========================================");
        $display("tb_bin16_to_bcd Summary: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("========================================");
        $finish;
    end

endmodule