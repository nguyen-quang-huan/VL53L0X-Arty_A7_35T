`timescale 1ns / 1ps

module vl53l0x_i2c_slave_model (
    input  wire        xshut_n,
    input  wire [15:0] sim_distance_mm,
    inout  wire        scl,
    inout  wire        sda
);

    localparam [6:0] SLAVE_ADDR = 7'h29;

    reg [7:0] reg_file [0:255];
    reg       sda_oe;
    reg       start_pending;

    assign sda = (xshut_n && sda_oe) ? 1'b0 : 1'bz;

    integer i;
    initial begin
        sda_oe        = 1'b0;
        start_pending = 1'b0;
        for (i = 0; i < 256; i = i + 1)
            reg_file[i] = 8'h00;
        reg_file[8'hC0] = 8'hEE; // VL53L0X Model ID
        reg_file[8'h14] = 8'h58; // RangeStatus = 11 (11 << 3 = 0x58)
    end

    always @(sim_distance_mm) begin
        reg_file[8'h1E] = sim_distance_mm[15:8];
        reg_file[8'h1F] = sim_distance_mm[7:0];
    end

    // Latch START / REPEATED START persistently so it is never missed after disable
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

    reg [7:0] rx_shift;
    reg [7:0] tx_shift;
    reg [7:0] reg_ptr;
    reg       got_reg_ptr;
    reg       rw_bit;
    reg       master_ack;
    integer   bit_cnt;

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
                                if (reg_ptr == 8'h00 && rx_shift == 8'h01) begin
                                    reg_file[8'h13] = 8'h04;
                                    reg_file[8'h14] = 8'h58;
                                    reg_file[8'h1E] = sim_distance_mm[15:8];
                                    reg_file[8'h1F] = sim_distance_mm[7:0];
                                end else if (reg_ptr == 8'h0B && rx_shift == 8'h01) begin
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