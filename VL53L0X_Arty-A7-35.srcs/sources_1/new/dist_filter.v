`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: dist_filter
// Project:     VL53L0X ToF Distance Measurement on Digilent Arty A7-35T
// Description: 4-Stage Pipelined Digital Signal Processing & Offset Calibration:
//              Stage 1: Signed millimeter offset compensation (with saturation)
//                       & 8-sample 100mm reference calibration accumulator
//              Stage 2: 3-Sample Median Filter (rejects single-shot laser spikes)
//              Stage 3: Adaptive Q16.3 Exponential Moving Average (alpha = 1/4,
//                       instant snap on fast motion |delta| >= 15 mm)
//              Stage 4: Rounded millimeter output (zero +/-1 mm deadband)
//              Latency: 4 clock cycles (40 ns @ 100 MHz) -> clean 100 MHz timing.
//////////////////////////////////////////////////////////////////////////////////

module dist_filter #(
    parameter signed [15:0] DEFAULT_OFFSET_MM = 16'sd0,  // Compile-time offset (mm) subtracted from reading
    parameter        [15:0] CAL_REF_MM        = 16'd100, // Reference target distance for BTN1 calibration (100 mm)
    parameter        [15:0] JUMP_THRESH_MM    = 16'd15   // Motion threshold (mm) for instant step tracking
)(
    input  wire        clk,
    input  wire        rst_n,

    // Raw calibrated readings from vl53l0x_ctrl
    input  wire        raw_valid,
    input  wire [15:0] raw_dist_mm,
    input  wire        raw_oor,

    // 1-clock pulse to trigger 8-sample 100mm reference offset calibration
    input  wire        cal_trigger,

    // Filtered & offset-compensated outputs
    output reg  [15:0] filt_dist_mm,
    output reg         filt_valid,
    output reg         filt_oor,
    output reg         cal_active,
    output reg  [2:0]  cal_progress
);

    // Offset calibration registers
    reg signed [15:0] offset_mm;
    reg        [19:0] cal_sum;
    reg        [2:0]  cal_cnt;
    reg               cal_finish_pending;
    reg        [15:0] cal_avg_reg;

    // 3-sample Median history + Q16.3 EMA accumulator
    reg [15:0] hist0;
    reg [15:0] hist1;
    reg [18:0] ema_q3;
    reg        filter_primed;

    // Pipeline stage registers
    reg        s1_valid;
    reg        s1_bypass;     // Bypass filter (OOR or during calibration)
    reg        s1_oor;
    reg [15:0] s1_corr_mm;

    reg        s2_valid;
    reg        s2_bypass;
    reg        s2_oor;
    reg        s2_prime_now;
    reg [15:0] s2_med_mm;
    reg [15:0] s2_ema_int;

    reg        s3_valid;
    reg        s3_bypass;
    reg        s3_oor;
    reg [15:0] s3_bypass_mm;

    // 3-element exact median function
    function [15:0] median3;
        input [15:0] a;
        input [15:0] b;
        input [15:0] c;
        begin
            if ((a >= b && a <= c) || (a >= c && a <= b))
                median3 = a;
            else if ((b >= a && b <= c) || (b >= c && b <= a))
                median3 = b;
            else
                median3 = c;
        end
    endfunction

    // Stage 1 combinational: Offset subtraction & saturation
    wire signed [16:0] adj_signed    = $signed({1'b0, raw_dist_mm}) - $signed({offset_mm[15], offset_mm});
    wire        [15:0] corr_mm       = (adj_signed <= 17'sd0)    ? 16'd0    :
                                       (adj_signed >  17'sd1999) ? 16'd1999 :
                                                                   adj_signed[15:0];
    wire        [19:0] cal_total_sum = cal_sum + {4'd0, raw_dist_mm};
    wire        [19:0] cal_avg_full  = (cal_total_sum + 20'd4) >> 3;

    // Calibration offset clamp (registered from cal_avg_reg on next cycle)
    wire signed [16:0] cal_off_raw   = $signed({1'b0, cal_avg_reg}) - $signed({1'b0, CAL_REF_MM});
    wire signed [15:0] cal_off_clamp = (cal_off_raw < -17'sd150) ? -16'sd150 :
                                       (cal_off_raw >  17'sd150) ?  16'sd150 :
                                                                    cal_off_raw[15:0];

    // Stage 2 combinational: Median-3 + integer EMA preview
    wire [15:0] med_mm_comb  = median3(s1_corr_mm, hist0, hist1);
    wire [15:0] ema_int_comb = (ema_q3 + 19'd4) >> 3;

    // Stage 3 combinational: Adaptive Q16.3 EMA update
    wire [15:0] jump_diff     = (s2_med_mm >= s2_ema_int) ? (s2_med_mm - s2_ema_int) : (s2_ema_int - s2_med_mm);
    wire [20:0] ema_weighted  = {2'b00, ema_q3} + {1'b0, ema_q3, 1'b0} + {2'b00, s2_med_mm, 3'b000} + 21'd2;
    wire [18:0] ema_q3_smooth = ema_weighted[20:2];
    wire [18:0] ema_q3_next   = (s2_prime_now || (jump_diff >= JUMP_THRESH_MM)) ? {s2_med_mm, 3'b000} : ema_q3_smooth;

    // Stage 4 combinational: Final rounded millimeter output
    wire [15:0] ema_out_round = (ema_q3 + 19'd4) >> 3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            offset_mm          <= DEFAULT_OFFSET_MM;
            cal_active         <= 1'b0;
            cal_sum            <= 20'd0;
            cal_cnt            <= 3'd0;
            cal_progress       <= 3'd0;
            cal_finish_pending <= 1'b0;
            cal_avg_reg        <= 16'd0;
            hist0              <= 16'd0;
            hist1              <= 16'd0;
            ema_q3             <= 19'd0;
            filter_primed      <= 1'b0;
            s1_valid           <= 1'b0;
            s1_bypass          <= 1'b0;
            s1_oor             <= 1'b0;
            s1_corr_mm         <= 16'd0;
            s2_valid           <= 1'b0;
            s2_bypass          <= 1'b0;
            s2_oor             <= 1'b0;
            s2_prime_now       <= 1'b0;
            s2_med_mm          <= 16'd0;
            s2_ema_int         <= 16'd0;
            s3_valid           <= 1'b0;
            s3_bypass          <= 1'b0;
            s3_oor             <= 1'b0;
            s3_bypass_mm       <= 16'd0;
            filt_dist_mm       <= 16'd0;
            filt_valid         <= 1'b0;
            filt_oor           <= 1'b0;
        end else begin
            // Default pipeline valid pulses
            s1_valid           <= 1'b0;
            s2_valid           <= 1'b0;
            s3_valid           <= 1'b0;
            filt_valid         <= 1'b0;
            cal_finish_pending <= 1'b0;

            // Apply newly computed calibration offset on cycle after 8th sample
            if (cal_finish_pending) begin
                offset_mm <= cal_off_clamp;
            end

            // Trigger 8-sample 100mm reference calibration on button press
            if (cal_trigger && !cal_active) begin
                cal_active   <= 1'b1;
                cal_sum      <= 20'd0;
                cal_cnt      <= 3'd0;
                cal_progress <= 3'd0;
            end

            // -----------------------------------------------------------------
            // Pipeline Stage 1: Offset compensation & calibration accumulation
            // -----------------------------------------------------------------
            if (raw_valid) begin
                s1_valid <= 1'b1;
                s1_oor   <= raw_oor;

                if (cal_active) begin
                    s1_bypass <= 1'b1;
                    if (!raw_oor && (cal_cnt == 3'd7)) begin
                        cal_avg_reg        <= cal_avg_full[15:0];
                        cal_finish_pending <= 1'b1;
                        cal_active         <= 1'b0;
                        cal_cnt            <= 3'd0;
                        cal_progress       <= 3'd7;
                        s1_corr_mm         <= CAL_REF_MM;
                    end else begin
                        s1_corr_mm <= raw_dist_mm;
                        if (!raw_oor) begin
                            cal_sum      <= cal_total_sum;
                            cal_cnt      <= cal_cnt + 1'b1;
                            cal_progress <= cal_cnt + 1'b1;
                        end
                    end
                end else if (raw_oor) begin
                    s1_bypass  <= 1'b1;
                    s1_corr_mm <= raw_dist_mm;
                end else begin
                    s1_bypass  <= 1'b0;
                    s1_corr_mm <= corr_mm;
                end
            end

            // -----------------------------------------------------------------
            // Pipeline Stage 2: 3-Sample Median Filter & History Update
            // -----------------------------------------------------------------
            if (s1_valid) begin
                s2_valid  <= 1'b1;
                s2_bypass <= s1_bypass;
                s2_oor    <= s1_oor;

                if (s1_bypass) begin
                    // Reset filter priming on OOR or calibration
                    filter_primed <= 1'b0;
                    s2_prime_now  <= 1'b0;
                    s2_med_mm     <= s1_corr_mm;
                    s2_ema_int    <= s1_corr_mm;
                end else if (!filter_primed) begin
                    hist0         <= s1_corr_mm;
                    hist1         <= s1_corr_mm;
                    filter_primed <= 1'b1;
                    s2_prime_now  <= 1'b1;
                    s2_med_mm     <= s1_corr_mm;
                    s2_ema_int    <= s1_corr_mm;
                end else begin
                    hist1        <= hist0;
                    hist0        <= s1_corr_mm;
                    s2_prime_now <= 1'b0;
                    s2_med_mm    <= med_mm_comb;
                    s2_ema_int   <= ema_int_comb;
                end
            end

            // -----------------------------------------------------------------
            // Pipeline Stage 3: Adaptive Q16.3 EMA Update
            // -----------------------------------------------------------------
            if (s2_valid) begin
                s3_valid     <= 1'b1;
                s3_bypass    <= s2_bypass;
                s3_oor       <= s2_oor;
                s3_bypass_mm <= s2_med_mm;

                if (!s2_bypass) begin
                    ema_q3 <= ema_q3_next;
                end
            end

            // -----------------------------------------------------------------
            // Pipeline Stage 4: Final Rounded Output
            // -----------------------------------------------------------------
            if (s3_valid) begin
                filt_valid   <= 1'b1;
                filt_oor     <= s3_oor;
                filt_dist_mm <= s3_bypass ? s3_bypass_mm : ema_out_round;
            end
        end
    end

endmodule
