`timescale 1ns/1ps
`include "radar_params.vh"

// ============================================================================
// tb_mf_echo_delay.v
//
// Range-coverage regression for matched_filter_multi_segment (SHORT/MEDIUM).
//
// Feeds a continuous receive stream that starts on the chirp_pulse clock and
// contains one echo: the transmitted chirp delayed by DELAY samples
// (1 sample = 10 ns = 1.5 m of range), attenuated by ATTEN bits:
//     x[n] = chirp[n - DELAY] >>> ATTEN   for DELAY <= n < DELAY + CHIRP_LEN
// and checks that the matched-filter peak lands at output sample DELAY.
//
// Guards against the receive window collapsing to the transmit pulse: with a
// capture of only CHIRP_LEN samples, an echo at DELAY >= CHIRP_LEN produces
// an all-zero output.
//
// Wiring mirrors tb_rxb_fullchain_latency.v (production multi_segment +
// chirp_reference_rom + 1-FF ref alignment).
//
// Compile-time knobs:  -DWAVE=0 (SHORT) | 1 (MEDIUM)   -DDELAY=<samples>
//                      -DATTEN=<right shift>   (default 3 = -18 dB, no clipping)
// ============================================================================
`ifndef WAVE
  `define WAVE 0
`endif
`ifndef DELAY
  `define DELAY 300
`endif
`ifndef ATTEN
  `define ATTEN 3
`endif

module tb_mf_echo_delay;
    localparam FFT_SIZE  = `RP_FFT_SIZE;                // 2048
    localparam CHIRP_LEN = (`WAVE == 1) ? 500 : 100;    // MEDIUM 5 us / SHORT 1 us
    localparam NFEED     = FFT_SIZE + 64;               // receive stream length
    localparam TOL       = 1;                           // allowed peak error (samples)

    reg clk = 0, reset_n = 0;
    always #5 clk = ~clk;

    reg  signed [17:0] ddc_i = 0, ddc_q = 0;
    reg                ddc_valid = 0, chirp_pulse = 0;
    reg  [1:0]         wave_sel_r = `WAVE;
    wire [1:0]         segment_request;
    wire [10:0]        sample_addr_out;
    wire               mem_request, mem_ready;
    wire [15:0]        ref_i_raw, ref_q_raw;
    wire signed [15:0] pc_i, pc_q;
    wire               pc_valid;
    wire [3:0]         ms_status;

    chirp_reference_rom rom (
        .clk(clk), .reset_n(reset_n), .wave_sel(wave_sel_r),
        .segment_select(segment_request), .mem_request(mem_request),
        .sample_addr(sample_addr_out), .ref_i(ref_i_raw), .ref_q(ref_q_raw),
        .mem_ready(mem_ready));

    reg [15:0] ref_i_d = 0, ref_q_d = 0;
    always @(posedge clk) begin ref_i_d <= ref_i_raw; ref_q_d <= ref_q_raw; end

    matched_filter_multi_segment mf (
        .clk(clk), .reset_n(reset_n),
        .ddc_i(ddc_i), .ddc_q(ddc_q), .ddc_valid(ddc_valid),
        .wave_sel(wave_sel_r), .chirp_counter(6'd0), .chirp_pulse(chirp_pulse),
        .ref_chirp_real(ref_i_d), .ref_chirp_imag(ref_q_d),
        .segment_request(segment_request), .sample_addr_out(sample_addr_out),
        .mem_request(mem_request), .mem_ready(mem_ready),
        .pc_i_w(pc_i), .pc_q_w(pc_q), .pc_valid_w(pc_valid), .status(ms_status));

    reg signed [15:0] cap_i [0:FFT_SIZE-1];
    reg signed [15:0] cap_q [0:FFT_SIZE-1];
    integer nout = 0;
    always @(posedge clk)
        if (pc_valid && nout < FFT_SIZE) begin
            cap_i[nout] <= pc_i; cap_q[nout] <= pc_q; nout <= nout + 1;
        end

    reg [15:0] chirp_i [0:FFT_SIZE-1];
    reg [15:0] chirp_q [0:FFT_SIZE-1];
    integer n, s, k, v, a, pk, pkbin, tot, err;

    initial begin
        if (`WAVE == 1) begin
            $readmemh("rx_medium_i.mem", chirp_i);
            $readmemh("rx_medium_q.mem", chirp_q);
        end else begin
            $readmemh("rx_short_i.mem", chirp_i);
            $readmemh("rx_short_q.mem", chirp_q);
        end

        repeat (8) @(posedge clk); reset_n = 1; repeat (8) @(posedge clk);
        $display("[ECHO] wave=%0s delay=%0d samples (%0d m) atten=%0d bits",
                 (`WAVE == 1) ? "MEDIUM" : "SHORT", `DELAY, (`DELAY * 3) / 2, `ATTEN);

        @(posedge clk);
        #1 chirp_pulse = 1;
        for (n = 0; n < NFEED; n = n + 1) begin
            s = n - `DELAY;
            if (s >= 0 && s < CHIRP_LEN) begin
                ddc_i = $signed({{2{chirp_i[s][15]}}, chirp_i[s]}) >>> `ATTEN;
                ddc_q = $signed({{2{chirp_q[s][15]}}, chirp_q[s]}) >>> `ATTEN;
            end else begin
                ddc_i = 0; ddc_q = 0;
            end
            ddc_valid = 1;
            @(posedge clk);
            #1 chirp_pulse = 0;
        end
        ddc_valid = 0; ddc_i = 0; ddc_q = 0;

        for (k = 0; k < 3000000 && nout < FFT_SIZE; k = k + 1)
            @(posedge clk);

        if (nout < FFT_SIZE) begin
            $display("[FAIL] Timeout: %0d / %0d matched-filter outputs", nout, FFT_SIZE);
        end else begin
            pk = 0; pkbin = 0; tot = 0;
            for (k = 0; k < FFT_SIZE; k = k + 1) begin
                v = $signed(cap_i[k]); a = (v < 0) ? -v : v;
                v = $signed(cap_q[k]); a = a + ((v < 0) ? -v : v);
                tot = tot + a;
                if (a > pk) begin pk = a; pkbin = k; end
            end
            $display("[ECHO] peak at sample %0d, |I|+|Q| peak=%0d mean=%0d",
                     pkbin, pk, tot / FFT_SIZE);
            err = pkbin - `DELAY;
            if (err < 0) err = -err;
            if (err > FFT_SIZE / 2) err = FFT_SIZE - err;   // circular distance
            if (tot == 0)
                $display("[FAIL] All-zero matched-filter output (echo outside capture window)");
            else if (err > TOL)
                $display("[FAIL] Peak at sample %0d, expected %0d +/- %0d", pkbin, `DELAY, TOL);
            else
                $display("[PASS] Echo at %0d samples (%0d m) peaks at sample %0d",
                         `DELAY, (`DELAY * 3) / 2, pkbin);
            if (pk * FFT_SIZE > 20 * tot)
                $display("[PASS] Peak/mean > 20 (%0d)", pk * FFT_SIZE / tot);
            else
                $display("[FAIL] Peak/mean too low (%0d)", (tot > 0) ? pk * FFT_SIZE / tot : 0);
        end
        $finish;
    end

    initial begin #200000000; $display("[FAIL] Hard simulation timeout"); $finish; end
endmodule
