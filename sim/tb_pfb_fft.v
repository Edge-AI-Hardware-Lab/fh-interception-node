// tb_pfb_fft.v -- testbench: channel bin map of the filter bank and FFT (one tone per channel).
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_pfb_fft;

`include "binsweep.vh"

    localparam integer M  = 128;
    localparam integer MW = 7;
    localparam integer W  = 18;

    reg clk  = 1'b0;
    reg rstn = 1'b0;
    reg srst = 1'b0;
    always #2.5 clk = ~clk;

    reg  [31:0] stim [0:NSAMP-1];
    reg  [31:0] widx;
    reg         sv;
    wire        sr;

    wire signed [W-1:0]  fir_i, fir_q;
    wire                 fir_v;

    p1_pfb_fir #(.M(M), .MW(MW), .K(8), .LANES(4), .DW(16), .CW(18),
                 .CFRAC(16), .OW(W)) dut_fir (
        .clk(clk), .rstn(rstn), .srst(srst),
        .s_i(stim[widx][15:0]), .s_q(stim[widx][31:16]),
        .s_valid(sv), .s_ready(sr),
        .m_i(fir_i), .m_q(fir_q), .m_valid(fir_v), .m_last(), .m_br());

    wire signed [W-1:0] fft_i, fft_q;
    wire                fft_v;
    wire        [6:0]   fft_idx;

    p1_fft128 #(.W(W), .TWFRAC(16)) dut_fft (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(fir_i), .xq(fir_q), .xv(fir_v),
        .yi(fft_i), .yq(fft_q), .yv(fft_v), .yidx(fft_idx));

    wire [MW-1:0] ch = {fft_idx[0], fft_idx[1], fft_idx[2], fft_idx[3],
                        fft_idx[4], fft_idx[5], fft_idx[6]};

    localparam integer KTAP    = 8;
    localparam integer MAX_BAD = M * (KTAP - 1);

    reg  [63:0] pwr [0:M-1];
    reg         chk_pend;
    integer     i, best, nfr, nchange, nbad, nord, nchk;
    integer     prev_peak;
    reg  [63:0] bestp, secp, pv, ratio, worst_ratio;

    reg  [63:0] pkmax [0:M-1];
    reg  [63:0] flat_hi, flat_lo, flat_ppm;
    integer     nflat;

    initial begin
        $readmemh("stim_binsweep.hex", stim);
        for (i = 0; i < M; i = i + 1) pwr[i] = 64'd0;
        for (i = 0; i < M; i = i + 1) pkmax[i] = 64'd0;
        nfr = 0; nchange = 0; nbad = 0; nord = 0; nchk = 0;
        worst_ratio = {64{1'b1}};
        prev_peak = -1;
        widx = 0; sv = 1'b0; chk_pend = 1'b0;
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (5) @(posedge clk);
        sv = 1'b1;
    end

    always @(posedge clk) begin
        if (rstn && sv && sr) begin
            if (widx == (NSAMP-1)) sv <= 1'b0;
            else                   widx <= widx + 1;
        end
    end

    always @(posedge clk) begin
        chk_pend <= 1'b0;
        if (rstn && fft_v) begin
            pwr[ch] <= (fft_i * fft_i) + (fft_q * fft_q);
            if (fft_idx == 7'd127) begin
                nfr      <= nfr + 1;
                chk_pend <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (chk_pend) begin
            best = 0; bestp = 64'd0; secp = 64'd0;
            for (i = 0; i < M; i = i + 1) begin
                pv = pwr[i];
                if (pv > bestp) begin
                    secp = bestp; bestp = pv; best = i;
                end else if (pv > secp) begin
                    secp = pv;
                end
            end
            nchk = nchk + 1;

            if ((secp * 10000) > bestp) begin
                nbad = nbad + 1;
            end else begin
                ratio = (secp == 64'd0) ? {64{1'b1}} : (bestp / secp);
                if (ratio < worst_ratio) worst_ratio = ratio;
                if (bestp > pkmax[best]) pkmax[best] = bestp;
                if (prev_peak >= 0 && best != prev_peak) begin
                    nchange = nchange + 1;
                    if (best != ((prev_peak + 1) % M)) begin
                        nord = nord + 1;
                        $display("BINMAP ORDER FAIL: %0d -> %0d (frame %0d)",
                                 prev_peak, best, nfr);
                    end
                end
                prev_peak = best;
            end
        end
    end

    initial begin
        repeat (2*NSAMP + 8000) @(posedge clk);
        $display("---------------------------------------------");
        $display("frames checked        : %0d", nchk);
        $display("clean frames          : %0d", nchk - nbad);
        $display("low-rejection frames  : %0d (tone transitions)", nbad);
        $display("peak-bin advances     : %0d (expected %0d)", nchange, M-1);
        $display("order violations      : %0d", nord);
        $display("transitional budget   : %0d (M*(K-1))", MAX_BAD);
        $display("worst clean rejection : %0d x in power (>= %0d required)",
                 worst_ratio, 10000);
        flat_hi = 64'd0; flat_lo = {64{1'b1}}; nflat = 0;
        for (i = 0; i < M; i = i + 1) begin
            if (pkmax[i] != 64'd0) begin
                nflat = nflat + 1;
                if (pkmax[i] > flat_hi) flat_hi = pkmax[i];
                if (pkmax[i] < flat_lo) flat_lo = pkmax[i];
            end
        end
        flat_ppm = (flat_lo == 64'd0) ? {64{1'b1}} : ((flat_hi * 1000) / flat_lo);
        $display("channels with a peak   : %0d of %0d", nflat, M);
        $display("settled peak power    : lo %0d  hi %0d", flat_lo, flat_hi);
        $display("bank flatness         : %0d per mille of power (1000 = perfectly flat, <= %0d required)",
                 flat_ppm, 2000);
        if ((nord == 0) && (nchange >= (M-1)) && (nbad <= MAX_BAD)
            && (nflat == M) && (flat_ppm <= 2000))
            $display("PFB_FFT_PASS");
        else
            $display("PFB_FFT_FAIL");
        $display("---------------------------------------------");
        $finish;
    end

endmodule
