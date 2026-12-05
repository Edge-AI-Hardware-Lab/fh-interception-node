// p1_detect.v -- per-channel noise floor tracker and hysteresis threshold detector.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_detect #(
    parameter integer M   = 128,
    parameter integer MW  = 7,
    parameter integer LW  = 10,
    parameter integer NW  = 14
)(
    input  wire            clk,
    input  wire            rstn,
    input  wire            srst,

    input  wire [LW-1:0]   i_pw,
    input  wire [MW-1:0]   i_ch,
    input  wire            i_valid,
    input  wire            i_sof,
    input  wire            i_eof,
    input  wire [31:0]     i_frame,

    input  wire [MW-1:0]   win_lo,
    input  wire [MW-1:0]   win_hi,
    input  wire            blind,

    input  wire [11:0]     thr_hi,
    input  wire [11:0]     thr_lo,
    input  wire [7:0]      nf_up,
    input  wire [7:0]      nf_dn,
    input  wire [15:0]     nf_unfreeze,

    output reg  [LW-1:0]   o_pw,
    output reg  [MW-1:0]   o_ch,
    output reg             o_act,
    output reg             o_valid,
    output reg             o_sof,
    output reg             o_eof,
    output reg  [31:0]     o_frame,
    output reg  [LW-1:0]   o_nf
);
    integer ii;

    reg [NW-1:0] nfacc [0:M-1];
    reg          actm  [0:M-1];
    reg [15:0]   holdm [0:M-1];

    localparam [NW-1:0] NF_INIT = {2'b01, {(NW-2){1'b0}}};

    reg           init_run;
    reg [MW-1:0]  init_cnt;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            init_run <= 1'b1;
            init_cnt <= {MW{1'b0}};
        end else if (init_run) begin
            init_cnt <= init_cnt + 1'b1;
            if (init_cnt == (M-1)) init_run <= 1'b0;
        end
    end

    reg [LW-1:0] s0_pw;
    reg [MW-1:0] s0_ch;
    reg          s0_v, s0_sof, s0_eof, s0_obs;
    reg [31:0]   s0_frame;
    reg [NW-1:0] s0_nfacc;
    reg          s0_act;
    reg [15:0]   s0_hold;

    wire in_win = (i_ch >= win_lo) && (i_ch <= win_hi);
    wire observ = in_win & ~blind;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            s0_v <= 1'b0;  s0_sof <= 1'b0;  s0_eof <= 1'b0;
        end else begin
            s0_v     <= i_valid & ~init_run;
            s0_sof   <= i_sof;
            s0_eof   <= i_eof;
            s0_pw    <= i_pw;
            s0_ch    <= i_ch;
            s0_frame <= i_frame;
            s0_obs   <= observ;
            s0_nfacc <= nfacc[i_ch];
            s0_act   <= actm[i_ch];
            s0_hold  <= holdm[i_ch];
        end
    end

    wire [LW-1:0] nf_now = s0_nfacc[NW-1 -: LW];

    wire [11:0] pw_x  = {2'b00, s0_pw};
    wire [11:0] nf_x  = {2'b00, nf_now};
    wire [12:0] t_hi  = {1'b0, nf_x} + {1'b0, thr_hi};
    wire [12:0] t_lo  = {1'b0, nf_x} + {1'b0, thr_lo};

    wire act_next = s0_obs ? (s0_act ? ({1'b0, pw_x} > t_lo)
                                     : ({1'b0, pw_x} > t_hi))
                           : 1'b0;

    wire        unfreeze = (s0_hold >= nf_unfreeze);
    wire        nf_en    = s0_obs & (~s0_act | unfreeze);
    wire        pw_above = (s0_pw > nf_now);

    wire [NW-1:0] nf_inc = s0_nfacc + {{(NW-8){1'b0}}, nf_up};
    wire [NW-1:0] nf_dec = s0_nfacc - {{(NW-8){1'b0}}, nf_dn};
    wire          inc_ovf = (nf_inc < s0_nfacc);
    wire          dec_unf = (nf_dec > s0_nfacc);
    wire [NW-1:0] nf_new = ~nf_en   ? s0_nfacc :
                            pw_above ? (inc_ovf ? {NW{1'b1}} : nf_inc)
                                     : (dec_unf ? {NW{1'b0}} : nf_dec);

    wire [15:0] hold_new = act_next ? ((s0_hold == 16'hFFFF) ? 16'hFFFF
                                                            : s0_hold + 16'd1)
                                    : 16'd0;

    always @(posedge clk) begin
        if (init_run) begin
            nfacc[init_cnt] <= NF_INIT;
            actm [init_cnt] <= 1'b0;
            holdm[init_cnt] <= 16'd0;
        end else if (s0_v) begin
            nfacc[s0_ch] <= nf_new;
            actm [s0_ch] <= act_next;
            holdm[s0_ch] <= hold_new;
        end
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            o_valid <= 1'b0;  o_sof <= 1'b0;  o_eof <= 1'b0;  o_act <= 1'b0;
        end else begin
            o_valid <= s0_v;
            o_sof   <= s0_sof;
            o_eof   <= s0_eof;
            o_pw    <= s0_pw;
            o_ch    <= s0_ch;
            o_frame <= s0_frame;
            o_act   <= act_next;
            o_nf    <= nf_now;
        end
    end

    initial begin
        for (ii = 0; ii < M; ii = ii + 1) begin
            nfacc[ii] = NF_INIT;  actm[ii] = 1'b0;  holdm[ii] = 16'd0;
        end
    end

endmodule
