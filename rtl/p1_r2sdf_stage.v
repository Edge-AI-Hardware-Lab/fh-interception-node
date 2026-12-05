// p1_r2sdf_stage.v -- one radix-2 single-path delay-feedback FFT stage.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_r2sdf_stage #(
    parameter integer DEPTH  = 64,
    parameter integer LGD    = 6,
    parameter integer W      = 18,
    parameter integer HAS_TW = 1,
    parameter integer MJ     = 0,
    parameter integer TWFRAC = 16
)(
    input  wire                clk,
    input  wire                rstn,
    input  wire                srst,

    input  wire signed [W-1:0] xi,
    input  wire signed [W-1:0] xq,
    input  wire                xv,

    output reg  signed [W-1:0] yi,
    output reg  signed [W-1:0] yq,
    output reg                 yv,

    output wire        [5:0]   tw_idx,
    input  wire signed [W-1:0] tw_re,
    input  wire signed [W-1:0] tw_im
);
    integer ii;

    reg  [6:0] cnt;
    wire       ctrl = cnt[LGD];
    assign     tw_idx = cnt[5:0] & (DEPTH - 1);

    always @(posedge clk) begin
        if (!rstn || srst) cnt <= 7'd0;
        else if (xv)       cnt <= cnt + 7'd1;
    end

    reg  [2*W-1:0] fifo [0:DEPTH-1];
    reg  [5:0]     ptr;
    wire [2*W-1:0] fo   = fifo[ptr];
    wire signed [W-1:0] fo_i = fo[W-1:0];
    wire signed [W-1:0] fo_q = fo[2*W-1:W];

    wire signed [W:0] ai = {fo_i[W-1], fo_i};
    wire signed [W:0] aq = {fo_q[W-1], fo_q};
    wire signed [W:0] bi = {xi[W-1],  xi};
    wire signed [W:0] bq = {xq[W-1],  xq};

    wire signed [W:0] sum_i = ai + bi;
    wire signed [W:0] sum_q = aq + bq;
    wire signed [W:0] dif_i = ai - bi;
    wire signed [W:0] dif_q = aq - bq;

    wire signed [W-1:0] add_i = sum_i[W:1];
    wire signed [W-1:0] add_q = sum_q[W:1];
    wire signed [W-1:0] sub_i = dif_i[W:1];
    wire signed [W-1:0] sub_q = dif_q[W:1];

    wire signed [W-1:0] tw_i, tw_q;

    generate
    if (HAS_TW) begin : g_tw
        localparam integer PWD = 2*W;
        (* use_dsp = "yes" *) wire signed [PWD-1:0] m_rr = sub_i * tw_re;
        (* use_dsp = "yes" *) wire signed [PWD-1:0] m_ii = sub_q * tw_im;
        (* use_dsp = "yes" *) wire signed [PWD-1:0] m_ri = sub_i * tw_im;
        (* use_dsp = "yes" *) wire signed [PWD-1:0] m_ir = sub_q * tw_re;

        wire signed [PWD:0] RNDT = {{(PWD+1-TWFRAC){1'b0}}, 1'b1,
                                    {(TWFRAC-1){1'b0}}};
        wire signed [PWD:0] rr = (m_rr - m_ii) + RNDT;
        wire signed [PWD:0] ri = (m_ri + m_ir) + RNDT;
        wire signed [PWD:0] sr = rr >>> TWFRAC;
        wire signed [PWD:0] si = ri >>> TWFRAC;
        wire signed [PWD:0] SP = {{(PWD+1-W){1'b0}}, 1'b0, {(W-1){1'b1}}};
        wire signed [PWD:0] SN = {{(PWD+1-W){1'b1}}, 1'b1, {(W-1){1'b0}}};
        assign tw_i = (sr > SP) ? {1'b0,{(W-1){1'b1}}} :
                      (sr < SN) ? {1'b1,{(W-1){1'b0}}} : sr[W-1:0];
        assign tw_q = (si > SP) ? {1'b0,{(W-1){1'b1}}} :
                      (si < SN) ? {1'b1,{(W-1){1'b0}}} : si[W-1:0];
    end else if (MJ) begin : g_mj

        wire mj_on = tw_idx[0];
        wire signed [W-1:0] neg_i = (sub_i == {1'b1,{(W-1){1'b0}}}) ?
                                    {1'b0,{(W-1){1'b1}}} : -sub_i;
        assign tw_i = mj_on ? sub_q : sub_i;
        assign tw_q = mj_on ? neg_i : sub_q;
    end else begin : g_none
        assign tw_i = sub_i;
        assign tw_q = sub_q;
    end
    endgenerate

    wire [2*W-1:0] fin = ctrl ? {tw_q, tw_i} : {xq, xi};

    always @(posedge clk) begin
        if (!rstn || srst) begin
            ptr <= 6'd0;
            yv  <= 1'b0;
            yi  <= {W{1'b0}};
            yq  <= {W{1'b0}};
        end else begin
            yv <= xv;
            if (xv) begin
                fifo[ptr] <= fin;
                ptr <= (ptr == (DEPTH-1)) ? 6'd0 : (ptr + 6'd1);
                yi  <= ctrl ? add_i : fo_i;
                yq  <= ctrl ? add_q : fo_q;
            end
        end
    end

    initial begin
        ptr = 0; cnt = 0; yv = 0; yi = 0; yq = 0;
        for (ii = 0; ii < DEPTH; ii = ii + 1) fifo[ii] = 0;
    end

endmodule
