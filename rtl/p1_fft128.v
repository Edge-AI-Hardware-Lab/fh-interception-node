// p1_fft128.v -- 128-point radix-2 single-path delay-feedback FFT, one complex sample per clock.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_fft128 #(
    parameter integer W      = 18,
    parameter integer TWFRAC = 16
)(
    input  wire                clk,
    input  wire                rstn,
    input  wire                srst,

    input  wire signed [W-1:0] xi,
    input  wire signed [W-1:0] xq,
    input  wire                xv,

    output wire signed [W-1:0] yi,
    output wire signed [W-1:0] yq,
    output wire                yv,
    output reg         [6:0]   yidx
);
    integer ii;

    reg signed [W-1:0] twre0 [0:63];  reg signed [W-1:0] twim0 [0:63];
    reg signed [W-1:0] twre1 [0:31];  reg signed [W-1:0] twim1 [0:31];
    reg signed [W-1:0] twre2 [0:15];  reg signed [W-1:0] twim2 [0:15];
    reg signed [W-1:0] twre3 [0:7];   reg signed [W-1:0] twim3 [0:7];
    reg signed [W-1:0] twre4 [0:3];   reg signed [W-1:0] twim4 [0:3];

    initial begin
        `include "fft_tw.vh"
    end

    wire signed [W-1:0] tw_re0, tw_im0, tw_re1, tw_im1, tw_re2, tw_im2;
    wire signed [W-1:0] tw_re3, tw_im3, tw_re4, tw_im4;

    wire signed [W-1:0] si [0:7];
    wire signed [W-1:0] sq [0:7];
    wire                sv [0:7];
    wire        [5:0]   ti [0:6];

    assign tw_re0 = twre0[ti[0][5:0]];  assign tw_im0 = twim0[ti[0][5:0]];
    assign tw_re1 = twre1[ti[1][4:0]];  assign tw_im1 = twim1[ti[1][4:0]];
    assign tw_re2 = twre2[ti[2][3:0]];  assign tw_im2 = twim2[ti[2][3:0]];
    assign tw_re3 = twre3[ti[3][2:0]];  assign tw_im3 = twim3[ti[3][2:0]];
    assign tw_re4 = twre4[ti[4][1:0]];  assign tw_im4 = twim4[ti[4][1:0]];

    assign si[0] = xi;
    assign sq[0] = xq;
    assign sv[0] = xv;

    p1_r2sdf_stage #(.DEPTH(64), .LGD(6), .W(W), .HAS_TW(1), .MJ(0),
                     .TWFRAC(TWFRAC)) u0 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[0]), .xq(sq[0]), .xv(sv[0]),
        .yi(si[1]), .yq(sq[1]), .yv(sv[1]),
        .tw_idx(ti[0]), .tw_re(tw_re0), .tw_im(tw_im0));

    p1_r2sdf_stage #(.DEPTH(32), .LGD(5), .W(W), .HAS_TW(1), .MJ(0),
                     .TWFRAC(TWFRAC)) u1 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[1]), .xq(sq[1]), .xv(sv[1]),
        .yi(si[2]), .yq(sq[2]), .yv(sv[2]),
        .tw_idx(ti[1]), .tw_re(tw_re1), .tw_im(tw_im1));

    p1_r2sdf_stage #(.DEPTH(16), .LGD(4), .W(W), .HAS_TW(1), .MJ(0),
                     .TWFRAC(TWFRAC)) u2 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[2]), .xq(sq[2]), .xv(sv[2]),
        .yi(si[3]), .yq(sq[3]), .yv(sv[3]),
        .tw_idx(ti[2]), .tw_re(tw_re2), .tw_im(tw_im2));

    p1_r2sdf_stage #(.DEPTH(8), .LGD(3), .W(W), .HAS_TW(1), .MJ(0),
                     .TWFRAC(TWFRAC)) u3 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[3]), .xq(sq[3]), .xv(sv[3]),
        .yi(si[4]), .yq(sq[4]), .yv(sv[4]),
        .tw_idx(ti[3]), .tw_re(tw_re3), .tw_im(tw_im3));

    p1_r2sdf_stage #(.DEPTH(4), .LGD(2), .W(W), .HAS_TW(1), .MJ(0),
                     .TWFRAC(TWFRAC)) u4 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[4]), .xq(sq[4]), .xv(sv[4]),
        .yi(si[5]), .yq(sq[5]), .yv(sv[5]),
        .tw_idx(ti[4]), .tw_re(tw_re4), .tw_im(tw_im4));

    p1_r2sdf_stage #(.DEPTH(2), .LGD(1), .W(W), .HAS_TW(0), .MJ(1),
                     .TWFRAC(TWFRAC)) u5 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[5]), .xq(sq[5]), .xv(sv[5]),
        .yi(si[6]), .yq(sq[6]), .yv(sv[6]),
        .tw_idx(ti[5]), .tw_re({W{1'b0}}), .tw_im({W{1'b0}}));

    p1_r2sdf_stage #(.DEPTH(1), .LGD(0), .W(W), .HAS_TW(0), .MJ(0),
                     .TWFRAC(TWFRAC)) u6 (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(si[6]), .xq(sq[6]), .xv(sv[6]),
        .yi(si[7]), .yq(sq[7]), .yv(sv[7]),
        .tw_idx(ti[6]), .tw_re({W{1'b0}}), .tw_im({W{1'b0}}));

    assign yi = si[7];
    assign yq = sq[7];
    assign yv = sv[7];

    always @(posedge clk) begin
        if (!rstn || srst) yidx <= 7'd1;
        else if (sv[7])    yidx <= yidx + 7'd1;
    end

endmodule
