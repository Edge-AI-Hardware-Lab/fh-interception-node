// p1_maglog.v -- channel power in the log domain (Q6.4) and bit-reverse reordering to channel order.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_maglog #(
    parameter integer M   = 128,
    parameter integer MW  = 7,
    parameter integer W   = 18,
    parameter integer LW  = 10
)(
    input  wire                clk,
    input  wire                rstn,
    input  wire                srst,

    input  wire signed [W-1:0] xi,
    input  wire signed [W-1:0] xq,
    input  wire                xv,
    input  wire        [MW-1:0] xidx,

    output reg  [LW-1:0]       o_pw,
    output reg  [MW-1:0]       o_ch,
    output reg                 o_valid,
    output reg                 o_sof,
    output reg                 o_eof,
    output reg  [31:0]         o_frame
);
    integer ii;

    localparam integer PWW = 2*W + 1;

    (* use_dsp = "yes" *) wire signed [2*W-1:0] sq_i = xi * xi;
    (* use_dsp = "yes" *) wire signed [2*W-1:0] sq_q = xq * xq;

    wire [PWW-1:0] pw2_w = {1'b0, sq_i[2*W-1:0]} + {1'b0, sq_q[2*W-1:0]};

    reg  [PWW-1:0] pw2;
    reg            pw2_v;
    reg  [MW-1:0]  pw2_idx;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            pw2_v <= 1'b0;  pw2 <= {PWW{1'b0}};
        end else begin
            pw2_v   <= xv;
            pw2_idx <= xidx;
            pw2     <= pw2_w;
        end
    end

    reg  [5:0] expo;
    reg  [3:0] mant;
    reg        found;
    always @(*) begin
        expo  = 6'd0;
        mant  = 4'd0;
        found = 1'b0;
        for (ii = PWW-1; ii >= 1; ii = ii - 1) begin
            if (pw2[ii] && !found) begin
                found = 1'b1;
                expo  = ii[5:0];

                mant  = (ii >= 4) ? pw2[ii-1 -: 4] : 4'd0;
            end
        end
    end

    reg [1:0] corr [0:15];
    initial begin
        corr[0]=2'd0; corr[1]=2'd0; corr[2]=2'd1; corr[3]=2'd1;
        corr[4]=2'd1; corr[5]=2'd1; corr[6]=2'd1; corr[7]=2'd1;
        corr[8]=2'd1; corr[9]=2'd1; corr[10]=2'd1; corr[11]=2'd1;
        corr[12]=2'd1; corr[13]=2'd1; corr[14]=2'd1; corr[15]=2'd0;
    end

    wire [LW-1:0] log_raw = {expo, mant} + {{(LW-2){1'b0}}, corr[mant]};
    wire          pw_zero = (pw2 == {PWW{1'b0}});
    wire [LW-1:0] log_val = pw_zero ? {LW{1'b0}} : log_raw;

    wire [MW-1:0] wr_ch = {pw2_idx[0], pw2_idx[1], pw2_idx[2], pw2_idx[3],
                           pw2_idx[4], pw2_idx[5], pw2_idx[6]};

    reg [LW-1:0] fb0 [0:M-1];
    reg [LW-1:0] fb1 [0:M-1];

    reg           wbank;
    reg [MW-1:0]  wcnt;
    reg           rd_run;
    reg [MW-1:0]  rcnt;
    reg           rbank;
    reg [31:0]    frame_cnt;
    reg [31:0]    rframe;

    wire wr_last = pw2_v & (wcnt == (M-1));

    always @(posedge clk) begin
        if (!rstn || srst) begin
            wbank <= 1'b0;  wcnt <= {MW{1'b0}};  frame_cnt <= 32'd0;
            rd_run <= 1'b0; rcnt <= {MW{1'b0}};  rbank <= 1'b0;
            rframe <= 32'd0;
        end else begin
            if (pw2_v) begin
                if (wbank) fb1[wr_ch] <= log_val;
                else       fb0[wr_ch] <= log_val;
                wcnt <= wcnt + 1'b1;
                if (wr_last) begin
                    wbank     <= ~wbank;
                    frame_cnt <= frame_cnt + 32'd1;

                    rd_run    <= 1'b1;
                    rbank     <= wbank;
                    rcnt      <= {MW{1'b0}};
                    rframe    <= frame_cnt;
                end
            end
            if (rd_run) begin
                rcnt <= rcnt + 1'b1;
                if (rcnt == (M-1)) rd_run <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            o_valid <= 1'b0;  o_sof <= 1'b0;  o_eof <= 1'b0;
            o_pw <= {LW{1'b0}};  o_ch <= {MW{1'b0}};  o_frame <= 32'd0;
        end else begin
            o_valid <= rd_run;
            o_ch    <= rcnt;
            o_sof   <= rd_run & (rcnt == {MW{1'b0}});
            o_eof   <= rd_run & (rcnt == (M-1));
            o_frame <= rframe;
            o_pw    <= rbank ? fb1[rcnt] : fb0[rcnt];
        end
    end

    initial begin
        for (ii = 0; ii < M; ii = ii + 1) begin fb0[ii] = 0; fb1[ii] = 0; end
    end

endmodule
