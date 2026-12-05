// p1_axil_csr.v -- AXI4-Lite control and status registers of the node.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_axil_csr #(
    parameter integer AW = 8,
    parameter integer DW = 32
)(
    input  wire            clk,
    input  wire            aresetn,

    input  wire [AW-1:0]   s_axi_awaddr,
    input  wire            s_axi_awvalid,
    output reg             s_axi_awready,
    input  wire [DW-1:0]   s_axi_wdata,
    input  wire [DW/8-1:0] s_axi_wstrb,
    input  wire            s_axi_wvalid,
    output reg             s_axi_wready,
    output reg  [1:0]      s_axi_bresp,
    output reg             s_axi_bvalid,
    input  wire            s_axi_bready,
    input  wire [AW-1:0]   s_axi_araddr,
    input  wire            s_axi_arvalid,
    output reg             s_axi_arready,
    output reg  [DW-1:0]   s_axi_rdata,
    output reg  [1:0]      s_axi_rresp,
    output reg             s_axi_rvalid,
    input  wire            s_axi_rready,

    output wire            o_enable,
    output wire            o_srst,
    output wire [1:0]      o_policy,
    output wire [11:0]     o_thr_hi,
    output wire [11:0]     o_thr_lo,
    output wire [7:0]      o_nf_up,
    output wire [7:0]      o_nf_dn,
    output wire [15:0]     o_nf_unfreeze,
    output wire [3:0]      o_gap,
    output wire [7:0]      o_hang,
    output wire [7:0]      o_minfr,
    output wire [15:0]     o_maxdur,
    output wire [2:0]      o_winlg,
    output wire [1:0]      o_slice,
    output wire [1:0]      o_orcpos,
    output wire            o_norepark,
    output wire [15:0]     o_dwell,
    output wire [15:0]     o_settle,
    output wire [15:0]     o_bwgate,
    output wire [7:0]      o_pwgate,
    output wire [7:0]      o_acq,
    output wire [7:0]      o_miss,
    output wire [31:0]     o_tgate,
    output wire [15:0]     o_hold,
    output wire [7:0]      o_margin,
    output wire [15:0]     o_bwcorr,
    output wire [15:0]     o_latadj,

    input  wire            i_blind,
    input  wire            i_desc_ovf,
    input  wire [7:0]      i_nlinks,
    input  wire [31:0]     i_cnt_desc,
    input  wire [31:0]     i_cnt_retune,
    input  wire [31:0]     i_cnt_blind,
    input  wire [31:0]     i_cnt_frame,
    input  wire [31:0]     i_cnt_drop
);
    localparam [31:0] ID_CODE = 32'h50314348;

    reg [31:0] r_ctrl, r_thr, r_nfs, r_seg, r_win, r_scan;
    reg [31:0] r_trk, r_trk2, r_cal, r_orc;

    assign o_enable      = r_ctrl[0];
    assign o_srst        = r_ctrl[1];
    assign o_policy      = r_ctrl[3:2];
    assign o_thr_hi      = r_thr[11:0];
    assign o_thr_lo      = r_thr[27:16];
    assign o_nf_up       = r_nfs[7:0];
    assign o_nf_dn       = r_nfs[15:8];
    assign o_nf_unfreeze = r_nfs[31:16];
    assign o_gap         = r_seg[3:0];
    assign o_hang        = r_seg[15:8];
    assign o_minfr       = r_seg[23:16];
    assign o_maxdur      = {r_seg[31:24], 8'd0};
    assign o_winlg       = r_win[2:0];
    assign o_slice       = r_win[9:8];

    assign o_norepark    = r_win[16];

    assign o_orcpos      = r_orc[1:0];
    assign o_dwell       = r_scan[15:0];
    assign o_settle      = r_scan[31:16];
    assign o_bwgate      = {4'd0, r_trk[7:0], 4'd0};
    assign o_pwgate      = r_trk[15:8];
    assign o_acq         = r_trk[23:16];
    assign o_miss        = r_trk[31:24];
    assign o_tgate       = {r_trk2[15:0], 8'd0};
    assign o_hold        = {8'd0, r_trk2[23:16]};
    assign o_margin      = r_trk2[31:24];
    assign o_bwcorr      = r_cal[15:0];
    assign o_latadj      = r_cal[31:16];

    reg        aw_en;
    reg [AW-1:0] aw_addr;

    always @(posedge clk) begin
        if (!aresetn) begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            aw_addr       <= {AW{1'b0}};
            aw_en         <= 1'b1;
        end else if (~s_axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
            s_axi_awready <= 1'b1;
            s_axi_wready  <= 1'b1;
            aw_addr       <= s_axi_awaddr;
            aw_en         <= 1'b0;
        end else begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            if (s_axi_bready && s_axi_bvalid) aw_en <= 1'b1;
        end
    end

    wire wr_en = s_axi_awready & s_axi_wready & s_axi_awvalid & s_axi_wvalid;

    always @(posedge clk) begin
        if (!aresetn) begin
            s_axi_bvalid <= 1'b0;
            s_axi_bresp  <= 2'b00;
        end else if (wr_en) begin
            s_axi_bvalid <= 1'b1;
            s_axi_bresp  <= 2'b00;
        end else if (s_axi_bready && s_axi_bvalid) begin
            s_axi_bvalid <= 1'b0;
        end
    end

    function [31:0] wmux;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  be;
        begin
            wmux[7:0]   = be[0] ? nw[7:0]   : old[7:0];
            wmux[15:8]  = be[1] ? nw[15:8]  : old[15:8];
            wmux[23:16] = be[2] ? nw[23:16] : old[23:16];
            wmux[31:24] = be[3] ? nw[31:24] : old[31:24];
        end
    endfunction

    always @(posedge clk) begin
        if (!aresetn) begin

            r_ctrl <= 32'h0000_0000;
            r_thr  <= {4'd0, 12'd32,  4'd0, 12'd64};
            r_nfs  <= {16'd16384, 8'd4, 8'd1};
            r_seg  <= {8'd64, 8'd4, 8'd3, 4'd0, 4'd1};
            r_win  <= {22'd0, 2'd0, 5'd0, 3'd2};
            r_scan <= {16'd8, 16'd256};
            r_trk  <= {8'd3, 8'd3, 8'd12, 8'd32};
            r_trk2 <= {8'd1, 8'd64, 16'd4096};
            r_cal  <= {16'd512, 16'd88};
            r_orc  <= 32'd0;
        end else if (wr_en) begin
            case (aw_addr[7:2])
            6'h01: r_ctrl <= wmux(r_ctrl, s_axi_wdata, s_axi_wstrb);
            6'h03: r_thr  <= wmux(r_thr,  s_axi_wdata, s_axi_wstrb);
            6'h04: r_nfs  <= wmux(r_nfs,  s_axi_wdata, s_axi_wstrb);
            6'h05: r_seg  <= wmux(r_seg,  s_axi_wdata, s_axi_wstrb);
            6'h06: r_win  <= wmux(r_win,  s_axi_wdata, s_axi_wstrb);
            6'h07: r_scan <= wmux(r_scan, s_axi_wdata, s_axi_wstrb);
            6'h08: r_trk  <= wmux(r_trk,  s_axi_wdata, s_axi_wstrb);
            6'h09: r_trk2 <= wmux(r_trk2, s_axi_wdata, s_axi_wstrb);
            6'h0A: r_cal  <= wmux(r_cal,  s_axi_wdata, s_axi_wstrb);
            6'h10: r_orc  <= wmux(r_orc,  s_axi_wdata, s_axi_wstrb);
            default: ;
            endcase
        end
    end

    always @(posedge clk) begin
        if (!aresetn) begin
            s_axi_arready <= 1'b0;
            s_axi_rvalid  <= 1'b0;
            s_axi_rresp   <= 2'b00;
            s_axi_rdata   <= 32'd0;
        end else begin
            s_axi_arready <= 1'b0;
            if (s_axi_arvalid && !s_axi_arready && !s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rvalid  <= 1'b1;
                s_axi_rresp   <= 2'b00;
                case (s_axi_araddr[7:2])
                6'h00: s_axi_rdata <= ID_CODE;
                6'h01: s_axi_rdata <= r_ctrl;
                6'h02: s_axi_rdata <= {16'd0, i_nlinks, 5'd0,
                                       i_blind, i_desc_ovf, r_ctrl[0]};
                6'h03: s_axi_rdata <= r_thr;
                6'h04: s_axi_rdata <= r_nfs;
                6'h05: s_axi_rdata <= r_seg;
                6'h06: s_axi_rdata <= r_win;
                6'h07: s_axi_rdata <= r_scan;
                6'h08: s_axi_rdata <= r_trk;
                6'h09: s_axi_rdata <= r_trk2;
                6'h0A: s_axi_rdata <= r_cal;
                6'h0B: s_axi_rdata <= i_cnt_desc;
                6'h0C: s_axi_rdata <= i_cnt_retune;
                6'h0D: s_axi_rdata <= i_cnt_blind;
                6'h0E: s_axi_rdata <= i_cnt_frame;
                6'h0F: s_axi_rdata <= i_cnt_drop;
                6'h10: s_axi_rdata <= r_orc;
                default: s_axi_rdata <= 32'hDEAD_BEEF;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end

endmodule
