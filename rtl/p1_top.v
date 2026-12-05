// p1_top.v -- interception node datapath: polyphase filter bank, FFT, log power, detector, segmenter and hop tracker.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_top #(
    parameter integer M   = 128,
    parameter integer MW  = 7,
    parameter integer K   = 8,
    parameter integer DW  = 16,
    parameter integer W   = 18,
    parameter integer LW  = 10,
    parameter integer NB  = 16,
    parameter integer NL  = 8,
    parameter integer ORACLE_EN = 0
)(
    input  wire        clk,
    input  wire        rstn,

    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,

    output reg  [31:0] m_axis_tdata,
    output reg         m_axis_tvalid,
    input  wire        m_axis_tready,
    output reg         m_axis_tlast,

    input  wire [7:0]  s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output wire        s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [7:0]  s_axi_araddr,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output wire [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output wire        s_axi_rvalid,
    input  wire        s_axi_rready,

    output wire [LW-1:0] dbg_pw,
    output wire [MW-1:0] dbg_ch,
    output wire          dbg_pv,
    output wire          dbg_sof,
    output wire [1:0]    dbg_pos,
    output wire          dbg_blind
);
    integer ii;

    wire        c_enable, c_srst;
    wire [1:0]  c_policy;
    wire [11:0] c_thr_hi, c_thr_lo;
    wire [7:0]  c_nf_up, c_nf_dn, c_hang, c_minfr, c_pwgate, c_acq, c_miss,
                c_margin;
    wire [15:0] c_nf_unfreeze, c_maxdur, c_dwell, c_settle, c_bwgate,
                c_hold, c_bwcorr, c_latadj;
    wire [3:0]  c_gap;
    wire [2:0]  c_winlg;
    wire [1:0]  c_slice, c_orcpos;
    wire        c_norepark;
    wire [31:0] c_tgate;

    wire        seg_ovf;
    wire [7:0]  trk_nlinks;
    wire [31:0] cnt_desc, cnt_retune, cnt_blind, cnt_frame;
    reg  [31:0] cnt_stall;

    wire [MW-1:0] trk_lo, trk_hi;
    wire          trk_blind;
    wire [1:0]    trk_pos;
    reg           pk_ovf;

    p1_axil_csr u_csr (
        .clk(clk), .aresetn(rstn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata),
        .s_axi_wstrb(s_axi_wstrb), .s_axi_wvalid(s_axi_wvalid),
        .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata),
        .s_axi_rresp(s_axi_rresp), .s_axi_rvalid(s_axi_rvalid),
        .s_axi_rready(s_axi_rready),
        .o_enable(c_enable), .o_srst(c_srst), .o_policy(c_policy),
        .o_thr_hi(c_thr_hi), .o_thr_lo(c_thr_lo),
        .o_nf_up(c_nf_up), .o_nf_dn(c_nf_dn), .o_nf_unfreeze(c_nf_unfreeze),
        .o_gap(c_gap), .o_hang(c_hang), .o_minfr(c_minfr), .o_maxdur(c_maxdur),
        .o_winlg(c_winlg), .o_slice(c_slice), .o_orcpos(c_orcpos),
        .o_norepark(c_norepark),
        .o_dwell(c_dwell), .o_settle(c_settle),
        .o_bwgate(c_bwgate), .o_pwgate(c_pwgate), .o_acq(c_acq),
        .o_miss(c_miss), .o_tgate(c_tgate), .o_hold(c_hold),
        .o_margin(c_margin), .o_bwcorr(c_bwcorr), .o_latadj(c_latadj),
        .i_blind(trk_blind), .i_desc_ovf(seg_ovf | pk_ovf),
        .i_nlinks(trk_nlinks), .i_cnt_desc(cnt_desc),
        .i_cnt_retune(cnt_retune), .i_cnt_blind(cnt_blind),
        .i_cnt_frame(cnt_frame), .i_cnt_drop(cnt_stall));

    wire srst = c_srst;

    wire signed [W-1:0] fir_i, fir_q;
    wire                fir_v;
    wire        [MW-1:0] fir_br;
    wire                fir_ready;

    assign s_axis_tready = fir_ready & c_enable;

    p1_pfb_fir #(.M(M), .MW(MW), .K(K), .LANES(4), .DW(DW), .CW(18),
                 .CFRAC(16), .OW(W)) u_fir (
        .clk(clk), .rstn(rstn), .srst(srst),
        .s_i(s_axis_tdata[15:0]), .s_q(s_axis_tdata[31:16]),
        .s_valid(s_axis_tvalid & c_enable), .s_ready(fir_ready),
        .m_i(fir_i), .m_q(fir_q), .m_valid(fir_v), .m_last(), .m_br(fir_br));

    always @(posedge clk) begin
        if (!rstn || srst) cnt_stall <= 32'd0;
        else if (s_axis_tvalid & ~s_axis_tready) cnt_stall <= cnt_stall + 32'd1;
    end

    wire signed [W-1:0] fft_i, fft_q;
    wire                fft_v;
    wire        [6:0]   fft_idx;

    p1_fft128 #(.W(W), .TWFRAC(16)) u_fft (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(fir_i), .xq(fir_q), .xv(fir_v),
        .yi(fft_i), .yq(fft_q), .yv(fft_v), .yidx(fft_idx));

    wire [LW-1:0] ml_pw;
    wire [MW-1:0] ml_ch;
    wire          ml_v, ml_sof, ml_eof;
    wire [31:0]   ml_frame;

    p1_maglog #(.M(M), .MW(MW), .W(W), .LW(LW)) u_ml (
        .clk(clk), .rstn(rstn), .srst(srst),
        .xi(fft_i), .xq(fft_q), .xv(fft_v), .xidx(fft_idx),
        .o_pw(ml_pw), .o_ch(ml_ch), .o_valid(ml_v),
        .o_sof(ml_sof), .o_eof(ml_eof), .o_frame(ml_frame));

    assign cnt_frame = ml_frame;

    assign dbg_pw  = ml_pw;
    assign dbg_ch  = ml_ch;
    assign dbg_pv  = ml_v;
    assign dbg_sof = ml_sof;

    wire [LW-1:0] dt_pw, dt_nf;
    wire [MW-1:0] dt_ch;
    wire          dt_act, dt_v, dt_sof, dt_eof;
    wire [31:0]   dt_frame;

    p1_detect #(.M(M), .MW(MW), .LW(LW), .NW(14)) u_det (
        .clk(clk), .rstn(rstn), .srst(srst),
        .i_pw(ml_pw), .i_ch(ml_ch), .i_valid(ml_v),
        .i_sof(ml_sof), .i_eof(ml_eof), .i_frame(ml_frame),
        .win_lo(trk_lo), .win_hi(trk_hi), .blind(trk_blind),
        .thr_hi(c_thr_hi), .thr_lo(c_thr_lo),
        .nf_up(c_nf_up), .nf_dn(c_nf_dn), .nf_unfreeze(c_nf_unfreeze),
        .o_pw(dt_pw), .o_ch(dt_ch), .o_act(dt_act), .o_valid(dt_v),
        .o_sof(dt_sof), .o_eof(dt_eof), .o_frame(dt_frame), .o_nf(dt_nf));

    wire [31:0]        d_start, d_end;
    wire signed [15:0] d_fc;
    wire [15:0]        d_bw;
    wire [LW-1:0]      d_pk;
    wire [3:0]         d_id;
    wire               d_valid;

    p1_segment #(.M(M), .MW(MW), .LW(LW), .NB(NB), .NBW(4)) u_seg (
        .clk(clk), .rstn(rstn), .srst(srst),
        .i_pw(dt_pw), .i_ch(dt_ch), .i_act(dt_act), .i_valid(dt_v),
        .i_sof(dt_sof), .i_eof(dt_eof), .i_frame(dt_frame),
        .cfg_gap(c_gap), .cfg_hang(c_hang), .cfg_minfr(c_minfr),
        .cfg_maxdur(c_maxdur), .cfg_bwcorr(c_bwcorr), .cfg_latadj(c_latadj),
        .d_start(d_start), .d_end(d_end), .d_fc(d_fc), .d_bw(d_bw),
        .d_pk(d_pk), .d_id(d_id), .d_valid(d_valid),
        .cnt_desc(cnt_desc), .err_ovf(seg_ovf));

    p1_hoptrack #(.M(M), .MW(MW), .LW(LW), .NL(NL), .NLW(3),
                  .NPOS(4), .NPW(2), .ORACLE_EN(ORACLE_EN)) u_trk (
        .clk(clk), .rstn(rstn), .srst(srst),
        .fr_tick(dt_v & dt_sof), .fr_num(dt_frame),
        .d_start(d_start), .d_end(d_end), .d_fc(d_fc), .d_bw(d_bw),
        .d_pk(d_pk), .d_valid(d_valid),
        .cfg_policy(c_policy), .cfg_winlg(c_winlg), .cfg_slice(c_slice),
        .cfg_orcpos(c_orcpos),
        .cfg_dwell(c_dwell), .cfg_settle(c_settle),
        .cfg_bwgate(c_bwgate), .cfg_pwgate(c_pwgate), .cfg_tgate(c_tgate),
        .cfg_acq(c_acq), .cfg_miss(c_miss), .cfg_hold(c_hold),
        .cfg_margin(c_margin), .cfg_norepark(c_norepark),
        .win_lo(trk_lo), .win_hi(trk_hi), .blind(trk_blind), .win_pos(trk_pos),
        .cnt_retune(cnt_retune), .cnt_blind_fr(cnt_blind),
        .n_links(trk_nlinks));

    assign dbg_pos   = trk_pos;
    assign dbg_blind = trk_blind;

    localparam integer FD = 16, FDW = 4;

    reg [127:0]   fifo [0:FD-1];
    reg [FDW:0]   fcnt;
    reg [FDW-1:0] fwr, frd;
    reg [1:0]     beat;

    wire [127:0] desc_word = {8'h00, {4'd0, d_id}, {6'd0, d_pk},
                              d_bw, d_fc, d_end, d_start};

    wire fifo_full = (fcnt == FD);
    wire push      = d_valid & ~fifo_full;
    wire out_rdy   = ~m_axis_tvalid | m_axis_tready;
    wire issue     = out_rdy & (fcnt != 0);
    wire popd      = issue & (beat == 2'd3);

    wire [127:0] cur = fifo[frd];
    reg  [31:0]  beat_word;
    always @(*) begin
        case (beat)
        2'd0: beat_word = cur[31:0];
        2'd1: beat_word = cur[63:32];
        2'd2: beat_word = cur[95:64];
        default: beat_word = cur[127:96];
        endcase
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            fcnt <= {(FDW+1){1'b0}};  fwr <= {FDW{1'b0}};  frd <= {FDW{1'b0}};
            pk_ovf <= 1'b0;  beat <= 2'd0;
            m_axis_tvalid <= 1'b0;  m_axis_tlast <= 1'b0;
            m_axis_tdata  <= 32'd0;
        end else begin
            if (d_valid & fifo_full) pk_ovf <= 1'b1;
            if (push) begin
                fifo[fwr] <= desc_word;
                fwr <= fwr + 1'b1;
            end
            if (out_rdy) begin
                if (issue) begin
                    m_axis_tvalid <= 1'b1;
                    m_axis_tlast  <= (beat == 2'd3);
                    m_axis_tdata  <= beat_word;
                    beat <= beat + 2'd1;
                    if (beat == 2'd3) frd <= frd + 1'b1;
                end else begin
                    m_axis_tvalid <= 1'b0;
                    m_axis_tlast  <= 1'b0;
                end
            end
            fcnt <= fcnt + {{FDW{1'b0}}, push} - {{FDW{1'b0}}, popd};
        end
    end

    initial begin
        for (ii = 0; ii < FD; ii = ii + 1) fifo[ii] = 128'd0;
    end

endmodule
