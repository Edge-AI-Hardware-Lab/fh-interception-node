// p1_hw_wrap.v -- board wrapper: replay and live sample sources, descriptor stream with cycle and sample stamps, latency probe.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_hw_wrap #(
    parameter integer AFW = 9
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:s_axi_node:s_axis_rep:m_axis_desc, ASSOCIATED_RESET rstn" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rstn,

    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 adc_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET adc_rst" *)
    input  wire        adc_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 adc_rst RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
    input  wire        adc_rst,
    input  wire        adc_valid,
    input  wire [15:0] adc_i,
    input  wire [15:0] adc_q,
    input  wire [7:0]  ctrl_out,

    input  wire [31:0] s_axis_rep_tdata,
    input  wire        s_axis_rep_tvalid,
    output wire        s_axis_rep_tready,

    output reg  [31:0] m_axis_desc_tdata,
    output reg         m_axis_desc_tvalid,
    input  wire        m_axis_desc_tready,
    output reg         m_axis_desc_tlast,

    input  wire [7:0]  s_axi_node_awaddr,
    input  wire        s_axi_node_awvalid,
    output wire        s_axi_node_awready,
    input  wire [31:0] s_axi_node_wdata,
    input  wire [3:0]  s_axi_node_wstrb,
    input  wire        s_axi_node_wvalid,
    output wire        s_axi_node_wready,
    output wire [1:0]  s_axi_node_bresp,
    output wire        s_axi_node_bvalid,
    input  wire        s_axi_node_bready,
    input  wire [7:0]  s_axi_node_araddr,
    input  wire        s_axi_node_arvalid,
    output wire        s_axi_node_arready,
    output wire [31:0] s_axi_node_rdata,
    output wire [1:0]  s_axi_node_rresp,
    output wire        s_axi_node_rvalid,
    input  wire        s_axi_node_rready,

    input  wire [11:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [11:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready
);
    localparam [31:0] ID_CODE = 32'h5031_4857;

    reg        r_src, r_run;
    reg [2:0]  r_shift;
    reg [63:0] r_probe;
    reg [2:0]  r_ret_sel;

    reg        clr_pulse, snap_arm_pulse, ret_arm_pulse, probe_wr_pulse;

    (* ASYNC_REG = "TRUE" *) reg [1:0] live_run_a;
    (* ASYNC_REG = "TRUE" *) reg [1:0] nrst_a;
    always @(posedge adc_clk) begin
        live_run_a <= {live_run_a[0], r_run & r_src};
        nrst_a     <= {nrst_a[0], ~rstn};
    end
    wire fifo_wrst = adc_rst | nrst_a[1];

    wire        f_full, f_ovf, f_empty;
    wire [31:0] f_dout;
    wire        node_s_tready;
    wire        f_rd = r_run & r_src & node_s_tready;

    p1_afifo #(.DW(32), .AW(AFW)) u_afifo (
        .wr_clk(adc_clk), .wr_rst(fifo_wrst),
        .wr_en(adc_valid & live_run_a[1]), .wr_data({adc_q, adc_i}),
        .wr_full(f_full), .wr_ovf(f_ovf),
        .rd_clk(clk), .rd_rst(~rstn),
        .rd_en(f_rd), .rd_data(f_dout), .rd_empty(f_empty));

    reg [31:0] ovf_bin_a, ovf_gray_a;
    always @(posedge adc_clk) begin
        if (fifo_wrst) begin ovf_bin_a <= 32'd0; ovf_gray_a <= 32'd0; end
        else if (f_ovf) begin
            ovf_bin_a  <= ovf_bin_a + 32'd1;
            ovf_gray_a <= (ovf_bin_a + 32'd1) ^ ((ovf_bin_a + 32'd1) >> 1);
        end
    end
    (* ASYNC_REG = "TRUE" *) reg [31:0] ovf_gray_s1, ovf_gray_s2;
    always @(posedge clk) begin
        ovf_gray_s1 <= ovf_gray_a;
        ovf_gray_s2 <= ovf_gray_s1;
    end
    reg [31:0] ovf_bin;
    integer k;
    always @(*) begin
        ovf_bin[31] = ovf_gray_s2[31];
        for (k = 30; k >= 0; k = k - 1) ovf_bin[k] = ovf_bin[k+1] ^ ovf_gray_s2[k];
    end

    wire signed [15:0] live_i = $signed(f_dout[15:0])  <<< r_shift;
    wire signed [15:0] live_q = $signed(f_dout[31:16]) <<< r_shift;

    wire [31:0] node_s_tdata  = r_src ? {live_q, live_i} : s_axis_rep_tdata;
    wire        node_s_tvalid = r_run & (r_src ? ~f_empty : s_axis_rep_tvalid);
    assign s_axis_rep_tready  = r_run & ~r_src & node_s_tready;
    wire        s_hs          = node_s_tvalid & node_s_tready;

    reg [63:0] cyc, samp;
    reg [31:0] starve;
    reg [63:0] probe_t;
    reg        probe_hit;
    always @(posedge clk) begin
        if (!rstn) begin
            cyc <= 64'd0; samp <= 64'd0; starve <= 32'd0;
            probe_t <= 64'd0; probe_hit <= 1'b0;
        end else begin
            cyc <= cyc + 64'd1;
            if (clr_pulse) begin
                samp <= 64'd0; starve <= 32'd0; probe_hit <= 1'b0;
            end else begin
                if (s_hs) samp <= samp + 64'd1;
                if (r_run & ~r_src & node_s_tready & ~s_axis_rep_tvalid)
                    starve <= starve + 32'd1;
                if (probe_wr_pulse) probe_hit <= 1'b0;
                else if (s_hs && !probe_hit && samp == r_probe) begin
                    probe_t   <= cyc;
                    probe_hit <= 1'b1;
                end
            end
        end
    end

    wire [31:0] node_m_tdata;
    wire        node_m_tvalid, node_m_tlast;
    wire        node_m_tready;
    wire [9:0]  dbg_pw;
    wire [6:0]  dbg_ch;
    wire        dbg_pv, dbg_sof, dbg_blind;
    wire [1:0]  dbg_pos;

    p1_top u_node (
        .clk(clk), .rstn(rstn),
        .s_axis_tdata(node_s_tdata), .s_axis_tvalid(node_s_tvalid),
        .s_axis_tready(node_s_tready),
        .m_axis_tdata(node_m_tdata), .m_axis_tvalid(node_m_tvalid),
        .m_axis_tready(node_m_tready), .m_axis_tlast(node_m_tlast),
        .s_axi_awaddr(s_axi_node_awaddr), .s_axi_awvalid(s_axi_node_awvalid),
        .s_axi_awready(s_axi_node_awready), .s_axi_wdata(s_axi_node_wdata),
        .s_axi_wstrb(s_axi_node_wstrb), .s_axi_wvalid(s_axi_node_wvalid),
        .s_axi_wready(s_axi_node_wready), .s_axi_bresp(s_axi_node_bresp),
        .s_axi_bvalid(s_axi_node_bvalid), .s_axi_bready(s_axi_node_bready),
        .s_axi_araddr(s_axi_node_araddr), .s_axi_arvalid(s_axi_node_arvalid),
        .s_axi_arready(s_axi_node_arready), .s_axi_rdata(s_axi_node_rdata),
        .s_axi_rresp(s_axi_node_rresp), .s_axi_rvalid(s_axi_node_rvalid),
        .s_axi_rready(s_axi_node_rready),
        .dbg_pw(dbg_pw), .dbg_ch(dbg_ch), .dbg_pv(dbg_pv), .dbg_sof(dbg_sof),
        .dbg_pos(dbg_pos), .dbg_blind(dbg_blind));

    reg [2:0]  ab;
    reg [31:0] st_cyc, st_samp;
    reg [31:0] desc_cnt;
    reg        frame_err;
    wire       pass = (ab < 3'd4);
    assign node_m_tready = pass & m_axis_desc_tready;

    always @(*) begin
        if (pass) begin
            m_axis_desc_tdata  = node_m_tdata;
            m_axis_desc_tvalid = node_m_tvalid;
            m_axis_desc_tlast  = 1'b0;
        end else begin
            m_axis_desc_tdata  = (ab == 3'd4) ? st_cyc : st_samp;
            m_axis_desc_tvalid = 1'b1;
            m_axis_desc_tlast  = (ab == 3'd5);
        end
    end

    wire d_hs = m_axis_desc_tvalid & m_axis_desc_tready;
    always @(posedge clk) begin
        if (!rstn) begin
            ab <= 3'd0; st_cyc <= 32'd0; st_samp <= 32'd0;
            desc_cnt <= 32'd0; frame_err <= 1'b0;
        end else begin
            if (clr_pulse) begin desc_cnt <= 32'd0; frame_err <= 1'b0; end
            if (d_hs) begin
                if (ab == 3'd0) begin st_cyc <= cyc[31:0]; st_samp <= samp[31:0]; end

                if (pass && (node_m_tlast != (ab == 3'd3))) frame_err <= 1'b1;
                if (ab == 3'd5) begin
                    ab <= 3'd0;
                    if (!clr_pulse) desc_cnt <= desc_cnt + 32'd1;
                end else ab <= ab + 3'd1;
            end
        end
    end

    reg [9:0] snap [0:127];
    reg [1:0] snap_st;
    reg [7:0] snap_n;
    always @(posedge clk) begin
        if (!rstn) begin snap_st <= 2'd0; snap_n <= 8'd0; end
        else if (snap_arm_pulse) begin snap_st <= 2'd1; snap_n <= 8'd0; end
        else begin
            case (snap_st)
            2'd1: if (dbg_pv && dbg_sof) begin
                      snap[dbg_ch] <= dbg_pw; snap_n <= 8'd1; snap_st <= 2'd2;
                  end
            2'd2: if (dbg_pv) begin
                      snap[dbg_ch] <= dbg_pw;
                      snap_n <= snap_n + 8'd1;
                      if (snap_n == 8'd127) snap_st <= 2'd3;
                  end
            default: ;
            endcase
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [7:0] co_s1, co_s2;
    reg [7:0]  co_prev;
    reg [31:0] ret_t0, ret_rise, ret_fall;
    reg        ret_armed, ret_rise_seen, ret_fall_seen;
    wire       co_now  = co_s2[r_ret_sel];
    wire       co_was  = co_prev[r_ret_sel];
    always @(posedge clk) begin
        co_s1 <= ctrl_out; co_s2 <= co_s1; co_prev <= co_s2;
        if (!rstn) begin
            ret_t0 <= 32'd0; ret_rise <= 32'd0; ret_fall <= 32'd0;
            ret_armed <= 1'b0; ret_rise_seen <= 1'b0; ret_fall_seen <= 1'b0;
        end else if (ret_arm_pulse) begin
            ret_t0 <= cyc[31:0];
            ret_armed <= 1'b1; ret_rise_seen <= 1'b0; ret_fall_seen <= 1'b0;
        end else if (ret_armed) begin
            if (co_now && !co_was && !ret_rise_seen) begin
                ret_rise <= cyc[31:0]; ret_rise_seen <= 1'b1;
            end
            if (!co_now && co_was && !ret_fall_seen) begin
                ret_fall <= cyc[31:0]; ret_fall_seen <= 1'b1;
            end
        end
    end

    reg        aw_en;
    reg [11:0] wa;
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_awready <= 1'b0; s_axi_wready <= 1'b0; aw_en <= 1'b1; wa <= 12'd0;
        end else if (~s_axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
            s_axi_awready <= 1'b1; s_axi_wready <= 1'b1; wa <= s_axi_awaddr; aw_en <= 1'b0;
        end else begin
            s_axi_awready <= 1'b0; s_axi_wready <= 1'b0;
            if (s_axi_bready && s_axi_bvalid) aw_en <= 1'b1;
        end
    end
    wire wr_en = s_axi_awready & s_axi_wready & s_axi_awvalid & s_axi_wvalid;

    always @(posedge clk) begin
        if (!rstn) s_axi_bvalid <= 1'b0;
        else if (wr_en) s_axi_bvalid <= 1'b1;
        else if (s_axi_bready && s_axi_bvalid) s_axi_bvalid <= 1'b0;
    end
    assign s_axi_bresp = 2'b00;

    always @(posedge clk) begin
        if (!rstn) begin
            r_src <= 1'b0; r_run <= 1'b0; r_shift <= 3'd0; r_probe <= 64'd0;
            r_ret_sel <= 3'd0;
            clr_pulse <= 1'b0; snap_arm_pulse <= 1'b0; ret_arm_pulse <= 1'b0;
            probe_wr_pulse <= 1'b0;
        end else begin
            clr_pulse <= 1'b0; snap_arm_pulse <= 1'b0; ret_arm_pulse <= 1'b0;
            probe_wr_pulse <= 1'b0;
            if (wr_en) begin
                case (wa[11:2])
                10'h001: begin
                    r_src   <= s_axi_wdata[0];
                    r_run   <= s_axi_wdata[1];
                    clr_pulse <= s_axi_wdata[2];
                    r_shift <= s_axi_wdata[6:4];
                end
                10'h00A: begin r_probe[31:0]  <= s_axi_wdata; probe_wr_pulse <= 1'b1; end
                10'h00B: begin r_probe[63:32] <= s_axi_wdata; probe_wr_pulse <= 1'b1; end
                10'h010: snap_arm_pulse <= 1'b1;
                10'h011: begin
                    r_ret_sel     <= s_axi_wdata[2:0];
                    ret_arm_pulse <= s_axi_wdata[8];
                end
                default: ;
                endcase
            end
        end
    end

    reg [31:0] sh_cyc_hi, sh_samp_hi, sh_probe_hi;
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_arready <= 1'b0; s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'd0;
            sh_cyc_hi <= 32'd0; sh_samp_hi <= 32'd0; sh_probe_hi <= 32'd0;
        end else begin
            s_axi_arready <= 1'b0;
            if (s_axi_arvalid && !s_axi_arready && !s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rvalid  <= 1'b1;
                if (s_axi_araddr[11:10] == 2'b01) begin
                    s_axi_rdata <= {22'd0, snap[s_axi_araddr[8:2]]};
                end else begin
                    case (s_axi_araddr[11:2])
                    10'h000: s_axi_rdata <= ID_CODE;
                    10'h001: s_axi_rdata <= {25'd0, r_shift, 1'b0, 1'b0, r_run, r_src};
                    10'h002: s_axi_rdata <= {27'd0, frame_err, probe_hit,
                                             ret_fall_seen, ret_rise_seen,
                                             (snap_st == 2'd3)};
                    10'h004: begin s_axi_rdata <= cyc[31:0];  sh_cyc_hi  <= cyc[63:32];  end
                    10'h005: s_axi_rdata <= sh_cyc_hi;
                    10'h006: begin s_axi_rdata <= samp[31:0]; sh_samp_hi <= samp[63:32]; end
                    10'h007: s_axi_rdata <= sh_samp_hi;
                    10'h008: s_axi_rdata <= ovf_bin;
                    10'h009: s_axi_rdata <= starve;
                    10'h00A: s_axi_rdata <= r_probe[31:0];
                    10'h00B: s_axi_rdata <= r_probe[63:32];
                    10'h00C: begin s_axi_rdata <= probe_t[31:0]; sh_probe_hi <= probe_t[63:32]; end
                    10'h00D: s_axi_rdata <= sh_probe_hi;
                    10'h011: s_axi_rdata <= {29'd0, r_ret_sel};
                    10'h012: s_axi_rdata <= ret_t0;
                    10'h013: s_axi_rdata <= ret_rise;
                    10'h014: s_axi_rdata <= ret_fall;
                    10'h015: s_axi_rdata <= {24'd0, co_s2};
                    10'h016: s_axi_rdata <= desc_cnt;
                    default: s_axi_rdata <= 32'd0;
                    endcase
                end
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end
    assign s_axi_rresp = 2'b00;

endmodule
