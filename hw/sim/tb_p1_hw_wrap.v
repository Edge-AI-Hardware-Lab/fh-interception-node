// tb_p1_hw_wrap.v -- testbench: board wrapper against the bare node, replay and live paths.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_p1_hw_wrap;

`include "scene.vh"

    reg clk  = 1'b0;  always #2.5 clk  = ~clk;
    reg aclk = 1'b0;  always #3.7 aclk = ~aclk;
    reg rstn = 1'b0;
    reg arst = 1'b1;

    integer pol, settle, thrhi, probe_idx;
    integer norep;
    integer fails;
    integer cyc_tb;
    integer dfd;
    integer lfd = 0;
    always @(posedge clk) if (!rstn) cyc_tb <= 0; else cyc_tb <= cyc_tb + 1;

    reg [31:0] stim [0:NSAMP-1];

    localparam integer NTAIL = 8192;
    localparam integer NTOT  = NSAMP + NTAIL;

    reg  [7:0]  n_awaddr;  reg n_awvalid;  reg [31:0] n_wdata;  reg n_wvalid;
    reg         n_bready;  reg [7:0] n_araddr; reg n_arvalid;  reg n_rready;
    wire        r_awr, r_wr, r_bv, r_arr, r_rv;  wire [31:0] r_rd;  wire [1:0] r_br, r_rr;
    wire        p_awr, p_wr, p_bv, p_arr, p_rv;  wire [31:0] p_rd;  wire [1:0] p_br, p_rr;
    wire        l_awr, l_wr, l_bv, l_arr, l_rv;  wire [31:0] l_rd;  wire [1:0] l_br, l_rr;

    wire [31:0] ref_sdata;  reg ref_svalid;  wire ref_sready;  wire ref_tv;
    wire [31:0] ref_mdata;  wire ref_mvalid, ref_mlast;
    integer     widx_ref;
    p1_top u_ref (
        .clk(clk), .rstn(rstn),
        .s_axis_tdata(ref_sdata), .s_axis_tvalid(ref_tv), .s_axis_tready(ref_sready),
        .m_axis_tdata(ref_mdata), .m_axis_tvalid(ref_mvalid), .m_axis_tready(1'b1),
        .m_axis_tlast(ref_mlast),
        .s_axi_awaddr(n_awaddr), .s_axi_awvalid(n_awvalid), .s_axi_awready(r_awr),
        .s_axi_wdata(n_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(n_wvalid),
        .s_axi_wready(r_wr), .s_axi_bresp(r_br), .s_axi_bvalid(r_bv), .s_axi_bready(n_bready),
        .s_axi_araddr(n_araddr), .s_axi_arvalid(n_arvalid), .s_axi_arready(r_arr),
        .s_axi_rdata(r_rd), .s_axi_rresp(r_rr), .s_axi_rvalid(r_rv), .s_axi_rready(n_rready),
        .dbg_pw(), .dbg_ch(), .dbg_pv(), .dbg_sof(), .dbg_pos(), .dbg_blind());
    assign ref_tv    = ref_svalid && (widx_ref < NTOT);
    assign ref_sdata = (widx_ref < NSAMP) ? stim[widx_ref] : 32'd0;
    always @(posedge clk)
        if (rstn && ref_tv && ref_sready) widx_ref <= widx_ref + 1;

    reg  [11:0] P_awaddr; reg P_awvalid; reg [31:0] P_wdata; reg P_wvalid; reg P_bready;
    reg  [11:0] P_araddr; reg P_arvalid; reg P_rready;
    wire        P_awready, P_wready, P_bvalid, P_arready, P_rvalid; wire [31:0] P_rdata;
    wire [1:0]  P_bresp, P_rresp;
    reg  [11:0] L_awaddr; reg L_awvalid; reg [31:0] L_wdata; reg L_wvalid; reg L_bready;
    reg  [11:0] L_araddr; reg L_arvalid; reg L_rready;
    wire        L_awready, L_wready, L_bvalid, L_arready, L_rvalid; wire [31:0] L_rdata;
    wire [1:0]  L_bresp, L_rresp;

    wire [31:0] rep_data;  reg rep_valid;  wire rep_ready;  wire rep_tv;
    wire [31:0] rep_mdata; wire rep_mvalid, rep_mlast;
    integer     widx_rep;
    p1_hw_wrap u_rep (
        .clk(clk), .rstn(rstn),
        .adc_clk(aclk), .adc_rst(arst), .adc_valid(1'b0), .adc_i(16'd0), .adc_q(16'd0),
        .ctrl_out(8'd0),
        .s_axis_rep_tdata(rep_data), .s_axis_rep_tvalid(rep_tv), .s_axis_rep_tready(rep_ready),
        .m_axis_desc_tdata(rep_mdata), .m_axis_desc_tvalid(rep_mvalid),
        .m_axis_desc_tready(1'b1), .m_axis_desc_tlast(rep_mlast),
        .s_axi_node_awaddr(n_awaddr), .s_axi_node_awvalid(n_awvalid), .s_axi_node_awready(p_awr),
        .s_axi_node_wdata(n_wdata), .s_axi_node_wstrb(4'hF), .s_axi_node_wvalid(n_wvalid),
        .s_axi_node_wready(p_wr), .s_axi_node_bresp(p_br), .s_axi_node_bvalid(p_bv),
        .s_axi_node_bready(n_bready),
        .s_axi_node_araddr(n_araddr), .s_axi_node_arvalid(n_arvalid), .s_axi_node_arready(p_arr),
        .s_axi_node_rdata(p_rd), .s_axi_node_rresp(p_rr), .s_axi_node_rvalid(p_rv),
        .s_axi_node_rready(n_rready),
        .s_axi_awaddr(P_awaddr), .s_axi_awvalid(P_awvalid), .s_axi_awready(P_awready),
        .s_axi_wdata(P_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(P_wvalid),
        .s_axi_wready(P_wready), .s_axi_bresp(P_bresp), .s_axi_bvalid(P_bvalid),
        .s_axi_bready(P_bready),
        .s_axi_araddr(P_araddr), .s_axi_arvalid(P_arvalid), .s_axi_arready(P_arready),
        .s_axi_rdata(P_rdata), .s_axi_rresp(P_rresp), .s_axi_rvalid(P_rvalid),
        .s_axi_rready(P_rready));
    assign rep_tv   = rep_valid && (widx_rep < NTOT);
    assign rep_data = (widx_rep < NSAMP) ? stim[widx_rep] : 32'd0;
    integer probe_seen_cyc;
    integer ent_cyc [0:NTOT-1];
    always @(posedge clk) begin
        if (rstn && rep_tv && rep_ready) begin
            ent_cyc[widx_rep] <= cyc_tb;
            if (widx_rep == probe_idx && probe_seen_cyc < 0) probe_seen_cyc <= cyc_tb;
            widx_rep <= widx_rep + 1;
        end
    end

    reg         adc_valid;  reg [15:0] adc_i, adc_q;
    reg  [7:0]  ctrl_out;
    reg         liv_feed, liv_flood;
    integer     widx_liv;  reg [1:0] vph;
    wire [31:0] liv_mdata; wire liv_mvalid, liv_mlast;
    p1_hw_wrap u_liv (
        .clk(clk), .rstn(rstn),
        .adc_clk(aclk), .adc_rst(arst), .adc_valid(adc_valid), .adc_i(adc_i), .adc_q(adc_q),
        .ctrl_out(ctrl_out),
        .s_axis_rep_tdata(32'd0), .s_axis_rep_tvalid(1'b0), .s_axis_rep_tready(),
        .m_axis_desc_tdata(liv_mdata), .m_axis_desc_tvalid(liv_mvalid),
        .m_axis_desc_tready(1'b1), .m_axis_desc_tlast(liv_mlast),
        .s_axi_node_awaddr(n_awaddr), .s_axi_node_awvalid(n_awvalid), .s_axi_node_awready(l_awr),
        .s_axi_node_wdata(n_wdata), .s_axi_node_wstrb(4'hF), .s_axi_node_wvalid(n_wvalid),
        .s_axi_node_wready(l_wr), .s_axi_node_bresp(l_br), .s_axi_node_bvalid(l_bv),
        .s_axi_node_bready(n_bready),
        .s_axi_node_araddr(n_araddr), .s_axi_node_arvalid(n_arvalid), .s_axi_node_arready(l_arr),
        .s_axi_node_rdata(l_rd), .s_axi_node_rresp(l_rr), .s_axi_node_rvalid(l_rv),
        .s_axi_node_rready(n_rready),
        .s_axi_awaddr(L_awaddr), .s_axi_awvalid(L_awvalid), .s_axi_awready(L_awready),
        .s_axi_wdata(L_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(L_wvalid),
        .s_axi_wready(L_wready), .s_axi_bresp(L_bresp), .s_axi_bvalid(L_bvalid),
        .s_axi_bready(L_bready),
        .s_axi_araddr(L_araddr), .s_axi_arvalid(L_arvalid), .s_axi_arready(L_arready),
        .s_axi_rdata(L_rdata), .s_axi_rresp(L_rresp), .s_axi_rvalid(L_rvalid),
        .s_axi_rready(L_rready));

    always @(posedge aclk) begin
        if (arst) begin
            adc_valid <= 1'b0; vph <= 2'd0; widx_liv <= 0; adc_i <= 0; adc_q <= 0;
        end else if (liv_flood) begin
            adc_valid <= 1'b1;
            adc_i <= $random; adc_q <= $random;
        end else if (liv_feed && widx_liv < NTOT) begin
            vph <= (vph == 2'd2) ? 2'd0 : vph + 2'd1;
            if (vph != 2'd2) begin
                adc_valid <= 1'b1;
                adc_i <= (widx_liv < NSAMP) ? stim[widx_liv][15:0]  : 16'd0;
                adc_q <= (widx_liv < NSAMP) ? stim[widx_liv][31:16] : 16'd0;
                widx_liv <= widx_liv + 1;
            end else adc_valid <= 1'b0;
        end else adc_valid <= 1'b0;
    end

    integer exp_drop;
    always @(posedge aclk) begin
        if (arst) exp_drop <= 0;
        else if (adc_valid && u_liv.live_run_a[1] && u_liv.f_full) exp_drop <= exp_drop + 1;
    end

    localparam integer DMAX = 4096;
    reg [127:0] d_ref [0:DMAX-1];
    reg [127:0] d_rep [0:DMAX-1];
    reg [127:0] d_liv [0:DMAX-1];
    integer n_ref, n_rep, n_liv, b_ref, b_rep, b_liv;
    reg [127:0] acc_ref, acc_rep, acc_liv;
    reg [31:0]  last_cyc_stamp;
    integer     t4_bad;

    always @(posedge clk) if (rstn && ref_mvalid) begin
        acc_ref = {ref_mdata, acc_ref[127:32]};
        if (b_ref == 3) begin d_ref[n_ref] <= acc_ref; n_ref <= n_ref + 1; end
        b_ref <= (b_ref == 3) ? 0 : b_ref + 1;
    end

    integer rep_hs_cnt;
    always @(posedge clk) if (rstn && rep_tv && rep_ready) rep_hs_cnt <= rep_hs_cnt + 1;
    integer exp_cyc, exp_samp;

    always @(posedge clk) if (rstn && rep_mvalid) begin
        if (b_rep < 4) acc_rep = {rep_mdata, acc_rep[127:32]};

        if (b_rep == 0) begin exp_cyc <= cyc_tb; exp_samp <= rep_hs_cnt; end
        if (b_rep == 3) begin d_rep[n_rep] <= acc_rep; n_rep <= n_rep + 1; end
        if (b_rep == 4) begin

            if (lfd != 0 && acc_rep[63:32] < NTOT)
                $fdisplay(lfd, "%0d %0d", acc_rep[63:32], rep_mdata - ent_cyc[acc_rep[63:32]]);
            if (n_rep > 1 && !(rep_mdata > last_cyc_stamp)) t4_bad = t4_bad + 1;
            if (rep_mdata !== exp_cyc[31:0]) t4_bad = t4_bad + 1;
            last_cyc_stamp <= rep_mdata;
        end
        if (b_rep == 5 && rep_mdata !== exp_samp[31:0]) t4_bad = t4_bad + 1;

        if (b_rep == 5 && rep_mdata < acc_rep[63:32]) t4_bad = t4_bad + 1;
        if (b_rep == 5 && !rep_mlast) t4_bad = t4_bad + 1;
        b_rep <= (b_rep == 5) ? 0 : b_rep + 1;
    end

    always @(posedge clk) if (rstn && liv_mvalid) begin
        if (b_liv < 4) acc_liv = {liv_mdata, acc_liv[127:32]};
        if (b_liv == 3) begin d_liv[n_liv] <= acc_liv; n_liv <= n_liv + 1; end
        b_liv <= (b_liv == 5) ? 0 : b_liv + 1;
    end

    reg [9:0]  snap_exp [0:127];
    reg        snap_watch;  integer snap_got;  reg snap_in;
    always @(posedge clk) begin
        if (snap_watch && u_rep.dbg_pv) begin
            if (!snap_in && u_rep.dbg_sof) begin
                snap_in <= 1'b1; snap_exp[u_rep.dbg_ch] <= u_rep.dbg_pw; snap_got <= 1;
            end else if (snap_in && snap_got < 128) begin
                snap_exp[u_rep.dbg_ch] <= u_rep.dbg_pw; snap_got <= snap_got + 1;
            end
        end
    end

    integer to;
    task nwr(input [7:0] a, input [31:0] d);
        begin : nwr_l
            @(posedge clk);
            n_awaddr <= a; n_awvalid <= 1'b1; n_wdata <= d; n_wvalid <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (r_awr && r_wr) begin n_awvalid <= 1'b0; n_wvalid <= 1'b0; end
                if (r_bv && p_bv && l_bv) begin
                    n_bready <= 1'b1; @(posedge clk); n_bready <= 1'b0; disable nwr_l;
                end
                to = to + 1;
                if (to > 64) begin
                    $display("FAIL node CSR write timeout %02h", a); fails = fails + 1;
                    n_awvalid <= 1'b0; n_wvalid <= 1'b0; disable nwr_l;
                end
            end
        end
    endtask

    task pwr(input [11:0] a, input [31:0] d, input integer lag);
        integer i;
        begin : pwr_l
            @(posedge clk);
            if (lag >= 0) begin P_awaddr <= a; P_awvalid <= 1'b1; end
            if (lag <= 0) begin P_wdata  <= d; P_wvalid  <= 1'b1; end
            for (i = 0; i < ((lag < 0) ? -lag : lag); i = i + 1) @(posedge clk);
            if (lag > 0) begin P_wdata  <= d; P_wvalid  <= 1'b1; end
            if (lag < 0) begin P_awaddr <= a; P_awvalid <= 1'b1; end
            to = 0;
            forever begin
                @(posedge clk);
                if (P_awready) P_awvalid <= 1'b0;
                if (P_wready)  P_wvalid  <= 1'b0;
                if (P_bvalid) begin P_bready <= 1'b1; @(posedge clk); P_bready <= 1'b0; disable pwr_l; end
                to = to + 1;
                if (to > 32) begin
                    $display("FAIL T8 rep write timeout addr %03h lag %0d", a, lag); fails = fails + 1;
                    P_awvalid <= 1'b0; P_wvalid <= 1'b0; disable pwr_l;
                end
            end
        end
    endtask

    task prd(input [11:0] a, output [31:0] d);
        begin : prd_l
            @(posedge clk);
            P_araddr <= a; P_arvalid <= 1'b1; P_rready <= 1'b1; to = 0;
            forever begin
                @(posedge clk);
                if (P_arready) P_arvalid <= 1'b0;
                if (P_rvalid) begin d = P_rdata; @(posedge clk); P_rready <= 1'b0; disable prd_l; end
                to = to + 1;
                if (to > 32) begin d = 32'hDEAD_BEEF; P_arvalid <= 1'b0; P_rready <= 1'b0; disable prd_l; end
            end
        end
    endtask

    task lwr(input [11:0] a, input [31:0] d);
        begin : lwr_l
            @(posedge clk);
            L_awaddr <= a; L_awvalid <= 1'b1; L_wdata <= d; L_wvalid <= 1'b1; to = 0;
            forever begin
                @(posedge clk);
                if (L_awready) L_awvalid <= 1'b0;
                if (L_wready)  L_wvalid  <= 1'b0;
                if (L_bvalid) begin L_bready <= 1'b1; @(posedge clk); L_bready <= 1'b0; disable lwr_l; end
                to = to + 1;
                if (to > 32) begin
                    $display("FAIL liv write timeout %03h", a); fails = fails + 1;
                    L_awvalid <= 1'b0; L_wvalid <= 1'b0; disable lwr_l;
                end
            end
        end
    endtask

    task lrd(input [11:0] a, output [31:0] d);
        begin : lrd_l
            @(posedge clk);
            L_araddr <= a; L_arvalid <= 1'b1; L_rready <= 1'b1; to = 0;
            forever begin
                @(posedge clk);
                if (L_arready) L_arvalid <= 1'b0;
                if (L_rvalid) begin d = L_rdata; @(posedge clk); L_rready <= 1'b0; disable lrd_l; end
                to = to + 1;
                if (to > 32) begin d = 32'hDEAD_BEEF; L_arvalid <= 1'b0; L_rready <= 1'b0; disable lrd_l; end
            end
        end
    endtask

    integer i, lag, dummy, mism;
    reg [31:0] got, got2, t0, tr, tf, o9, s9;

    initial begin
        pol = 2; settle = 8; thrhi = 112; probe_idx = 20000; norep = 0;
        dummy = $value$plusargs("NOREPARK=%d", norep);
        dummy = $value$plusargs("POL=%d", pol);
        dummy = $value$plusargs("SETTLE=%d", settle);
        dummy = $value$plusargs("THRHI=%d", thrhi);
        dummy = $value$plusargs("PROBE=%d", probe_idx);
        $readmemh("stim_scene.hex", stim);
        if ($test$plusargs("DUMP")) lfd = $fopen("desc_lat.txt", "w");
        if (probe_idx >= NSAMP) probe_idx = NSAMP / 2;

        fails = 0; t4_bad = 0; mism = 0;
        n_ref = 0; n_rep = 0; n_liv = 0; b_ref = 0; b_rep = 0; b_liv = 0;
        last_cyc_stamp = 0; probe_seen_cyc = -1; rep_hs_cnt = 0; exp_cyc = 0; exp_samp = 0;
        widx_ref = 0; widx_rep = 0; ref_svalid = 0; rep_valid = 0;
        liv_feed = 0; liv_flood = 0; ctrl_out = 8'h20;
        snap_watch = 0; snap_in = 0; snap_got = 0;
        n_awaddr = 0; n_awvalid = 0; n_wdata = 0; n_wvalid = 0; n_bready = 0;
        n_araddr = 0; n_arvalid = 0; n_rready = 0;
        P_awaddr = 0; P_awvalid = 0; P_wdata = 0; P_wvalid = 0; P_bready = 0;
        P_araddr = 0; P_arvalid = 0; P_rready = 0;
        L_awaddr = 0; L_awvalid = 0; L_wdata = 0; L_wvalid = 0; L_bready = 0;
        L_araddr = 0; L_arvalid = 0; L_rready = 0;

        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge aclk);
        arst = 1'b0;
        repeat (10) @(posedge clk);

        prd(12'h000, got);
        if (got !== 32'h5031_4857) begin $display("FAIL wrapper ID %08h", got); fails = fails + 1; end
        for (lag = -4; lag <= 4; lag = lag + 1) begin
            pwr(12'h028, 32'hA5A5_0000 + lag + 16, lag);
            prd(12'h028, got);
            if (got !== 32'hA5A5_0000 + lag + 16) begin
                $display("FAIL T8 readback lag %0d got %08h", lag, got); fails = fails + 1;
            end
        end
        $display("T8 misaligned AW/W writes done");

        nwr(8'h04, 32'h0000_0002); repeat (300) @(posedge clk);
        nwr(8'h04, 32'h0000_0000); repeat (300) @(posedge clk);
        nwr(8'h0C, {4'd0, 12'd32, 4'd0, thrhi[11:0]});
        nwr(8'h10, {16'd16384, 8'd4, 8'd1});
        nwr(8'h14, {8'd64, 8'd3, 8'd6, 4'd0, 4'd1});
        nwr(8'h18, {15'd0, norep[0], 6'd0, 2'd0, 5'd0, 3'd2});
        nwr(8'h1C, {settle[15:0], 16'd256});
        nwr(8'h20, {8'd3, 8'd3, 8'd12, 8'd32});
        nwr(8'h24, {8'd1, 8'd64, 16'd4096});
        nwr(8'h28, {16'd512, 16'd88});
        nwr(8'h04, {28'd0, pol[1:0], 2'b01});

        pwr(12'h028, probe_idx, 0);  pwr(12'h02C, 32'd0, 0);
        pwr(12'h004, 32'h0000_0002, 0);
        lwr(12'h004, 32'h0000_0003);

        ref_svalid = 1'b1; rep_valid = 1'b1; liv_feed = 1'b1;

        repeat (40000) @(posedge clk);
        snap_watch = 1'b1;
        pwr(12'h040, 32'd1, 0);

        lwr(12'h044, {23'd0, 1'b1, 5'd0, 3'd5});
        repeat (1000) @(posedge clk); ctrl_out[5] = 1'b0;
        repeat (500)  @(posedge clk); ctrl_out[5] = 1'b1;

        wait (widx_ref == NTOT && widx_rep == NTOT && widx_liv == NTOT);
        repeat (40000) @(posedge clk);
        ref_svalid = 1'b0; rep_valid = 1'b0; liv_feed = 1'b0;
        repeat (2000) @(posedge clk);

        $display("descriptors: ref %0d  rep %0d  liv %0d", n_ref, n_rep, n_liv);
        if (n_ref == 0) begin $display("FAIL scene produced no descriptors"); fails = fails + 1; end
        if (n_rep != n_ref) begin $display("FAIL T1 count rep %0d ref %0d", n_rep, n_ref); fails = fails + 1; end
        if (n_liv != n_ref) begin $display("FAIL T2 count liv %0d ref %0d", n_liv, n_ref); fails = fails + 1; end
        for (i = 0; i < n_ref && i < DMAX; i = i + 1) begin
            if (d_rep[i] !== d_ref[i]) begin mism = mism + 1; if (mism < 4) $display("FAIL T1 desc %0d rep %h ref %h", i, d_rep[i], d_ref[i]); end
            if (d_liv[i] !== d_ref[i]) begin mism = mism + 1; if (mism < 4) $display("FAIL T2 desc %0d liv %h ref %h", i, d_liv[i], d_ref[i]); end
        end
        if (mism) fails = fails + 1; else $display("T1 T2 descriptors identical (%0d)", n_ref);

        if ($test$plusargs("DUMP")) begin
            dfd = $fopen("desc_ref.hex", "w");
            for (i = 0; i < n_ref && i < DMAX; i = i + 1) $fdisplay(dfd, "%032h", d_ref[i]);
            $fclose(dfd);
            $display("dumped %0d reference descriptors to desc_ref.hex", n_ref);
            $fclose(lfd); lfd = 0;
        end

        if (t4_bad) begin $display("FAIL T4 stamp violations %0d", t4_bad); fails = fails + 1; end
        else $display("T4 stamps ok");

        prd(12'h008, got);
        prd(12'h030, got2);
        if (!got[3]) begin $display("FAIL T5 probe not hit"); fails = fails + 1; end
        else if (got2 !== probe_seen_cyc[31:0]) begin
            $display("FAIL T5 probe_t %0d bench %0d", got2, probe_seen_cyc); fails = fails + 1;
        end else $display("T5 probe timestamp exact (%0d)", got2);

        prd(12'h008, got);
        if (!got[0]) begin $display("FAIL T6 snapshot not done"); fails = fails + 1; end
        else begin
            mism = 0;
            for (i = 0; i < 128; i = i + 1) begin
                prd(12'h400 + 4*i, got2);
                if (got2[9:0] !== snap_exp[i]) begin mism = mism + 1; if (mism < 3) $display("FAIL T6 ch %0d %0d vs %0d", i, got2[9:0], snap_exp[i]); end
            end
            if (mism) fails = fails + 1; else $display("T6 snapshot matches the taps");
        end

        lrd(12'h048, t0); lrd(12'h04C, tr); lrd(12'h050, tf); lrd(12'h008, got);
        if (!got[1] || !got[2]) begin $display("FAIL T7 edges not seen %b", got[2:1]); fails = fails + 1; end
        else if ((tf - t0) < 1000 || (tf - t0) > 1004 || (tr - t0) < 1500 || (tr - t0) > 1504) begin
            $display("FAIL T7 fall %0d rise %0d", tf - t0, tr - t0); fails = fails + 1;
        end else $display("T7 edge timer fall %0d rise %0d cycles", tf - t0, tr - t0);

        lrd(12'h020, got);
        if (got !== 32'd0 || exp_drop != 0) begin $display("FAIL T3 overflow during scene %0d (expected %0d)", got, exp_drop); fails = fails + 1; end
        liv_flood = 1'b1;
        repeat (20000) @(posedge clk);
        liv_flood = 1'b0;
        repeat (50) @(posedge clk);
        lrd(12'h020, got);
        if (got == 32'd0) begin $display("FAIL T3 flood produced no overflow"); fails = fails + 1; end
        else if (got !== exp_drop) begin $display("FAIL T3 overflow count %0d expected %0d", got, exp_drop); fails = fails + 1; end
        else $display("T3 overflow count exact under flood (%0d dropped)", got);

        repeat (3000) @(posedge clk);
        lwr(12'h004, 32'h0000_0001);
        repeat (50) @(posedge clk);
        lrd(12'h020, o9); lrd(12'h018, s9);
        liv_flood = 1'b1;
        repeat (5000) @(posedge clk);
        liv_flood = 1'b0;
        repeat (50) @(posedge clk);
        lrd(12'h020, got); lrd(12'h018, got2);
        if (got !== o9 || got2 !== s9) begin
            $display("FAIL T9 stopped live path moved: ovf %0d->%0d samp %0d->%0d", o9, got, s9, got2);
            fails = fails + 1;
        end else $display("T9 stopped live path took nothing under flood");

        prd(12'h008, got);
        if (got[4]) begin $display("FAIL descriptor framing error"); fails = fails + 1; end

        if (fails == 0) $display("HWWRAP_PASS");
        else            $display("HWWRAP_FAIL %0d", fails);
        $finish;
    end

    initial begin
        repeat (8*NSAMP + 600000) @(posedge clk);
        $display("HWWRAP_FAIL watchdog");
        $finish;
    end

endmodule
