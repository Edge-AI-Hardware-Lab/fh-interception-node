// tb_p1_chain.v -- testbench: whole node on a synthetic replay scene, descriptors written to a file.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_p1_chain;

`include "scene.vh"

    reg clk = 1'b0;
    reg rstn = 1'b0;
    always #2.5 clk = ~clk;

    reg  [7:0]  awaddr;  reg awvalid;  wire awready;
    reg  [31:0] wdata;   reg [3:0] wstrb; reg wvalid; wire wready;
    wire [1:0]  bresp;   wire bvalid;  reg bready;
    reg  [7:0]  araddr;  reg arvalid;  wire arready;
    wire [31:0] rdata;   wire [1:0] rresp; wire rvalid; reg rready;

    wire [31:0] sdata;  reg svalid;  wire sready;
    wire [31:0] mdata;  wire mvalid; wire mlast;
    reg         mready;

    p1_top #(.ORACLE_EN(1)) dut (
        .clk(clk), .rstn(rstn),
        .s_axis_tdata(sdata), .s_axis_tvalid(svalid), .s_axis_tready(sready),
        .m_axis_tdata(mdata), .m_axis_tvalid(mvalid), .m_axis_tready(mready),
        .m_axis_tlast(mlast),
        .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid),
        .s_axi_wready(wready), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid),
        .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid),
        .s_axi_rready(rready));

    reg [31:0] stim [0:NSAMP-1];
    integer    widx;
    integer    pol, settle, slicep, thrhi, fd, ndesc, i, norep;
    integer    nfullwin;
    reg [1023:0] outname;
    reg [31:0] w0, w1, w2, w3, got;
    integer    beat;
    integer    to;

    localparam integer ORC_MAX = 4096;
    reg [1023:0] orcname;
    reg [31:0]   orc_at  [0:ORC_MAX-1];
    reg [1:0]    orc_pos [0:ORC_MAX-1];
    integer      orc_n, orc_k, orc_fd, orc_rc, orc_s, orc_p;
    reg          use_orc, orc_done;

    task wr(input [7:0] a, input [31:0] d);
        begin : wr_l
            @(posedge clk);
            awaddr <= a; awvalid <= 1'b1;
            wdata  <= d; wstrb <= 4'hF; wvalid <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (awready && wready) begin awvalid <= 1'b0; wvalid <= 1'b0; end
                if (bvalid) begin
                    bready <= 1'b1; @(posedge clk); bready <= 1'b0;
                    disable wr_l;
                end
                to = to + 1;
                if (to > 64) begin
                    $display("CSR WRITE TIMEOUT %02h", a);
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable wr_l;
                end
            end
        end
    endtask

    task rd(input [7:0] a, output [31:0] d);
        begin : rd_l
            @(posedge clk);
            araddr <= a; arvalid <= 1'b1; rready <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (arready) arvalid <= 1'b0;
                if (rvalid) begin
                    d = rdata; @(posedge clk); rready <= 1'b0; disable rd_l;
                end
                to = to + 1;
                if (to > 64) begin
                    d = 32'hDEAD_BEEF; arvalid <= 1'b0; rready <= 1'b0;
                    disable rd_l;
                end
            end
        end
    endtask

    integer dummy;

    initial begin
        pol = 2; settle = 8; slicep = 0; thrhi = 56; norep = 0;
        outname = "desc.txt";
        dummy = $value$plusargs("POL=%d", pol);
        dummy = $value$plusargs("SETTLE=%d", settle);
        dummy = $value$plusargs("SLICE=%d", slicep);
        dummy = $value$plusargs("THRHI=%d", thrhi);
        dummy = $value$plusargs("NOREPARK=%d", norep);
        dummy = $value$plusargs("OUT=%s", outname);

        orcname = "";
        orc_n   = 0;
        orc_done = 1'b1;
        use_orc = $value$plusargs("ORACLE=%s", orcname);
        if (use_orc) begin
            orc_fd = $fopen(orcname, "r");
            if (orc_fd == 0) begin
                $display("CHAIN_FAIL oracle schedule %0s not found", orcname);
                $finish;
            end
            orc_rc = 2;
            while (orc_rc == 2 && orc_n < ORC_MAX) begin
                orc_rc = $fscanf(orc_fd, "%d %d\n", orc_s, orc_p);
                if (orc_rc == 2) begin
                    orc_at [orc_n] = orc_s;
                    orc_pos[orc_n] = orc_p[1:0];
                    orc_n = orc_n + 1;
                end
            end
            $fclose(orc_fd);
            if (orc_n == 0) begin

                $display("CHAIN_FAIL oracle schedule %0s is empty", orcname);
                $finish;
            end
            orc_done = 1'b0;
            $display("oracle schedule %0s: %0d moves", orcname, orc_n);
        end

        $readmemh("stim_scene.hex", stim);
        widx = 0; svalid = 0; mready = 1'b1; nfullwin = 0;
        awvalid = 0; wvalid = 0; bready = 0; arvalid = 0; rready = 0;
        awaddr = 0; wdata = 0; wstrb = 0; araddr = 0;
        ndesc = 0; beat = 0;

        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (5) @(posedge clk);

        fd = $fopen(outname, "w");
        $fwrite(fd, "# start end fc_q88 bw_q88 pk id\n");

        rd(8'h00, got);
        if (got !== 32'h5031_4348) $display("ID MISMATCH %08h", got);

        wr(8'h04, 32'h0000_0002);
        repeat (300) @(posedge clk);
        wr(8'h04, 32'h0000_0000);
        repeat (300) @(posedge clk);

        wr(8'h0C, {4'd0, 12'd32, 4'd0, thrhi[11:0]});
        wr(8'h10, {16'd16384, 8'd4, 8'd1});
        wr(8'h14, {8'd64, 8'd3, 8'd6, 4'd0, 4'd1});
        wr(8'h18, {15'd0, norep[0], 6'd0, slicep[1:0], 5'd0, 3'd2});
        wr(8'h1C, {settle[15:0], 16'd256});
        wr(8'h20, {8'd3, 8'd3, 8'd12, 8'd32});
        wr(8'h24, {8'd1, 8'd64, 16'd4096});
        wr(8'h28, {16'd512, 16'd88});
        wr(8'h04, {28'd0, pol[1:0], 2'b01});

        svalid = 1'b1;
        wait (widx == (NSAMP-1));
        repeat (20000) @(posedge clk);
        svalid = 1'b0;

        wait (orc_done);

        rd(8'h08, got);  $display("STATUS      %08h", got);
        rd(8'h2C, got);  $display("CNT_DESC    %0d", got);
        rd(8'h30, got);  $display("CNT_RETUNE  %0d", got);
        rd(8'h34, got);  $display("CNT_BLIND   %0d", got);
        rd(8'h38, got);  $display("CNT_FRAME   %0d", got);
        rd(8'h3C, got);  $display("CNT_STALL   %0d", got);
        $fclose(fd);
        $display("policy %0d settle %0d slice %0d descriptors %0d",
                 pol, settle, slicep, ndesc);
        $display("full-window descriptors %0d of %0d (segmenter flagged the whole window)",
                 nfullwin, ndesc);
        if (ndesc > 0) $display("CHAIN_PASS");
        else           $display("CHAIN_FAIL no descriptors");
        $finish;
    end

    integer orc_applied;
    initial begin
        orc_applied = 0;
        wait (svalid === 1'b1);
        if (use_orc) begin
            for (orc_k = 0; orc_k < orc_n; orc_k = orc_k + 1) begin
                if (orc_at[orc_k] > 0) wait (widx >= orc_at[orc_k]);
                wr(8'h40, {30'd0, orc_pos[orc_k]});
                orc_applied = orc_applied + 1;
            end
            $display("oracle moves applied %0d of %0d", orc_applied, orc_n);
            orc_done = 1'b1;
        end
    end

    assign sdata = stim[widx];

    always @(posedge clk) begin
        if (rstn && svalid && sready && (widx < (NSAMP-1))) widx <= widx + 1;
    end

    always @(posedge clk) begin
        if (rstn && mvalid && mready) begin
            case (beat)
            0: w0 <= mdata;
            1: w1 <= mdata;
            2: w2 <= mdata;
            3: begin
                 w3 <= mdata;
                 $fwrite(fd, "%0d %0d %0d %0d %0d %0d\n",
                         w0, w1, $signed(w2[15:0]), w2[31:16],
                         mdata[15:0], mdata[23:16]);
                 ndesc <= ndesc + 1;

                 if (w2[31:16] >= 16'd7936) nfullwin <= nfullwin + 1;
               end
            endcase
            beat <= (beat == 3) ? 0 : (beat + 1);
        end
    end

    initial begin
        repeat (4*NSAMP + 400000) @(posedge clk);
        $display("CHAIN_FAIL watchdog");
        $finish;
    end

endmodule
