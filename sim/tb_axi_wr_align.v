// tb_axi_wr_align.v -- testbench: AXI4-Lite writes with address and data on different cycles, and register readback.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_axi_wr_align;

    localparam integer TIMEOUT = 64;

    reg clk = 1'b0;
    reg rstn = 1'b0;
    always #2.5 clk = ~clk;

    reg  [7:0]  awaddr;   reg awvalid;   wire awready;
    reg  [31:0] wdata;    reg [3:0] wstrb; reg wvalid; wire wready;
    wire [1:0]  bresp;    wire bvalid;   reg bready;
    reg  [7:0]  araddr;   reg arvalid;   wire arready;
    wire [31:0] rdata;    wire [1:0] rresp; wire rvalid; reg rready;

    p1_axil_csr dut (
        .clk(clk), .aresetn(rstn),
        .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid),
        .s_axi_wready(wready), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid),
        .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .o_enable(), .o_srst(), .o_policy(), .o_thr_hi(), .o_thr_lo(),
        .o_nf_up(), .o_nf_dn(), .o_nf_unfreeze(), .o_gap(), .o_hang(),
        .o_minfr(), .o_maxdur(), .o_winlg(), .o_slice(), .o_dwell(),
        .o_settle(), .o_bwgate(), .o_pwgate(), .o_acq(), .o_miss(),
        .o_tgate(), .o_hold(), .o_margin(), .o_bwcorr(), .o_latadj(),
        .i_blind(1'b0), .i_desc_ovf(1'b0), .i_nlinks(8'd0),
        .i_cnt_desc(32'h1111_2222), .i_cnt_retune(32'h3333_4444),
        .i_cnt_blind(32'h5555_6666), .i_cnt_frame(32'h7777_8888),
        .i_cnt_drop(32'h9999_AAAA));

    integer fails;
    integer to;
    integer lag;
    reg [31:0] got;

    localparam integer NWR = 9;
    reg [7:0] wr_addr [0:NWR-1];
    integer   r, q;
    reg [31:0] rb [0:NWR-1];

    task wr_aw_first(input [7:0] a, input [31:0] d, input integer lag);
        begin : wr_aw_first_loop
            @(posedge clk);
            awaddr <= a; awvalid <= 1'b1;
            repeat (lag) @(posedge clk);
            wdata <= d; wstrb <= 4'hF; wvalid <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (awready && wready) begin
                    awvalid <= 1'b0; wvalid <= 1'b0;
                end
                if (bvalid) begin
                    bready <= 1'b1;
                    @(posedge clk);
                    bready <= 1'b0;
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable wr_aw_first_loop;
                end
                to = to + 1;
                if (to > TIMEOUT) begin
                    $display("AXI_ALIGN_TIMEOUT aw-first addr=%02h lag=%0d",
                             a, lag);
                    fails = fails + 1;
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable wr_aw_first_loop;
                end
            end
        end
    endtask

    task wr_w_first(input [7:0] a, input [31:0] d, input integer lag);
        begin : wr_w_first_loop
            @(posedge clk);
            wdata <= d; wstrb <= 4'hF; wvalid <= 1'b1;
            repeat (lag) @(posedge clk);
            awaddr <= a; awvalid <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (awready && wready) begin
                    awvalid <= 1'b0; wvalid <= 1'b0;
                end
                if (bvalid) begin
                    bready <= 1'b1;
                    @(posedge clk);
                    bready <= 1'b0;
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable wr_w_first_loop;
                end
                to = to + 1;
                if (to > TIMEOUT) begin
                    $display("AXI_ALIGN_TIMEOUT w-first addr=%02h lag=%0d",
                             a, lag);
                    fails = fails + 1;
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable wr_w_first_loop;
                end
            end
        end
    endtask

    task rd(input [7:0] a, output [31:0] d);
        begin : rd_loop
            @(posedge clk);
            araddr <= a; arvalid <= 1'b1; rready <= 1'b1;
            to = 0;
            forever begin
                @(posedge clk);
                if (arready) arvalid <= 1'b0;
                if (rvalid) begin
                    d = rdata;
                    @(posedge clk);
                    rready <= 1'b0;
                    disable rd_loop;
                end
                to = to + 1;
                if (to > TIMEOUT) begin
                    $display("AXI_READ_TIMEOUT addr=%02h", a);
                    fails = fails + 1;
                    arvalid <= 1'b0; rready <= 1'b0;
                    d = 32'hDEAD_DEAD;
                    disable rd_loop;
                end
            end
        end
    endtask

    task chk(input [31:0] a, input [31:0] b, input [255:0] name);
        begin
            if (a !== b) begin
                $display("MISMATCH %0s got %08h want %08h", name, a, b);
                fails = fails + 1;
            end
        end
    endtask

    initial begin
        fails = 0;
        awvalid = 0; wvalid = 0; bready = 0; arvalid = 0; rready = 0;
        awaddr = 0; wdata = 0; wstrb = 0; araddr = 0;
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (5) @(posedge clk);

        rd(8'h00, got);  chk(got, 32'h5031_4348, "ID");

        for (lag = 1; lag <= 4; lag = lag + 1) begin
            wr_aw_first(8'h0C, 32'h0000_0000 | (lag << 16) | 32'h0000_0040,
                        lag);
            rd(8'h0C, got);
            chk(got, (lag << 16) | 32'h0000_0040, "THR aw-first");

            wr_w_first(8'h10, 32'h0000_0000 | (lag << 24) | 32'h0000_0102,
                       lag);
            rd(8'h10, got);
            chk(got, (lag << 24) | 32'h0000_0102, "NFS w-first");
        end

        begin : same_cycle
        @(posedge clk);
        awaddr <= 8'h04; awvalid <= 1'b1;
        wdata  <= 32'h0000_000D; wstrb <= 4'hF; wvalid <= 1'b1;
        to = 0;
        forever begin
            @(posedge clk);
            if (awready && wready) begin awvalid <= 1'b0; wvalid <= 1'b0; end
            if (bvalid) begin
                bready <= 1'b1; @(posedge clk); bready <= 1'b0;
                disable same_cycle;
            end
            to = to + 1;
            if (to > TIMEOUT) begin
                $display("AXI_ALIGN_TIMEOUT same-cycle");
                fails = fails + 1;
                awvalid <= 1'b0; wvalid <= 1'b0;
                disable same_cycle;
            end
        end
        end

        rd(8'h04, got);  chk(got, 32'h0000_000D, "CTRL readback");
        rd(8'h08, got);
        if (got[31:16] !== 16'd0) begin
            $display("STATUS upper bits not zero-extended: %08h", got);
            fails = fails + 1;
        end
        rd(8'h2C, got);  chk(got, 32'h1111_2222, "CNT_DESC");
        rd(8'h30, got);  chk(got, 32'h3333_4444, "CNT_RETUNE");
        rd(8'h34, got);  chk(got, 32'h5555_6666, "CNT_BLIND");
        rd(8'h38, got);  chk(got, 32'h7777_8888, "CNT_FRAME");
        rd(8'h3C, got);  chk(got, 32'h9999_AAAA, "CNT_STALL");
        rd(8'h14, got);
        rd(8'h18, got);
        rd(8'h1C, got);
        rd(8'h20, got);
        rd(8'h24, got);
        rd(8'h28, got);

        wr_addr[0] = 8'h04; wr_addr[1] = 8'h0C; wr_addr[2] = 8'h10;
        wr_addr[3] = 8'h14; wr_addr[4] = 8'h18; wr_addr[5] = 8'h1C;
        wr_addr[6] = 8'h20; wr_addr[7] = 8'h24; wr_addr[8] = 8'h28;

        for (r = 0; r < NWR; r = r + 1)
            wr_aw_first(wr_addr[r], 32'h0000_0000, 1);

        for (r = 0; r < NWR; r = r + 1) begin
            wr_aw_first(wr_addr[r], 32'hFFFF_FFFF, 1);
            for (q = 0; q < NWR; q = q + 1) rd(wr_addr[q], rb[q]);
            for (q = 0; q < NWR; q = q + 1) begin
                if (q == r) begin
                    if (rb[q] !== 32'hFFFF_FFFF) begin
                        $display("CSR WRITE LOST addr %02h got %08h",
                                 wr_addr[q], rb[q]);
                        fails = fails + 1;
                    end
                end else if (rb[q] !== 32'h0000_0000) begin
                    $display("CSR ALIAS: write to %02h disturbed %02h (%08h)",
                             wr_addr[r], wr_addr[q], rb[q]);
                    fails = fails + 1;
                end
            end
            wr_aw_first(wr_addr[r], 32'h0000_0000, 1);
        end

        wr_aw_first(8'h28, 32'h0000_0000, 1);
        @(posedge clk);
        awaddr <= 8'h28; awvalid <= 1'b1;
        wdata  <= 32'hFFFF_FFFF; wstrb <= 4'h5; wvalid <= 1'b1;
        to = 0;
        begin : strb_wr
            forever begin
                @(posedge clk);
                if (awready && wready) begin awvalid <= 1'b0; wvalid <= 1'b0; end
                if (bvalid) begin
                    bready <= 1'b1; @(posedge clk); bready <= 1'b0;
                    disable strb_wr;
                end
                to = to + 1;
                if (to > TIMEOUT) begin
                    $display("AXI_ALIGN_TIMEOUT wstrb");
                    fails = fails + 1;
                    awvalid <= 1'b0; wvalid <= 1'b0;
                    disable strb_wr;
                end
            end
        end
        rd(8'h28, got);  chk(got, 32'h00FF_00FF, "WSTRB byte merge");
        wr_aw_first(8'h28, 32'h0000_0000, 1);

        $display("---------------------------------------------");
        if (fails == 0) $display("AXI_ALIGN_PASS");
        else            $display("AXI_ALIGN_FAIL (%0d)", fails);
        $display("---------------------------------------------");
        $finish;
    end

    initial begin
        repeat (200000) @(posedge clk);
        $display("AXI_ALIGN_FAIL watchdog");
        $finish;
    end

endmodule
