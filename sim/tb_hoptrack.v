// tb_hoptrack.v -- testbench: hop tracker window policies.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_hoptrack;

    localparam integer M = 128, MW = 7, LW = 10, NPOS = 4;

    reg clk = 1'b0, rstn = 1'b0, srst = 1'b0;
    always #2.5 clk = ~clk;

    reg         fr_tick;
    reg [31:0]  fr_num;
    reg [31:0]  d_start, d_end;
    reg signed [15:0] d_fc;
    reg [15:0]  d_bw;
    reg [LW-1:0] d_pk;
    reg         d_valid;

    reg [1:0]   cfg_policy;

    wire [MW-1:0] win_lo, win_hi;
    wire          blind;
    wire [1:0]    win_pos;
    wire [31:0]   cnt_retune, cnt_blind;
    wire [7:0]    n_links;

    p1_hoptrack #(.M(M), .MW(MW), .LW(LW), .NL(8), .NLW(3),
                  .NPOS(NPOS), .NPW(2)) dut (
        .clk(clk), .rstn(rstn), .srst(srst),
        .fr_tick(fr_tick), .fr_num(fr_num),
        .d_start(d_start), .d_end(d_end), .d_fc(d_fc), .d_bw(d_bw),
        .d_pk(d_pk), .d_valid(d_valid),
        .cfg_policy(cfg_policy), .cfg_winlg(3'd2), .cfg_slice(2'd1),
        .cfg_dwell(16'd40), .cfg_settle(16'd4),
        .cfg_bwgate(16'd512), .cfg_pwgate(8'd12), .cfg_tgate(32'd1048576),
        .cfg_acq(8'd3), .cfg_miss(8'd3), .cfg_hold(16'd20), .cfg_margin(8'd1),
        .win_lo(win_lo), .win_hi(win_hi), .blind(blind), .win_pos(win_pos),
        .cnt_retune(cnt_retune), .cnt_blind_fr(cnt_blind), .n_links(n_links));

    integer f, hopi, fails;
    integer seen [0:NPOS-1];
    integer park_frames, park_pos, left_park;
    integer hop_ch [0:3];
    reg [31:0] last_start;

    task frame_tick;
        begin
            @(posedge clk);
            fr_tick <= 1'b1;
            @(posedge clk);
            fr_tick <= 1'b0;
            fr_num  <= fr_num + 1;
        end
    endtask

    task send_desc(input integer ch, input integer st, input integer en);
        begin
            @(posedge clk);
            d_start <= st;
            d_end   <= en;
            d_fc    <= (ch < 64) ? (ch * 256) : ((ch - 128) * 256);
            d_bw    <= 16'd1024;
            d_pk    <= 10'd400;
            d_valid <= 1'b1;
            @(posedge clk);
            d_valid <= 1'b0;
        end
    endtask

    task run_policy(input [1:0] p, input integer nframes, input integer stop_at);
        integer i, k;
        begin
            cfg_policy = p;
            srst = 1'b1; @(posedge clk); @(posedge clk); srst = 1'b0;
            fr_num = 0; hopi = 0; last_start = 0;
            for (i = 0; i < NPOS; i = i + 1) seen[i] = 0;
            park_frames = 0; park_pos = -1; left_park = 0;
            for (i = 0; i < nframes; i = i + 1) begin
                frame_tick;
                seen[win_pos] = seen[win_pos] + 1;

                if ((i % 30) == 12 && i < stop_at) begin
                    k = hop_ch[hopi % 4];
                    send_desc(k, i * M, (i + 5) * M);
                    hopi = hopi + 1;
                end
                if (park_pos < 0 && i > 200 && (cfg_policy == 2'd2)) begin
                    park_pos = win_pos;
                end else if (park_pos >= 0 && win_pos != park_pos[1:0]) begin
                    left_park = 1;
                end
            end
        end
    endtask

    initial begin
        fails = 0;
        fr_tick = 0; fr_num = 0; d_valid = 0;
        d_start = 0; d_end = 0; d_fc = 0; d_bw = 0; d_pk = 0;
        cfg_policy = 2'd0;
        hop_ch[0] = 68; hop_ch[1] = 72; hop_ch[2] = 76; hop_ch[3] = 80;
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (5) @(posedge clk);

        run_policy(2'd0, 600, 100000);
        $display("SCAN  visits: %0d %0d %0d %0d  retunes %0d",
                 seen[0], seen[1], seen[2], seen[3], cnt_retune);
        if (!(seen[0] > 0 && seen[1] > 0 && seen[2] > 0 && seen[3] > 0)) begin
            $display("SCAN FAIL: not all positions visited");
            fails = fails + 1;
        end

        run_policy(2'd1, 600, 100000);
        $display("SLICE visits: %0d %0d %0d %0d  final pos %0d retunes %0d",
                 seen[0], seen[1], seen[2], seen[3], win_pos, cnt_retune);
        if (win_pos !== 2'd1) begin
            $display("SLICE FAIL: parked at %0d, expected 1", win_pos);
            fails = fails + 1;
        end
        if (seen[1] < 500) begin
            $display("SLICE FAIL: only %0d frames on the slice", seen[1]);
            fails = fails + 1;
        end

        run_policy(2'd2, 900, 400);
        $display("DIR   visits: %0d %0d %0d %0d  links %0d retunes %0d",
                 seen[0], seen[1], seen[2], seen[3], n_links, cnt_retune);
        if (seen[2] < 100) begin
            $display("DIR FAIL: never dwelt on the hop set position (%0d)",
                     seen[2]);
            fails = fails + 1;
        end
        if (left_park == 0) begin
            $display("DIR FAIL: never left the park after the link went quiet");
            fails = fails + 1;
        end
        if (n_links == 0) begin
            $display("DIR FAIL: no link acquired");
            fails = fails + 1;
        end

        hop_ch[0] = 4; hop_ch[1] = 8; hop_ch[2] = 12; hop_ch[3] = 16;
        run_policy(2'd2, 900, 400);
        $display("DIRLO visits: %0d %0d %0d %0d  links %0d retunes %0d",
                 seen[0], seen[1], seen[2], seen[3], n_links, cnt_retune);
        if (seen[0] < 100) begin
            $display("DIRLO FAIL: never dwelt on position 0, the hop set's own position (%0d)",
                     seen[0]);
            fails = fails + 1;
        end
        if (n_links == 0) begin
            $display("DIRLO FAIL: no link acquired in the lower half of the band");
            fails = fails + 1;
        end

        $display("---------------------------------------------");
        if (fails == 0) $display("HOPTRACK_PASS");
        else            $display("HOPTRACK_FAIL (%0d)", fails);
        $display("---------------------------------------------");
        $finish;
    end

    initial begin
        repeat (2000000) @(posedge clk);
        $display("HOPTRACK_FAIL watchdog");
        $finish;
    end

endmodule
