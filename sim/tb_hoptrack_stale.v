// tb_hoptrack_stale.v -- testbench: hop tracker retirement of stale links.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module tb_hoptrack_stale;

    localparam integer M = 128, MW = 7, LW = 10, NL = 8, NPOS = 4;
    localparam integer TG_FR = 8192;
    localparam integer TMAX  = 17400;

    reg clk = 1'b0;
    always #2.5 clk = ~clk;

    reg               rstn = 1'b0, srst = 1'b0;
    reg               fr_tick = 1'b0;
    reg  [31:0]       fr_num = 32'd0;
    reg  [31:0]       d_start = 32'd0, d_end = 32'd0;
    reg  signed [15:0] d_fc = 16'sd0;
    reg  [15:0]       d_bw = 16'd0;
    reg  [LW-1:0]     d_pk = {LW{1'b0}};
    reg               d_valid = 1'b0;
    reg               cfg_nr  = 1'b0;
    reg  [15:0]       cfg_st  = 16'd8;
    reg  [15:0]       cfg_hd  = 16'd64;
    reg  [1:0]        cfg_pol = 2'd2;
    reg  [1:0]        cfg_slc = 2'd0;
    reg  [1:0]        cfg_orc = 2'd0;
    reg  [1:0]        cfg_pol_o = 2'd2;
    reg  [1:0]        cfg_orc_o = 2'd0;

    wire [MW-1:0] win_lo, win_hi;
    wire          blind;
    wire [1:0]    win_pos;
    wire [31:0]   cnt_retune, cnt_blind;
    wire [7:0]    n_links;

    p1_hoptrack #(.M(M), .MW(MW), .LW(LW), .NL(NL), .NLW(3),
                  .NPOS(NPOS), .NPW(2)) dut (
        .clk(clk), .rstn(rstn), .srst(srst),
        .fr_tick(fr_tick), .fr_num(fr_num),
        .d_start(d_start), .d_end(d_end), .d_fc(d_fc), .d_bw(d_bw),
        .d_pk(d_pk), .d_valid(d_valid),
        .cfg_policy(cfg_pol), .cfg_winlg(3'd2), .cfg_slice(cfg_slc), .cfg_orcpos(cfg_orc),
        .cfg_dwell(16'd256), .cfg_settle(cfg_st),
        .cfg_bwgate(16'd512), .cfg_pwgate(8'd12), .cfg_tgate(32'd1048576),
        .cfg_acq(8'd3), .cfg_miss(8'd3), .cfg_hold(cfg_hd), .cfg_margin(8'd1),
`ifndef PRE_NOREPARK
        .cfg_norepark(cfg_nr),
`endif
        .win_lo(win_lo), .win_hi(win_hi), .blind(blind), .win_pos(win_pos),
        .cnt_retune(cnt_retune), .cnt_blind_fr(cnt_blind), .n_links(n_links));

    wire [MW-1:0] win_lo_o, win_hi_o;
    wire          blind_o;
    wire [1:0]    win_pos_o;
    wire [31:0]   cnt_retune_o, cnt_blind_o;
    wire [7:0]    n_links_o;

    p1_hoptrack #(.M(M), .MW(MW), .LW(LW), .NL(NL), .NLW(3),
                  .NPOS(NPOS), .NPW(2), .ORACLE_EN(1)) dut_o (
        .clk(clk), .rstn(rstn), .srst(srst),
        .fr_tick(fr_tick), .fr_num(fr_num),
        .d_start(d_start), .d_end(d_end), .d_fc(d_fc), .d_bw(d_bw),
        .d_pk(d_pk), .d_valid(d_valid),
        .cfg_policy(cfg_pol_o), .cfg_winlg(3'd2), .cfg_slice(cfg_slc), .cfg_orcpos(cfg_orc_o),
        .cfg_dwell(16'd256), .cfg_settle(cfg_st),
        .cfg_bwgate(16'd512), .cfg_pwgate(8'd12), .cfg_tgate(32'd1048576),
        .cfg_acq(8'd3), .cfg_miss(8'd3), .cfg_hold(cfg_hd), .cfg_margin(8'd1),
`ifndef PRE_NOREPARK
        .cfg_norepark(cfg_nr),
`endif
        .win_lo(win_lo_o), .win_hi(win_hi_o), .blind(blind_o), .win_pos(win_pos_o),
        .cnt_retune(cnt_retune_o), .cnt_blind_fr(cnt_blind_o), .n_links(n_links_o));

    integer    nbad;
    integer    f;
    reg [31:0] fbase;
    integer    i, k, n, x, maxnl;
    integer    tfr;
    integer    mx;

    reg [1:0]  tr_pos [0:TMAX-1];
    reg        tr_bl  [0:TMAX-1];
    reg [31:0] tr_rt  [0:TMAX-1];
    reg [1:0]  rf_pos [0:TMAX-1];
    reg        rf_bl  [0:TMAX-1];
    reg [31:0] rf_rt  [0:TMAX-1];

    reg        mon_en = 1'b0;
    reg        prev_v [0:NL-1];
    integer    nret;
    integer    ret_fr [0:NL-1];
    integer    inv_bad;
    integer    cnt_v;

    reg        tick_q = 1'b0;
    reg [1:0]  pos_d  = 2'd0, pos_od = 2'd0;
    integer    ret_offtick = 0;
    integer    win_bad = 0, win_n = 0;
    integer    lk_bad = 0, lk_n = 0;
    integer    rst_bad = 0, rst_n = 0;
    always @(posedge clk) begin
        tick_q <= fr_tick;
        pos_d  <= win_pos;
        pos_od <= win_pos_o;
    end

    always @(negedge clk) begin
        if (mon_en) begin
            win_n = win_n + 1;
            if (win_lo !== {pos_d, 5'b00000} || win_hi !== {pos_d, 5'b11111} ||
                win_lo_o !== {pos_od, 5'b00000} || win_hi_o !== {pos_od, 5'b11111}) begin
                if (win_bad < 5)
                    $display("  BAD window bounds: pos %0d lo %0d hi %0d (oracle node pos %0d lo %0d hi %0d)",
                             pos_d, win_lo, win_hi, pos_od, win_lo_o, win_hi_o);
                win_bad = win_bad + 1;
            end
            if (cfg_pol == cfg_pol_o && cfg_pol != 2'd3) begin
                lk_n = lk_n + 1;
                if (win_pos !== win_pos_o || blind !== blind_o || cnt_retune !== cnt_retune_o ||
                    n_links !== n_links_o || win_lo !== win_lo_o || win_hi !== win_hi_o) begin
                    if (lk_bad < 5)
                        $display("  BAD lockstep (policy %0d): pos %0d/%0d blind %0d/%0d retunes %0d/%0d",
                                 cfg_pol, win_pos, win_pos_o, blind, blind_o, cnt_retune, cnt_retune_o);
                    lk_bad = lk_bad + 1;
                end
            end
            cnt_v = 0;
            for (mx = 0; mx < NL; mx = mx + 1) begin
                if (dut.l_v[mx] === 1'b1) cnt_v = cnt_v + 1;
                if (prev_v[mx] === 1'b1 && dut.l_v[mx] === 1'b0) begin
                    nret = nret + 1;
                    ret_fr[mx] = tfr;
                    if (tick_q !== 1'b1) ret_offtick = ret_offtick + 1;
                end
                prev_v[mx] = dut.l_v[mx];
            end
            if (cnt_v != n_links) begin
                if (inv_bad < 5)
                    $display("  BAD invariant: n_links %0d but %0d valid links (frame %0d)",
                             n_links, cnt_v, f);
                inv_bad = inv_bad + 1;
            end
        end
    end

    task do_reset;
        begin
            mon_en = 1'b0;
            @(posedge clk); srst <= 1'b1;
            @(posedge clk);
            #1;
            rst_n = rst_n + 1;
            if (win_lo !== 7'd0 || win_hi !== 7'd127 || blind !== 1'b1 ||
                win_lo_o !== 7'd0 || win_hi_o !== 7'd127 || blind_o !== 1'b1) begin
                if (rst_bad < 5)
                    $display("  BAD reset values: lo %0d hi %0d blind %0d", win_lo, win_hi, blind);
                rst_bad = rst_bad + 1;
            end
            @(posedge clk); srst <= 1'b0;
            @(posedge clk);
            #1;
            for (x = 0; x < NL; x = x + 1) begin prev_v[x] = 1'b0; ret_fr[x] = -1; end
            nret = 0; inv_bad = 0; f = 0;
            mon_en = 1'b1;
        end
    endtask

    task tick;
        begin
            @(posedge clk); fr_tick <= 1'b1; fr_num <= fbase + f;
            tfr = f;
            @(posedge clk); fr_tick <= 1'b0;
            #1;
        end
    endtask

    task tick_sparse(input integer gap);
        begin
            @(posedge clk); fr_tick <= 1'b1; fr_num <= fbase + f;
            tfr = f;
            @(posedge clk); fr_tick <= 1'b0;
            repeat (gap) @(posedge clk);
            #1;
        end
    endtask

    task send(input integer ch, input integer st_fr, input integer en_fr,
              input [15:0] bw, input [9:0] pk);
        begin
            @(posedge clk);
            d_start <= (fbase + st_fr) * M;
            d_end   <= (fbase + en_fr) * M;
            d_fc    <= (ch < 64) ? (ch * 256) : ((ch - 128) * 256);
            d_bw    <= bw;
            d_pk    <= pk;
            d_valid <= 1'b1;
            @(posedge clk); d_valid <= 1'b0;
            #1;
        end
    endtask

    task emit(input integer on, input integer off, input integer per,
              input integer pos, input [15:0] bw, input [9:0] pk);
        integer s, kk;
        begin
            s = f - 11;
            if (s >= on && s < off && ((s - on) % per) == 0) begin
                kk = (s - on) / per;
                send(pos * 32 + 4 + 4 * (kk % 4), s, s + 5, bw, pk);
            end
        end
    endtask

    task emit_w(input integer on, input integer off, input integer per,
                input integer pos, input [15:0] bw, input [9:0] pk);
        integer s, kk;
        begin
            s = f - 11;
            if (s >= on && s < off && ((s - on) % per) == 0 &&
                win_pos == pos && !blind) begin
                kk = (s - on) / per;
                send(pos * 32 + 4 + 4 * (kk % 4), s, s + 5, bw, pk);
            end
        end
    endtask

    task run_t10(input nr);
        begin
            fbase = 32'd0;
            cfg_nr = nr;
            do_reset;
            for (f = 0; f < TMAX; f = f + 1) begin
                tick;
                emit_w(100, 3100, 30, 2, 16'd1024, 10'd400);
                emit_w(3400, TMAX, 30, 0, 16'd1024, 10'd400);
                tr_pos[f] = win_pos; tr_bl[f] = blind; tr_rt[f] = cnt_retune;
            end
            cfg_nr = 1'b0;
        end
    endtask

    task check(input cond, input [8*64-1:0] what);
        begin
            if (cond) $display("  ok   %0s", what);
            else begin $display("  BAD  %0s", what); nbad = nbad + 1; end
        end
    endtask

    task run_t1(input [31:0] base, input integer rec);
        begin
            fbase = base;
            do_reset;
            for (f = 0; f < TMAX; f = f + 1) begin
                tick;
                emit(100, 3100, 30, 2, 16'd1024, 10'd400);
                if (rec) begin
                    rf_pos[f] = win_pos; rf_bl[f] = blind; rf_rt[f] = cnt_retune;
                end else begin
                    tr_pos[f] = win_pos; tr_bl[f] = blind; tr_rt[f] = cnt_retune;
                end
            end
        end
    endtask

    integer ok_pos, s_last, lste_fr, exp_ret, w0, w1, rt_w, bl_w;
    integer seen0, seen1, seen2, seen3, storm_rt, ndiff, first_diff;
    integer kwrap [0:9];
    integer hits_before;

    reg [15:0] bwtab [0:9];
    reg [9:0]  pktab [0:9];
    reg [7:0]  c1tr [0:TMAX-1];
    reg [7:0]  c2tr [0:TMAX-1];
    integer    kk2, s2, kp, fd, rt0, nchg, badstep, badrt, badper, lastchg;

    initial begin
        nbad = 0;
        fbase = 32'd0;
        repeat (10) @(posedge clk);
        rstn <= 1'b1;
        repeat (5) @(posedge clk);

        $display("T1  silent best link: storm bounded, scanning resumes");
        run_t1(32'd0, 1);
        ok_pos = 0;
        for (i = 1000; i < 3000; i = i + 1) if (rf_pos[i] == 2'd2) ok_pos = ok_pos + 1;
        s_last  = 100 + 30 * ((3100 - 1 - 100) / 30);
        lste_fr = s_last + 5;

        exp_ret = lste_fr + TG_FR + 2;
        while ((exp_ret % NL) != 0) exp_ret = exp_ret + 1;
        w0 = exp_ret + 300;  w1 = TMAX;
        rt_w = rf_rt[w1-1] - rf_rt[w0-1];
        bl_w = 0; seen0 = 0; seen1 = 0; seen2 = 0; seen3 = 0;
        for (i = w0; i < w1; i = i + 1) begin
            if (rf_bl[i]) bl_w = bl_w + 1;
            case (rf_pos[i]) 2'd0: seen0 = 1; 2'd1: seen1 = 1; 2'd2: seen2 = 1; default: seen3 = 1; endcase
        end
        storm_rt = rf_rt[exp_ret] - rf_rt[3100];

        n = 0;  k = 0;
        for (i = 3100; i < exp_ret; i = i + 1) begin
            if (rf_pos[i] == 2'd3) n = n + 1;
            if (rf_pos[i] == 2'd0 || rf_pos[i] == 2'd1) k = k + 1;
        end
        check(n > 0 && k == 0, "T1 lost step goes to position 3 and back only");
        $display("  parked on pos 2: %0d of 2000 frames; link 0 retired at frame %0d (expected %0d)",
                 ok_pos, ret_fr[0], exp_ret);
        $display("  retunes 3100..%0d (lost loop before retirement): %0d", exp_ret, storm_rt);
        $display("  late window %0d..%0d (%0d frames): retunes %0d, blind frames %0d, positions %0d%0d%0d%0d",
                 w0, w1, w1 - w0, rt_w, bl_w, seen0, seen1, seen2, seen3);
        check(ok_pos >= 1800, "T1 parks on the hop-set position while live");
        check(ret_fr[0] == exp_ret, "T1 link retired on the expected sweep tick");
        check(rt_w <= (w1 - w0) / 256 + 2, "T1 late retunes at most the scan rate");
        check(bl_w * 100 <= (w1 - w0) * 6, "T1 late blind fraction under 6 %");
        check(seen0 && seen1 && seen2 && seen3, "T1 scanning visits all 4 positions");
        check(n_links == 8'd0, "T1 n_links 0 after the retirement");
        check(inv_bad == 0, "T1 n_links == valid links, every cycle");

        $display("T2  gate boundary");
        fbase = 32'd0;
        do_reset;

        for (f = 0; f < 100 + 8150 * 4 + 120; f = f + 1) begin
            tick;
            emit(100, 100 + 8150 * 4 + 1, 8150, 1, 16'd1536, 10'd450);
        end
        check(nret == 0, "T2a link answering inside tgate never retired");
        check(dut.l_hits[0] == 8'd5 && n_links == 8'd1, "T2a all 5 bursts on one link");
        check(inv_bad == 0, "T2a n_links == valid links, every cycle");

        do_reset;
        maxnl = 0;
        for (f = 0; f < 100 + 8250 * 4 + 120; f = f + 1) begin
            tick;
            emit(100, 100 + 8250 * 4 + 1, 8250, 1, 16'd1536, 10'd450);
            if (n_links > maxnl) maxnl = n_links;
        end
        $display("  T2b: max n_links %0d, retirements %0d", maxnl, nret);
        check(maxnl == 1, "T2b at most one link alive at any time");
        check(nret == 4, "T2b four links retired before the fifth burst");
        check(inv_bad == 0, "T2b n_links == valid links, every cycle");

        $display("T3  eight 1-hit links fill the table, a real link arrives later");
        fbase = 32'd0;
        do_reset;
        n = 0;  ok_pos = 0;  k = 0;
        for (f = 0; f < 12500; f = f + 1) begin
            tick;

            if (f >= 31 && f <= 101 && ((f - 31) % 10) == 0)
                send(100, f - 11, f - 6, 16'd1024 + 16'd1024 * ((f - 31) / 10), 10'd400);
            emit(9000, 12500, 30, 0, 16'd1024, 10'd400);
            if (f == 8000) n = n_links;
            if (f == 10500) k = cnt_retune;
            if (f >= 10500 && win_pos == 2'd0) ok_pos = ok_pos + 1;
        end
        $display("  T3: n_links at frame 8000 = %0d, pos 0 in last 2000 frames = %0d, retunes there %0d",
                 n, ok_pos, cnt_retune - k);
        check(n == 8, "T3 table full of 1-hit links before the real link");
        check(ok_pos >= 1800, "T3 parks on the real link's position");
        check(cnt_retune - k <= 2, "T3 parked stably");
        check(inv_bad == 0, "T3 n_links == valid links, every cycle");

        $display("T4  wrap invariance (now_samp crosses 2^32)");
        kwrap[0] = 1500; kwrap[1] = 1502; kwrap[2] = 3090; kwrap[3] = 3112;
        kwrap[4] = 3116; kwrap[5] = 3118; kwrap[6] = 3125; kwrap[7] = 3140;
        kwrap[8] = 3190; kwrap[9] = 6000;
        for (k = 0; k < 10; k = k + 1) begin
            run_t1(32'h0200_0000 - kwrap[k], 0);
            ndiff = 0; first_diff = -1;
            for (i = 0; i < TMAX; i = i + 1)
                if (tr_pos[i] !== rf_pos[i] || tr_bl[i] !== rf_bl[i] || tr_rt[i] !== rf_rt[i]) begin
                    ndiff = ndiff + 1;
                    if (first_diff < 0) first_diff = i;
                end
            $display("  wrap at frame %0d: %0d frames differ (first %0d), retunes %0d vs %0d",
                     kwrap[k], ndiff, first_diff, tr_rt[TMAX-1], rf_rt[TMAX-1]);
            check(ndiff == 0, "T4 trace identical to the unshifted run");
        end

        $display("T5  saturated best link goes silent, a new link takes over");
        fbase = 32'd0;
        do_reset;
        ok_pos = 0;  k = 0;
        for (f = 0; f < 21000; f = f + 1) begin
            tick;
            emit(100, 100 + 30 * 260, 30, 2, 16'd1024, 10'd400);
            emit(7930, 21000, 30, 0, 16'd2560, 10'd400);
            if (f == 19000) k = cnt_retune;
            if (f >= 19000 && win_pos == 2'd0) ok_pos = ok_pos + 1;
            if (f == 7920) hits_before = dut.l_hits[0];
        end
        $display("  T5: old link hits %0d, pos 0 in last 2000 frames %0d, retunes there %0d",
                 hits_before, ok_pos, cnt_retune - k);
        check(hits_before == 255, "T5 old link saturated at 255 hits");
        check(ok_pos >= 1800, "T5 parks on the new link's position");
        check(cnt_retune - k <= 2, "T5 parked stably");
        check(inv_bad == 0, "T5 n_links == valid links, every cycle");

        $display("T6  refresh one cycle before the retiring tick");
        fbase = 32'd0;
        do_reset;

        for (f = 0; f < 8360; f = f + 1) begin
            tick;
            emit(100, 161, 30, 3, 16'd1024, 10'd400);
        end
        hits_before = dut.l_hits[0];

        @(posedge clk);
        d_start <= (165 + TG_FR - 50) * M;  d_end <= 8355 * M;
        d_fc <= (100 - 128) * 256;  d_bw <= 16'd1024;  d_pk <= 10'd400;  d_valid <= 1'b1;
        tfr = f;
        @(posedge clk); d_valid <= 1'b0; fr_tick <= 1'b1; fr_num <= f;
        @(posedge clk); fr_tick <= 1'b0;
        #1;
        check(dut.l_v[0] === 1'b1 && dut.l_hits[0] == hits_before + 1,
              "T6 refreshed link survives its sweep tick");
        for (f = 8361; f < 16700; f = f + 1) tick;
        exp_ret = 8355 + TG_FR + 2;
        while ((exp_ret % NL) != 0) exp_ret = exp_ret + 1;
        $display("  T6: retired at frame %0d (expected %0d from the refreshed end)", ret_fr[0], exp_ret);
        check(ret_fr[0] == exp_ret, "T6 retired on time from the new end");
        check(inv_bad == 0, "T6 n_links == valid links, every cycle");

        $display("T7  two ticks on consecutive cycles");
        fbase = 32'd0;
        do_reset;
        for (f = 0; f < 8360; f = f + 1) begin
            tick;
            emit(100, 161, 30, 3, 16'd1024, 10'd400);
            emit(8000, 8500, 30, 1, 16'd2560, 10'd400);
        end
        tfr = 8360;
        @(posedge clk); fr_tick <= 1'b1; fr_num <= 8360;
        @(posedge clk); fr_num <= 8361; tfr = 8361;
        @(posedge clk); fr_tick <= 1'b0;
        #1;
        check(dut.l_v[0] === 1'b0, "T7 stale link 0 retired on its tick");
        check(dut.l_v[1] === 1'b1, "T7 live link 1 kept on the following tick");
        for (f = 8362; f < 8400; f = f + 1) begin
            tick;
            emit(8000, 8500, 30, 1, 16'd2560, 10'd400);
        end
        check(dut.l_v[1] === 1'b1 && inv_bad == 0, "T7 live link 1 still valid, invariant holds");

        $display("T8  descriptor end ahead of now_samp");
        fbase = 32'd0;
        do_reset;
        for (f = 0; f < 8500; f = f + 1) begin
            tick;
            if (f == 200) send(36, 195, 240, 16'd1024, 10'd400);
            if (f == 300) check(nret == 0, "T8 not retired while its end is ahead");
        end
        exp_ret = 240 + TG_FR + 2;
        while ((exp_ret % NL) != 0) exp_ret = exp_ret + 1;
        $display("  T8: retired at frame %0d (expected %0d)", ret_fr[0], exp_ret);
        check(ret_fr[0] == exp_ret, "T8 retired on time from its end");
        check(inv_bad == 0, "T8 n_links == valid links, every cycle");

        $display("T9  short-period link (6 frames < one sweep round) goes silent");
        fbase = 32'd0;
        do_reset;

        for (f = 0; f < 8700; f = f + 1) begin
            tick;
            emit(100, 400, 6, 1, 16'd1024, 10'd400);
        end
        s_last  = 100 + 6 * ((400 - 1 - 100) / 6);
        lste_fr = s_last + 5;
        exp_ret = lste_fr + TG_FR + 2;
        while ((exp_ret % NL) != 0) exp_ret = exp_ret + 1;
        $display("  T9: retired at frame %0d (expected %0d)", ret_fr[0], exp_ret);
        check(ret_fr[0] == exp_ret, "T9 short-period link retired on time");
        check(inv_bad == 0, "T9 n_links == valid links, every cycle");

`ifndef PRE_NOREPARK

        $display("T10 no-repark bit: silent link reappears on another position");
        run_t10(1'b0);
        storm_rt = tr_rt[11000] - tr_rt[3100];
        n = 0;
        for (i = 5000; i < 11000; i = i + 1) if (tr_pos[i] == 2'd0) n = n + 1;
        $display("  bit 0: retunes 3100..11000 %0d, frames on pos 0 in 5000..11000 %0d", storm_rt, n);
        check(storm_rt >= 100 && n == 0, "T10 bit 0: lost loop storms until retirement (default)");
        check(inv_bad == 0, "T10 bit 0: n_links == valid links, every cycle");
        run_t10(1'b1);
        k = -1;
        for (i = 3101; i < TMAX && k < 0; i = i + 1) if (tr_rt[i] != tr_rt[i-1]) k = i;
        storm_rt = tr_rt[11272] - tr_rt[3100];
        n = 0;
        for (i = 5000; i < TMAX; i = i + 1) if (tr_pos[i] == 2'd0) n = n + 1;
        $display("  bit 1: lost acted on at frame %0d, link 0 retired at %0d, retunes 3100..11272 %0d, frames on pos 0 in 5000..%0d %0d",
                 k, ret_fr[0], storm_rt, TMAX, n);
        check(k > 0 && ret_fr[0] >= k && ret_fr[0] <= k + NL + 1,
              "T10 bit 1: lost link retired within one sweep round");
        check(storm_rt <= 8, "T10 bit 1: no storm (<= 8 retunes)");
        check(n * 100 >= (TMAX - 5000) * 99, "T10 bit 1: parks on the new position");
        check(inv_bad == 0, "T10 bit 1: n_links == valid links, every cycle");

        $display("T11 no-repark bit with settle 0");
        cfg_st = 16'd0;
        run_t10(1'b1);
        cfg_st = 16'd8;
        k = -1;
        for (i = 3101; i < TMAX && k < 0; i = i + 1) if (tr_rt[i] != tr_rt[i-1]) k = i;
        n = 0;
        for (i = k + 1; i < k + 150 && i < TMAX; i = i + 1) if (tr_pos[i] == 2'd2) n = n + 1;
        x = 0;
        for (i = TMAX - 5000; i < TMAX; i = i + 1) if (tr_pos[i] == 2'd0) x = x + 1;
        $display("  T11: lost acted on at frame %0d, frames back on position 2 in the next 150 %0d, pos 0 in last 5000 %0d",
                 k, n, x);
        check(k > 0 && n == 0, "T11 dropped link never re-parked on, settle 0");
        check(x * 100 >= 5000 * 99, "T11 parks on the new position");
        check(inv_bad == 0, "T11 n_links == valid links, every cycle");

        $display("T12 lost action on the retiring tick, slot re-used next cycle");
        fbase = 32'd0;
        cfg_nr = 1'b1;
        cfg_hd = 16'hFFFF;
        do_reset;
        k = -1;
        exp_ret = 3075 + TG_FR + 2;
        while ((exp_ret % NL) != 0) exp_ret = exp_ret + 1;
        for (f = 0; f < exp_ret; f = f + 1) begin
            tick;
            emit(100, 3100, 30, 2, 16'd1024, 10'd400);
            if (k < 0 && dut.st == 2'd2) begin
                k = f;
                cfg_hd = exp_ret - k - 1;
            end
        end
        n = cnt_retune;

        @(posedge clk); fr_tick <= 1'b1; fr_num <= exp_ret; tfr = exp_ret;
        @(posedge clk); fr_tick <= 1'b0;
        d_start <= (exp_ret - 6) * M;  d_end <= (exp_ret - 1) * M;
        d_fc <= 8 * 256;  d_bw <= 16'd2560;  d_pk <= 10'd400;  d_valid <= 1'b1;
        @(posedge clk); d_valid <= 1'b0;
        #1;
        $display("  T12: parked at %0d, hold %0d, retune on the retiring tick %0d, link 0 retired at %0d",
                 k, cfg_hd, cnt_retune - n, ret_fr[0]);
        check(k > 0 && cnt_retune - n == 1 && ret_fr[0] == exp_ret,
              "T12 precondition: lost action and retirement on one tick");
        for (f = exp_ret + 1; f < exp_ret + 40; f = f + 1) tick;
        check(dut.l_v[0] === 1'b1 && n_links == 8'd1, "T12 new link in the freed slot survives");
        check(inv_bad == 0, "T12 n_links == valid links, every cycle");
        cfg_nr = 1'b0;
        cfg_hd = 16'd64;
`endif

        $display("T13 policies without descriptors");
        fbase = 32'd0;
        cfg_st = 16'd8;  cfg_hd = 16'd64;  cfg_nr = 1'b0;

        cfg_pol = 2'd0;  cfg_pol_o = 2'd0;  cfg_orc = 2'd2;  cfg_orc_o = 2'd2;  cfg_slc = 2'd0;
        do_reset;
        for (f = 0; f < 3000; f = f + 1) begin
            tick;
            rf_pos[f] = win_pos; rf_bl[f] = blind; rf_rt[f] = cnt_retune;
        end
        nchg = 0; badstep = 0; badrt = 0; badper = 0; lastchg = -1;
        for (i = 1; i < 3000; i = i + 1)
            if (rf_pos[i] != rf_pos[i-1]) begin
                nchg = nchg + 1;
                if (rf_pos[i] != rf_pos[i-1] + 2'd1) badstep = badstep + 1;
                if (rf_rt[i] != nchg) badrt = badrt + 1;
                if (lastchg >= 0 && i - lastchg != 266) badper = badper + 1;
                if (lastchg < 0 && i != 274) badper = badper + 1;
                lastchg = i;
            end
        $display("  T13a scan: %0d position changes, bad steps %0d, bad retune counts %0d, bad periods %0d",
                 nchg, badstep, badrt, badper);
        check(nchg == 11 && badstep == 0 && badrt == 0 && badper == 0,
              "T13a SCAN steps 0-1-2-3-0 every 266 frames, one retune per step");

        cfg_pol = 2'd3;  cfg_pol_o = 2'd3;  cfg_orc = 2'd2;  cfg_orc_o = 2'd0;
        do_reset;
        k = 0;  n = 0;
        for (f = 0; f < 3000; f = f + 1) begin
            if (f == 300) cfg_orc_o = 2'd2;
            if (f == 600) cfg_orc_o = 2'd3;
            if (f == 900) cfg_orc_o = 2'd1;
            tick;
            if (win_pos !== rf_pos[f] || blind !== rf_bl[f] || cnt_retune !== rf_rt[f]) k = k + 1;
            if ((f == 299 && win_pos_o != 2'd0) || (f == 599 && win_pos_o != 2'd2) ||
                (f == 899 && win_pos_o != 2'd3) || (f == 1199 && win_pos_o != 2'd1) ||
                (f == 2999 && win_pos_o != 2'd1)) n = n + 1;
        end
        $display("  T13b policy 3 on the ORACLE_EN=0 node: %0d frames differ from SCAN", k);
        $display("  T13c POL_ORC on the ORACLE_EN=1 node: %0d wrong positions, %0d retunes", n, cnt_retune_o);
        check(k == 0, "T13b policy 3 without the oracle is a plain scan");
        check(n == 0 && cnt_retune_o == 32'd3, "T13c POL_ORC follows cfg_orcpos, one retune per move");

        cfg_pol = 2'd1;  cfg_pol_o = 2'd1;  cfg_orc_o = 2'd3;  cfg_slc = 2'd1;
        do_reset;
        k = 0;  n = 0;
        for (f = 0; f < 600; f = f + 1) begin
            tick;
            if (f >= 100 && (win_pos != 2'd1 || blind)) k = k + 1;
            if (win_pos == 2'd2 || win_pos == 2'd3) n = n + 1;
        end
        $display("  T13d slice 1: %0d frames off the slice after frame 100, %0d on 2/3, retunes %0d",
                 k, n, cnt_retune);
        check(k == 0 && n == 0 && cnt_retune == 32'd1, "T13d SLICE 1 parks on position 1 with one retune");

        cfg_slc = 2'd0;
        do_reset;
        k = 0;
        for (f = 0; f < 600; f = f + 1) begin
            tick;
            if (win_pos != 2'd0) k = k + 1;
        end
        check(k == 0 && cnt_retune == 32'd0, "T13e SLICE 0 never leaves position 0, no retune");
        cfg_pol = 2'd2;  cfg_pol_o = 2'd2;  cfg_orc = 2'd0;  cfg_orc_o = 2'd0;  cfg_slc = 2'd0;

        $display("T16 association gate: both signs of the bw / power difference");

        bwtab[0] = 16'd1024; bwtab[1] = 16'd1324; bwtab[2] = 16'd824;  bwtab[3] = 16'd1224;
        bwtab[4] = 16'd924;  bwtab[5] = 16'd1124; bwtab[6] = 16'd1024; bwtab[7] = 16'd1300;
        bwtab[8] = 16'd800;  bwtab[9] = 16'd1024;
        pktab[0] = 10'd400; pktab[1] = 10'd410; pktab[2] = 10'd399; pktab[3] = 10'd409;
        pktab[4] = 10'd398; pktab[5] = 10'd405; pktab[6] = 10'd395; pktab[7] = 10'd404;
        pktab[8] = 10'd393; pktab[9] = 10'd400;
        do_reset;
        for (f = 0; f < 420; f = f + 1) begin
            tick;
            s2 = f - 11;
            if (s2 >= 100 && s2 < 400 && ((s2 - 100) % 30) == 0) begin
                kk2 = (s2 - 100) / 30;
                send(68 + 4 * (kk2 % 4), s2, s2 + 5, bwtab[kk2], pktab[kk2]);
            end
        end
        $display("  T16: after 10 bursts n_links %0d, link 0 hits %0d", n_links, dut.l_hits[0]);
        check(n_links == 8'd1 && dut.l_hits[0] == 8'd10, "T16 ten bursts inside the gates join one link");
        send(72, 420, 425, 16'd2624, 10'd400);
        tick;
        check(n_links == 8'd2, "T16 a burst outside the bandwidth gate opens a new link");
        send(76, 430, 435, 16'd1024, 10'd440);
        tick;
        check(n_links == 8'd3 && inv_bad == 0, "T16 a burst outside the power gate opens a new link");

        $display("T17 drift hysteresis: move only when the challenger leads by more than 1");

        do_reset;
        for (f = 0; f < 1100; f = f + 1) begin
            tick;
            s2 = f - 11;
            if (s2 >= 100 && s2 < 1000 && ((s2 - 100) % 30) == 0) begin
                kk2 = (s2 - 100) / 30;
                send(((kk2 < 10) ? 64 : 32) + 4 + 4 * (kk2 % 4), s2, s2 + 5, 16'd1024, 10'd400);
            end
            tr_pos[f] = win_pos; tr_rt[f] = cnt_retune;
            c1tr[f] = dut.l_pos[1];  c2tr[f] = dut.l_pos[2];
        end
        kp = -1;
        for (i = 0; i < 1100 && kp < 0; i = i + 1) if (tr_pos[i] == 2'd2 && c2tr[i] >= 8'd3) kp = i;
        fd = -1;
        if (kp >= 0) begin
            rt0 = tr_rt[kp];
            for (i = kp + 1; i < 1100 && fd < 0; i = i + 1) if (tr_rt[i] != rt0) fd = i;
        end
        k = 0;
        if (fd > kp) for (i = kp; i < fd; i = i + 1) if (tr_pos[i] != 2'd2) k = k + 1;
        $display("  T17: parked on 2 at frame %0d, first retune after it at %0d with hits pos1 %0d pos2 %0d, pos at 980 %0d",
                 kp, fd, (fd >= 0) ? c1tr[fd] : -1, (fd >= 0) ? c2tr[fd] : -1, tr_pos[980]);
        check(kp >= 0 && fd > kp && c2tr[fd] == 8'd10 && c1tr[fd] == 8'd12 && k == 0,
              "T17 the park moves on the first lead of 2 (margin 1), not before");
        check(tr_pos[980] == 2'd1, "T17 re-parked on the new position");

        $display("T18 sparse ticks (6 idle cycles): a stale link retires on a tick edge");
        do_reset;
        k = ret_offtick;
        for (f = 0; f < 8400; f = f + 1) begin
            tick_sparse(6);
            emit(100, 161, 30, 3, 16'd1024, 10'd400);
        end
        $display("  T18: retirements %0d, link 0 retired at frame %0d (expected 8360), off-tick %0d",
                 nret, ret_fr[0], ret_offtick - k);
        check(nret == 1 && ret_fr[0] == 8360, "T18 retired on time with sparse ticks");
        check(ret_offtick == k, "T18 retirement happens only on a tick edge");

        $display("Run-wide monitors");
        $display("  T14 window bounds: %0d cycles checked, %0d bad", win_n, win_bad);
        $display("  T15 reset values: %0d resets checked, %0d bad", rst_n, rst_bad);
        $display("  lockstep ORACLE_EN 0 vs 1 (policies 0-2): %0d cycles compared, %0d bad", lk_n, lk_bad);
        $display("  retirements on an edge without a tick: %0d", ret_offtick);
        check(win_n > 100000 && win_bad == 0, "T14 win_lo = pos*32 and win_hi = win_lo+31 every cycle");
        check(rst_n >= 20 && rst_bad == 0, "T15 reset values win_lo 0, win_hi 127, blind 1");
        check(lk_n > 100000 && lk_bad == 0, "lockstep: ORACLE_EN = 1 node equals the ORACLE_EN = 0 node");
        check(ret_offtick == 0, "no retirement without a tick, whole run");

        $display("---------------------------------------------");
        if (nbad == 0) $display("HOPTRACK_STALE_PASS");
        else begin $display("bad checks: %0d", nbad); $display("HOPTRACK_STALE_FAIL"); end
        $display("---------------------------------------------");
        $finish;
    end

    initial begin
        repeat (4000000) @(posedge clk);
        $display("watchdog expired"); $display("HOPTRACK_STALE_FAIL");
        $finish;
    end

endmodule
