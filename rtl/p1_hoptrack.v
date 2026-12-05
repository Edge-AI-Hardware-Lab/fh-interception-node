// p1_hoptrack.v -- hop tracker with link table and the scan, parked and detection-directed window policies.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_hoptrack #(
    parameter integer M    = 128,
    parameter integer MW   = 7,
    parameter integer LW   = 10,
    parameter integer NL   = 8,
    parameter integer NLW  = 3,
    parameter integer NPOS = 4,
    parameter integer NPW  = 2,
    parameter integer ORACLE_EN = 0
)(
    input  wire               clk,
    input  wire               rstn,
    input  wire               srst,

    input  wire               fr_tick,
    input  wire [31:0]        fr_num,

    input  wire [31:0]        d_start,
    input  wire [31:0]        d_end,
    input  wire signed [15:0] d_fc,
    input  wire [15:0]        d_bw,
    input  wire [LW-1:0]      d_pk,
    input  wire               d_valid,

    input  wire [1:0]         cfg_policy,
    input  wire [2:0]         cfg_winlg,
    input  wire [NPW-1:0]     cfg_slice,
    input  wire [NPW-1:0]     cfg_orcpos,
    input  wire [15:0]        cfg_dwell,
    input  wire [15:0]        cfg_settle,
    input  wire [15:0]        cfg_bwgate,
    input  wire [7:0]         cfg_pwgate,
    input  wire [31:0]        cfg_tgate,
    input  wire [7:0]         cfg_acq,
    input  wire [7:0]         cfg_miss,
    input  wire [15:0]        cfg_hold,
    input  wire [7:0]         cfg_margin,
    input  wire               cfg_norepark,

    output reg  [MW-1:0]      win_lo,
    output reg  [MW-1:0]      win_hi,
    output reg                blind,
    output reg  [NPW-1:0]     win_pos,

    output reg  [31:0]        cnt_retune,
    output reg  [31:0]        cnt_blind_fr,
    output reg  [7:0]         n_links
);
    integer ii, jj;

    localparam [1:0] POL_SCAN = 2'd0, POL_SLICE = 2'd1, POL_DIR = 2'd2,
                     POL_ORC = 2'd3;
    localparam [1:0] ST_SETTLE = 2'd0, ST_DWELL = 2'd1, ST_PARK = 2'd2;

    wire orc_sel = (ORACLE_EN != 0) && (cfg_policy == POL_ORC);
    wire is_park = (cfg_policy == POL_SLICE) || orc_sel;
    wire [NPW-1:0] park_pos = orc_sel ? cfg_orcpos : cfg_slice;

    reg              l_v    [0:NL-1];
    reg  [15:0]      l_bw   [0:NL-1];
    reg  [LW-1:0]    l_pk   [0:NL-1];
    reg  [31:0]      l_lstt [0:NL-1];
    reg  [31:0]      l_lste [0:NL-1];
    reg  [31:0]      l_per  [0:NL-1];
    reg  [7:0]       l_hits [0:NL-1];
    reg  [7:0]       l_miss [0:NL-1];
    reg  [7:0]       l_pos  [0:NL*NPOS-1];
    reg  [NL-1:0]    l_drop;

    reg              drop_req;
    reg  [NLW-1:0]   drop_idx;

    wire [MW-1:0]  d_ch  = d_fc[14:8];
    wire [NPW-1:0] d_pos = d_ch >> (MW - cfg_winlg);

    reg  [NL-1:0]  amatch;
    reg  [NL-1:0]  afree;
    reg  [NLW-1:0] a_idx, f_idx;
    reg            a_any, f_any;

    always @(*) begin
        amatch = {NL{1'b0}};
        afree  = {NL{1'b0}};
        for (ii = 0; ii < NL; ii = ii + 1) begin
            if (l_v[ii]) begin
                if ((((d_bw > l_bw[ii]) ? (d_bw - l_bw[ii])
                                        : (l_bw[ii] - d_bw)) <= cfg_bwgate) &&
                    (((d_pk > l_pk[ii]) ? (d_pk - l_pk[ii])
                                        : (l_pk[ii] - d_pk))
                        <= {{(LW-8){1'b0}}, cfg_pwgate}) &&
                    ((d_start - l_lste[ii]) <= cfg_tgate))
                    amatch[ii] = 1'b1;
            end else begin
                afree[ii] = 1'b1;
            end
        end
    end

    always @(*) begin
        a_idx = {NLW{1'b0}};  a_any = 1'b0;
        f_idx = {NLW{1'b0}};  f_any = 1'b0;
        for (ii = NL-1; ii >= 0; ii = ii - 1) begin
            if (amatch[ii]) begin a_idx = ii[NLW-1:0]; a_any = 1'b1; end
            if (afree[ii])  begin f_idx = ii[NLW-1:0]; f_any = 1'b1; end
        end
    end

    wire [NLW+NPW-1:0] a_hist = {a_idx, d_pos};
    wire [NLW+NPW-1:0] f_hist = {f_idx, d_pos};

    wire [31:0] new_per = d_start - l_lstt[a_idx];

    wire [31:0] per_upd = (l_per[a_idx] - (l_per[a_idx] >> 2)) + (new_per >> 2);
    wire [15:0] bw_upd  = (l_bw[a_idx] - (l_bw[a_idx] >> 2)) + (d_bw >> 2);

    reg [NLW-1:0] sw_idx;
    reg [31:0]    now_samp;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            sw_idx   <= {NLW{1'b0}};
            now_samp <= 32'd0;
        end else if (fr_tick) begin
            sw_idx   <= sw_idx + 1'b1;
            now_samp <= fr_num * M;
        end
    end

    wire [31:0] due = l_lstt[sw_idx] + l_per[sw_idx] + (l_per[sw_idx] >> 1);

    wire [31:0] due_late = now_samp - due;
    wire        overdue = l_v[sw_idx] && (l_hits[sw_idx] >= 8'd2) &&
                          !due_late[31] && (due_late != 32'd0);

    wire [31:0] lste_age = now_samp - l_lste[sw_idx];
    reg         stale_q;
    always @(posedge clk) begin
        if (!rstn || srst)
            stale_q <= 1'b0;
        else
            stale_q <= l_v[sw_idx] &&
                       ((!lste_age[31] && (lste_age > cfg_tgate)) || l_drop[sw_idx]) &&
                       !d_valid && !fr_tick;
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            for (ii = 0; ii < NL; ii = ii + 1) begin
                l_v[ii] <= 1'b0;
                for (jj = 0; jj < NPOS; jj = jj + 1)
                    l_pos[ii*NPOS + jj] <= 8'd0;
            end
            n_links <= 8'd0;
            l_drop  <= {NL{1'b0}};
        end else begin

            if (drop_req && l_v[drop_idx]) l_drop[drop_idx] <= 1'b1;
            if (d_valid) begin
                if (a_any) begin
                    l_bw  [a_idx] <= bw_upd;
                    l_pk  [a_idx] <= d_pk;
                    l_per [a_idx] <= (l_hits[a_idx] == 8'd1) ? new_per : per_upd;
                    l_lstt[a_idx] <= d_start;
                    l_lste[a_idx] <= d_end;
                    l_miss[a_idx] <= 8'd0;
                    if (l_hits[a_idx] != 8'hFF) l_hits[a_idx] <= l_hits[a_idx] + 8'd1;
                    if (l_pos[a_hist] != 8'hFF)
                        l_pos[a_hist] <= l_pos[a_hist] + 8'd1;
                end else if (f_any) begin
                    l_v   [f_idx] <= 1'b1;
                    l_bw  [f_idx] <= d_bw;
                    l_pk  [f_idx] <= d_pk;
                    l_lstt[f_idx] <= d_start;
                    l_lste[f_idx] <= d_end;
                    l_per [f_idx] <= 32'd0;
                    l_hits[f_idx] <= 8'd1;
                    l_miss[f_idx] <= 8'd0;
                    l_drop[f_idx] <= 1'b0;
                    for (jj = 0; jj < NPOS; jj = jj + 1)
                        l_pos[f_idx*NPOS + jj] <= 8'd0;
                    l_pos[f_hist] <= 8'd1;
                    if (n_links != 8'hFF) n_links <= n_links + 8'd1;
                end
            end else if (fr_tick && stale_q) begin

                l_v[sw_idx] <= 1'b0;
                if (n_links != 8'd0) n_links <= n_links - 8'd1;
            end else if (fr_tick && overdue) begin

                l_lstt[sw_idx] <= l_lstt[sw_idx] + l_per[sw_idx];
                if (l_miss[sw_idx] != 8'hFF)
                    l_miss[sw_idx] <= l_miss[sw_idx] + 8'd1;
            end
        end
    end

    reg  [NLW-1:0] best_l;
    reg            best_v;
    reg  [7:0]     best_h;
    always @(*) begin
        best_l = {NLW{1'b0}};  best_v = 1'b0;  best_h = 8'd0;
        for (ii = 0; ii < NL; ii = ii + 1) begin
            if (l_v[ii] && !l_drop[ii] && (l_hits[ii] >= cfg_acq) &&
                (l_hits[ii] > best_h)) begin
                best_h = l_hits[ii];
                best_l = ii[NLW-1:0];
                best_v = 1'b1;
            end
        end
    end

    reg  [NPW-1:0] best_p;
    reg  [7:0]     best_pc;
    reg  [7:0]     cur_pc;
    always @(*) begin
        best_p  = {NPW{1'b0}};  best_pc = 8'd0;
        cur_pc  = l_pos[{best_l, win_pos}];
        for (ii = 0; ii < NPOS; ii = ii + 1) begin
            if (l_pos[best_l*NPOS + ii] > best_pc) begin
                best_pc = l_pos[best_l*NPOS + ii];
                best_p  = ii[NPW-1:0];
            end
        end
    end

    wire lost = best_v && (l_miss[best_l] >= cfg_miss);
    wire drift = best_v && (best_p != win_pos) &&
                 ({8'd0, best_pc} > ({8'd0, cur_pc} + {8'd0, cfg_margin}));

    reg [1:0]  st;
    reg [15:0] tmr;
    reg [NPW-1:0] nxt_pos;

    wire [MW:0] win_w = (M >> cfg_winlg);

    always @(posedge clk) begin
        if (!rstn || srst) begin
            st       <= ST_SETTLE;
            tmr      <= 16'd0;
            win_pos  <= {NPW{1'b0}};
            nxt_pos  <= {NPW{1'b0}};
            blind    <= 1'b1;
            cnt_retune   <= 32'd0;
            cnt_blind_fr <= 32'd0;
            drop_req     <= 1'b0;
            drop_idx     <= {NLW{1'b0}};
        end else if (fr_tick) begin
            drop_req <= 1'b0;
            if (blind) cnt_blind_fr <= cnt_blind_fr + 32'd1;
            case (st)

            ST_SETTLE: begin
                blind <= 1'b1;
                if (tmr >= cfg_settle) begin
                    blind   <= 1'b0;
                    win_pos <= nxt_pos;
                    tmr     <= 16'd0;
                    st      <= is_park ? ST_PARK : ST_DWELL;
                end else begin
                    tmr <= tmr + 16'd1;
                end
            end

            ST_DWELL: begin
                if ((cfg_policy == POL_DIR) && best_v) begin

                    tmr <= 16'd0;
                    if (best_p != win_pos) begin
                        nxt_pos    <= best_p;
                        st         <= ST_SETTLE;
                        cnt_retune <= cnt_retune + 32'd1;
                    end else begin
                        st <= ST_PARK;
                    end
                end else if (tmr >= cfg_dwell) begin
                    nxt_pos    <= (win_pos == (NPOS-1)) ? {NPW{1'b0}}
                                                        : (win_pos + 1'b1);
                    tmr        <= 16'd0;
                    st         <= ST_SETTLE;
                    cnt_retune <= cnt_retune + 32'd1;
                end else begin
                    tmr <= tmr + 16'd1;
                end
            end

            ST_PARK: begin
                if (is_park) begin
                    if (win_pos != park_pos) begin
                        nxt_pos    <= park_pos;
                        st         <= ST_SETTLE;
                        tmr        <= 16'd0;
                        cnt_retune <= cnt_retune + 32'd1;
                    end
                end else if (cfg_policy == POL_SCAN) begin
                    st  <= ST_DWELL;
                    tmr <= 16'd0;
                end else begin

                    if (tmr < cfg_hold) begin
                        tmr <= tmr + 16'd1;
                    end else if (lost) begin

                        nxt_pos    <= (win_pos == (NPOS-1)) ? {NPW{1'b0}}
                                                            : (win_pos + 1'b1);
                        tmr        <= 16'd0;
                        st         <= ST_SETTLE;
                        cnt_retune <= cnt_retune + 32'd1;
                        drop_req   <= cfg_norepark;
                        drop_idx   <= best_l;
                    end else if (drift) begin
                        nxt_pos    <= best_p;
                        tmr        <= 16'd0;
                        st         <= ST_SETTLE;
                        cnt_retune <= cnt_retune + 32'd1;
                    end else if (!best_v) begin
                        st  <= ST_DWELL;
                        tmr <= 16'd0;
                    end
                end
            end
            default: st <= ST_SETTLE;
            endcase
        end else begin
            drop_req <= 1'b0;
        end
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            win_lo <= {MW{1'b0}};
            win_hi <= {MW{1'b1}};
        end else begin
            win_lo <= {{(MW-NPW){1'b0}}, win_pos} << (MW - cfg_winlg);
            win_hi <= ({{(MW-NPW+1){1'b0}}, win_pos} << (MW - cfg_winlg))
                      + (win_w - 1'b1);
        end
    end

    initial begin
        for (ii = 0; ii < NL; ii = ii + 1) begin
            l_v[ii]=0; l_bw[ii]=0; l_pk[ii]=0; l_lstt[ii]=0; l_lste[ii]=0;
            l_per[ii]=0; l_hits[ii]=0; l_miss[ii]=0;
            for (jj = 0; jj < NPOS; jj = jj + 1) l_pos[ii*NPOS + jj] = 0;
        end
        l_drop = 0;
    end

endmodule
