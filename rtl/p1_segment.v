// p1_segment.v -- burst segmenter that merges active channels into bursts and emits (start, end, fc, bw) descriptors.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_segment #(
    parameter integer M   = 128,
    parameter integer MW  = 7,
    parameter integer LW  = 10,
    parameter integer NB  = 16,
    parameter integer NBW = 4
)(
    input  wire            clk,
    input  wire            rstn,
    input  wire            srst,

    input  wire [LW-1:0]   i_pw,
    input  wire [MW-1:0]   i_ch,
    input  wire            i_act,
    input  wire            i_valid,
    input  wire            i_sof,
    input  wire            i_eof,
    input  wire [31:0]     i_frame,

    input  wire [3:0]      cfg_gap,
    input  wire [7:0]      cfg_hang,
    input  wire [7:0]      cfg_minfr,
    input  wire [15:0]     cfg_maxdur,
    input  wire [15:0]     cfg_bwcorr,
    input  wire [15:0]     cfg_latadj,

    output reg  [31:0]     d_start,
    output reg  [31:0]     d_end,
    output reg  signed [15:0] d_fc,
    output reg  [15:0]     d_bw,
    output reg  [LW-1:0]   d_pk,
    output reg  [NBW-1:0]  d_id,
    output reg             d_valid,

    output reg  [31:0]     cnt_desc,
    output reg             err_ovf
);
    integer ii;

    reg             in_run;
    reg  [MW-1:0]   run_lo;
    reg  [LW-1:0]   run_pk;

    reg             r_valid;
    reg  [MW-1:0]   r_lo, r_hi;
    reg  [LW-1:0]   r_pk;
    reg  [31:0]     r_frame;

    wire close_now = i_valid & in_run & (~i_act | i_eof);

    always @(posedge clk) begin
        if (!rstn || srst) begin
            in_run <= 1'b0;  r_valid <= 1'b0;
        end else begin
            r_valid <= 1'b0;
            if (i_valid) begin
                if (i_act && !in_run) begin
                    in_run <= 1'b1;
                    run_lo <= i_ch;
                    run_pk <= i_pw;
                end else if (i_act && in_run) begin
                    if (i_pw > run_pk) run_pk <= i_pw;
                end

                if (close_now) begin
                    r_valid <= 1'b1;
                    r_lo    <= run_lo;
                    r_hi    <= i_act ? i_ch : (i_ch - 1'b1);
                    r_pk    <= (i_act && (i_pw > run_pk)) ? i_pw : run_pk;
                    r_frame <= i_frame;
                    in_run  <= 1'b0;
                end
            end
        end
    end

    reg              b_v     [0:NB-1];
    reg  [MW-1:0]    b_lo    [0:NB-1];
    reg  [MW-1:0]    b_hi    [0:NB-1];
    reg  [LW-1:0]    b_pk    [0:NB-1];
    reg  [31:0]      b_fst   [0:NB-1];
    reg  [31:0]      b_lst   [0:NB-1];
    reg  [15:0]      b_nfr   [0:NB-1];

    reg  [NB-1:0]    hit;
    reg  [NB-1:0]    freev;
    reg  [NBW-1:0]   hit_idx, free_idx;
    reg              hit_any, free_any;

    wire [MW+4:0] rlo_x = {5'b0, r_lo};
    wire [MW+4:0] rhi_x = {5'b0, r_hi};
    wire [MW+4:0] gap_x = {{(MW+1){1'b0}}, cfg_gap};

    always @(*) begin
        hit      = {NB{1'b0}};
        freev    = {NB{1'b0}};
        for (ii = 0; ii < NB; ii = ii + 1) begin
            if (b_v[ii]) begin
                if ((rlo_x <= ({5'b0, b_hi[ii]} + gap_x)) &&
                    ((rhi_x + gap_x) >= {5'b0, b_lo[ii]}))
                    hit[ii] = 1'b1;
            end else begin
                freev[ii] = 1'b1;
            end
        end
    end

    always @(*) begin
        hit_idx  = {NBW{1'b0}};   hit_any  = 1'b0;
        free_idx = {NBW{1'b0}};   free_any = 1'b0;
        for (ii = NB-1; ii >= 0; ii = ii - 1) begin
            if (hit[ii])   begin hit_idx  = ii[NBW-1:0]; hit_any  = 1'b1; end
            if (freev[ii]) begin free_idx = ii[NBW-1:0]; free_any = 1'b1; end
        end
    end

    reg  [NBW-1:0] age_idx;
    reg            age_en;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            age_idx <= {NBW{1'b0}};  age_en <= 1'b0;
        end else begin
            age_en <= 1'b0;
            if (i_valid && i_sof) begin
                age_idx <= {NBW{1'b0}};
                age_en  <= 1'b1;
            end else if (age_en && (age_idx != (NB-1))) begin
                age_idx <= age_idx + 1'b1;
                age_en  <= 1'b1;
            end
        end
    end

    wire [31:0] age_gap = i_frame - b_lst[age_idx];
    wire        age_stale = b_v[age_idx] &&
                            (age_gap > {24'd0, cfg_hang});
    wire        age_long  = b_v[age_idx] && (b_nfr[age_idx] >= cfg_maxdur);
    wire        age_close = age_en && (age_stale || age_long);
    wire        age_keep  = age_close &&
                            (b_nfr[age_idx] >= {8'd0, cfg_minfr});

    wire        hit_ok    = hit_any && !(age_close && (hit_idx == age_idx));

    wire [MW:0]   sum_ch  = {1'b0, b_lo[age_idx]} + {1'b0, b_hi[age_idx]};
    wire [15:0]   fc_raw  = {sum_ch, 7'b0};
    wire signed [16:0] fc_sgn = (fc_raw >= 16'd16384) ?
                                ($signed({1'b0, fc_raw}) - 17'sd32768) :
                                 $signed({1'b0, fc_raw});
    wire [MW:0]   span    = ({1'b0, b_hi[age_idx]} - {1'b0, b_lo[age_idx]})
                            + 8'd1;
    wire [15:0]   bw_raw  = {span[7:0], 8'b0};
    wire [15:0]   bw_cal  = (bw_raw > cfg_bwcorr) ? (bw_raw - cfg_bwcorr)
                                                  : 16'd0;
    wire [31:0]   st_raw  = b_fst[age_idx] * M;
    wire [31:0]   en_raw  = (b_lst[age_idx] + 32'd1) * M;
    wire [31:0]   lat_x   = {16'd0, cfg_latadj};

    always @(posedge clk) begin
        if (!rstn || srst) begin
            d_valid  <= 1'b0;
            cnt_desc <= 32'd0;
            err_ovf  <= 1'b0;
        end else begin
            d_valid <= 1'b0;
            if (age_keep) begin
                d_valid <= 1'b1;
                d_start <= (st_raw > lat_x) ? (st_raw - lat_x) : 32'd0;
                d_end   <= (en_raw > lat_x) ? (en_raw - lat_x) : 32'd0;
                d_fc    <= fc_sgn[15:0];
                d_bw    <= bw_cal;
                d_pk    <= b_pk[age_idx];
                d_id    <= age_idx;
                cnt_desc<= cnt_desc + 32'd1;
            end
            if (r_valid && !hit_ok && !free_any) err_ovf <= 1'b1;
        end
    end

    always @(posedge clk) begin
        if (!rstn || srst) begin
            for (ii = 0; ii < NB; ii = ii + 1) b_v[ii] <= 1'b0;
        end else begin
            if (age_close) begin
                b_v[age_idx] <= 1'b0;
            end
            if (r_valid) begin
                if (hit_ok) begin
                    if (r_lo < b_lo[hit_idx]) b_lo[hit_idx] <= r_lo;
                    if (r_hi > b_hi[hit_idx]) b_hi[hit_idx] <= r_hi;
                    if (r_pk > b_pk[hit_idx]) b_pk[hit_idx] <= r_pk;
                    if (b_lst[hit_idx] != r_frame) begin
                        b_lst[hit_idx] <= r_frame;
                        b_nfr[hit_idx] <= b_nfr[hit_idx] + 16'd1;
                    end
                end else if (free_any) begin
                    b_v  [free_idx] <= 1'b1;
                    b_lo [free_idx] <= r_lo;
                    b_hi [free_idx] <= r_hi;
                    b_pk [free_idx] <= r_pk;
                    b_fst[free_idx] <= r_frame;
                    b_lst[free_idx] <= r_frame;
                    b_nfr[free_idx] <= 16'd1;
                end
            end
        end
    end

    initial begin
        for (ii = 0; ii < NB; ii = ii + 1) begin
            b_v[ii]=0; b_lo[ii]=0; b_hi[ii]=0; b_pk[ii]=0;
            b_fst[ii]=0; b_lst[ii]=0; b_nfr[ii]=0;
        end
        in_run=0; r_valid=0; d_valid=0; cnt_desc=0; err_ovf=0;
        run_lo=0; run_pk=0; r_lo=0; r_hi=0; r_pk=0; r_frame=0;
        d_start=0; d_end=0; d_fc=0; d_bw=0; d_pk=0; d_id=0;
    end

endmodule
