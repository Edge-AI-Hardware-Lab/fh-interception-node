// p1_pfb_fir.v -- polyphase branch filters of the 128-channel bank, 8 taps per branch, folded 2 to 1.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_pfb_fir #(
    parameter integer M      = 128,
    parameter integer MW     = 7,
    parameter integer K      = 8,
    parameter integer LANES  = 4,
    parameter integer DW     = 16,
    parameter integer CW     = 18,
    parameter integer CFRAC  = 16,
    parameter integer OW     = 18,
    parameter integer ACCW   = 48
)(
    input  wire                     clk,
    input  wire                     rstn,
    input  wire                     srst,

    input  wire signed [DW-1:0]     s_i,
    input  wire signed [DW-1:0]     s_q,
    input  wire                     s_valid,
    output wire                     s_ready,

    output reg  signed [OW-1:0]     m_i,
    output reg  signed [OW-1:0]     m_q,
    output reg                      m_valid,
    output reg                      m_last,
    output reg  [MW-1:0]            m_br
);

    localparam integer PW = DW + CW;

    integer ii;

    reg signed [CW-1:0] coef0 [0:M-1];
    reg signed [CW-1:0] coef1 [0:M-1];
    reg signed [CW-1:0] coef2 [0:M-1];
    reg signed [CW-1:0] coef3 [0:M-1];
    reg signed [CW-1:0] coef4 [0:M-1];
    reg signed [CW-1:0] coef5 [0:M-1];
    reg signed [CW-1:0] coef6 [0:M-1];
    reg signed [CW-1:0] coef7 [0:M-1];

    initial begin
        `include "pfb_coef.vh"
    end

    reg                  ph;
    reg  [MW-1:0]        r;
    reg  signed [DW-1:0] x_i, x_q;
    reg  [MW-1:0]        r_d;
    reg                  rd_v;

    wire accept = s_valid & s_ready;
    assign s_ready = (ph == 1'b0) & ~srst;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            ph <= 1'b0;  r <= {MW{1'b0}};  r_d <= {MW{1'b0}};
            x_i <= {DW{1'b0}};  x_q <= {DW{1'b0}};  rd_v <= 1'b0;
        end else begin
            rd_v <= 1'b0;
            if (accept) begin
                x_i  <= s_i;   x_q <= s_q;
                r_d  <= r;     r   <= r + 1'b1;
                ph   <= 1'b1;  rd_v<= 1'b1;
            end else if (ph) begin
                ph   <= 1'b0;
            end
        end
    end

    reg [2*DW-1:0] dl0 [0:M-1];
    reg [2*DW-1:0] dl1 [0:M-1];
    reg [2*DW-1:0] dl2 [0:M-1];
    reg [2*DW-1:0] dl3 [0:M-1];
    reg [2*DW-1:0] dl4 [0:M-1];
    reg [2*DW-1:0] dl5 [0:M-1];
    reg [2*DW-1:0] dl6 [0:M-1];

    reg [2*DW-1:0] q0, q1, q2, q3, q4, q5, q6;

    always @(posedge clk) begin
        if (accept) begin
            q0 <= dl0[r];  q1 <= dl1[r];  q2 <= dl2[r];  q3 <= dl3[r];
            q4 <= dl4[r];  q5 <= dl5[r];  q6 <= dl6[r];
        end
        if (rd_v) begin
            dl0[r_d] <= {x_q, x_i};
            dl1[r_d] <= q0;   dl2[r_d] <= q1;   dl3[r_d] <= q2;
            dl4[r_d] <= q3;   dl5[r_d] <= q4;   dl6[r_d] <= q5;
        end
    end

    reg signed [DW-1:0] tpi [0:K-1];
    reg signed [DW-1:0] tpq [0:K-1];
    reg signed [CW-1:0] tpc [0:K-1];
    reg                 tap_v;
    reg  [MW-1:0]       tap_br;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            tap_v <= 1'b0;
        end else begin
            tap_v <= rd_v;
            if (rd_v) begin
                tap_br <= r_d;
                tpi[0] <= x_i;                tpq[0] <= x_q;
                tpi[1] <= q0[DW-1:0];         tpq[1] <= q0[2*DW-1:DW];
                tpi[2] <= q1[DW-1:0];         tpq[2] <= q1[2*DW-1:DW];
                tpi[3] <= q2[DW-1:0];         tpq[3] <= q2[2*DW-1:DW];
                tpi[4] <= q3[DW-1:0];         tpq[4] <= q3[2*DW-1:DW];
                tpi[5] <= q4[DW-1:0];         tpq[5] <= q4[2*DW-1:DW];
                tpi[6] <= q5[DW-1:0];         tpq[6] <= q5[2*DW-1:DW];
                tpi[7] <= q6[DW-1:0];         tpq[7] <= q6[2*DW-1:DW];
                tpc[0] <= coef0[r_d];         tpc[1] <= coef1[r_d];
                tpc[2] <= coef2[r_d];         tpc[3] <= coef3[r_d];
                tpc[4] <= coef4[r_d];         tpc[5] <= coef5[r_d];
                tpc[6] <= coef6[r_d];         tpc[7] <= coef7[r_d];
            end
        end
    end

    reg  mac_ph1;
    always @(posedge clk) begin
        if (!rstn || srst) mac_ph1 <= 1'b0;
        else               mac_ph1 <= tap_v;
    end

    wire       mac_v  = tap_v | mac_ph1;
    wire       mac_ph = mac_ph1;
    wire [2:0] sel0 = mac_ph ? 3'd4 : 3'd0;
    wire [2:0] sel1 = mac_ph ? 3'd5 : 3'd1;
    wire [2:0] sel2 = mac_ph ? 3'd6 : 3'd2;
    wire [2:0] sel3 = mac_ph ? 3'd7 : 3'd3;

    (* use_dsp = "yes" *) wire signed [PW-1:0] pi0 = tpi[sel0] * tpc[sel0];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pi1 = tpi[sel1] * tpc[sel1];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pi2 = tpi[sel2] * tpc[sel2];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pi3 = tpi[sel3] * tpc[sel3];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pq0 = tpq[sel0] * tpc[sel0];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pq1 = tpq[sel1] * tpc[sel1];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pq2 = tpq[sel2] * tpc[sel2];
    (* use_dsp = "yes" *) wire signed [PW-1:0] pq3 = tpq[sel3] * tpc[sel3];

    reg signed [PW+1:0] sri, srq;
    reg                 sr_v, sr_ph;
    reg  [MW-1:0]       sr_br;

    always @(posedge clk) begin
        if (!rstn || srst) begin
            sr_v <= 1'b0;  sri <= {(PW+2){1'b0}};  srq <= {(PW+2){1'b0}};
        end else begin
            sr_v  <= mac_v;
            sr_ph <= mac_ph;
            sr_br <= tap_br;
            sri   <= pi0 + pi1 + pi2 + pi3;
            srq   <= pq0 + pq1 + pq2 + pq3;
        end
    end

    reg signed [ACCW-1:0] acc_i, acc_q;
    reg                   acc_done;
    reg  [MW-1:0]         acc_br;

    wire signed [ACCW-1:0] ext_i = {{(ACCW-PW-2){sri[PW+1]}}, sri};
    wire signed [ACCW-1:0] ext_q = {{(ACCW-PW-2){srq[PW+1]}}, srq};

    always @(posedge clk) begin
        if (!rstn || srst) begin
            acc_i <= {ACCW{1'b0}};  acc_q <= {ACCW{1'b0}};  acc_done <= 1'b0;
        end else begin
            acc_done <= 1'b0;
            if (sr_v) begin
                acc_br <= sr_br;
                if (sr_ph == 1'b0) begin
                    acc_i <= ext_i;
                    acc_q <= ext_q;
                end else begin
                    acc_i    <= acc_i + ext_i;
                    acc_q    <= acc_q + ext_q;
                    acc_done <= 1'b1;
                end
            end
        end
    end

    wire signed [ACCW-1:0] RNDC  = {{(ACCW-CFRAC){1'b0}}, 1'b1, {(CFRAC-1){1'b0}}};
    wire signed [ACCW-1:0] shf_i = (acc_i + RNDC) >>> CFRAC;
    wire signed [ACCW-1:0] shf_q = (acc_q + RNDC) >>> CFRAC;
    wire signed [ACCW-1:0] SATP  = {{(ACCW-OW){1'b0}}, 1'b0, {(OW-1){1'b1}}};
    wire signed [ACCW-1:0] SATN  = {{(ACCW-OW){1'b1}}, 1'b1, {(OW-1){1'b0}}};

    always @(posedge clk) begin
        if (!rstn || srst) begin
            m_valid <= 1'b0;  m_last <= 1'b0;
            m_i <= {OW{1'b0}};  m_q <= {OW{1'b0}};  m_br <= {MW{1'b0}};
        end else begin
            m_valid <= acc_done;
            m_br    <= acc_br;
            m_last  <= acc_done & (acc_br == (M-1));
            m_i     <= (shf_i > SATP) ? {1'b0,{(OW-1){1'b1}}} :
                       (shf_i < SATN) ? {1'b1,{(OW-1){1'b0}}} : shf_i[OW-1:0];
            m_q     <= (shf_q > SATP) ? {1'b0,{(OW-1){1'b1}}} :
                       (shf_q < SATN) ? {1'b1,{(OW-1){1'b0}}} : shf_q[OW-1:0];
        end
    end

    initial begin
        for (ii = 0; ii < M; ii = ii + 1) begin
            dl0[ii] = 0; dl1[ii] = 0; dl2[ii] = 0; dl3[ii] = 0;
            dl4[ii] = 0; dl5[ii] = 0; dl6[ii] = 0;
        end
        for (ii = 0; ii < K; ii = ii + 1) begin
            tpi[ii] = 0; tpq[ii] = 0; tpc[ii] = 0;
        end
        q0 = 0; q1 = 0; q2 = 0; q3 = 0; q4 = 0; q5 = 0; q6 = 0;
    end

endmodule
