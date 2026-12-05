// p1_afifo.v -- dual-clock FIFO with Gray-coded pointers for the live radio samples.
// fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

`timescale 1ns / 1ps

module p1_afifo #(
    parameter integer DW = 32,
    parameter integer AW = 9
)(
    input  wire          wr_clk,
    input  wire          wr_rst,
    input  wire          wr_en,
    input  wire [DW-1:0] wr_data,
    output wire          wr_full,
    output wire          wr_ovf,

    input  wire          rd_clk,
    input  wire          rd_rst,
    input  wire          rd_en,
    output wire [DW-1:0] rd_data,
    output wire          rd_empty
);
    reg [DW-1:0] mem [0:(1<<AW)-1];

    reg  [AW:0] wbin, wgray, rbin, rgray;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] rgray_w1, rgray_w2;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] wgray_r1, wgray_r2;

    function [AW:0] b2g(input [AW:0] b);
        b2g = b ^ (b >> 1);
    endfunction

    wire [AW:0] wbin_n  = wbin + 1'b1;
    wire [AW:0] wgray_n = b2g(wbin_n);
    assign wr_full = (wgray == {~rgray_w2[AW:AW-1], rgray_w2[AW-2:0]});
    wire   do_wr   = wr_en & ~wr_full;
    assign wr_ovf  = wr_en &  wr_full;

    always @(posedge wr_clk) begin
        if (wr_rst) begin
            wbin <= {(AW+1){1'b0}};  wgray <= {(AW+1){1'b0}};
        end else if (do_wr) begin
            mem[wbin[AW-1:0]] <= wr_data;
            wbin  <= wbin_n;
            wgray <= wgray_n;
        end
    end

    always @(posedge wr_clk) begin
        if (wr_rst) begin rgray_w1 <= 0; rgray_w2 <= 0; end
        else        begin rgray_w1 <= rgray; rgray_w2 <= rgray_w1; end
    end

    assign rd_empty = (rgray == wgray_r2);
    wire   do_rd    = rd_en & ~rd_empty;
    wire [AW:0] rbin_n = rbin + 1'b1;
    assign rd_data  = mem[rbin[AW-1:0]];

    always @(posedge rd_clk) begin
        if (rd_rst) begin
            rbin <= {(AW+1){1'b0}};  rgray <= {(AW+1){1'b0}};
        end else if (do_rd) begin
            rbin  <= rbin_n;
            rgray <= b2g(rbin_n);
        end
    end

    always @(posedge rd_clk) begin
        if (rd_rst) begin wgray_r1 <= 0; wgray_r2 <= 0; end
        else        begin wgray_r1 <= wgray; wgray_r2 <= wgray_r1; end
    end

endmodule
