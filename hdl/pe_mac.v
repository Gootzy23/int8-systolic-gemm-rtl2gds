`timescale 1ns/1ps

// Signed INT8 x INT8 -> INT32 output-stationary multiply-accumulate PE.
// Registers operands and valid flags eastward (A) and southward (B).
module pe_mac (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               acc_clr,
    input  wire signed [7:0]  a_in,
    input  wire signed [7:0]  b_in,
    input  wire               va_in,
    input  wire               vb_in,
    output reg  signed [7:0]  a_out,
    output reg  signed [7:0]  b_out,
    output reg                va_out,
    output reg                vb_out,
    output reg  signed [31:0] acc_out,
    output wire               mac_en
);
    wire signed [15:0] prod;
    wire signed [31:0] prod_ext;

    assign mac_en   = (~acc_clr) & va_in & vb_in;
    assign prod     = a_in * b_in;
    assign prod_ext = prod;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_out   <= 8'sd0;
            b_out   <= 8'sd0;
            va_out  <= 1'b0;
            vb_out  <= 1'b0;
            acc_out <= 32'sd0;
        end else if (acc_clr) begin
            a_out   <= 8'sd0;
            b_out   <= 8'sd0;
            va_out  <= 1'b0;
            vb_out  <= 1'b0;
            acc_out <= 32'sd0;
        end else begin
            a_out  <= a_in;
            b_out  <= b_in;
            va_out <= va_in;
            vb_out <= vb_in;
            if (mac_en) begin
                acc_out <= acc_out + prod_ext;
            end
        end
    end
endmodule
