`timescale 1ns/1ps

// Synchronous single-port 1RW SRAM behavioral model (Verilog-2001).
module sync_sram_1rw #(
    parameter DEPTH  = 1024,
    parameter ADDR_W = 10,
    parameter DATA_W = 32
) (
    input  wire              clk,
    input  wire              we,
    input  wire              re,
    input  wire [ADDR_W-1:0] addr,
    input  wire [DATA_W-1:0] wdata,
    output reg  [DATA_W-1:0] rdata
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we) begin
            mem[addr] <= wdata;
        end else if (re) begin
            rdata <= mem[addr];
        end
    end
endmodule
