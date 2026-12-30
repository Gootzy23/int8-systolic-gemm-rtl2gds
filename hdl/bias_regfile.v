`timescale 1ns/1ps

// 64 x 32-bit 4-bank bias register file with synchronous write and
// combinational read ports for host MMIO and writeback datapath.
module bias_regfile (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        host_we,
    input  wire [5:0]  host_addr,
    input  wire [31:0] host_wdata,
    output wire [31:0] host_rdata,
    input  wire [3:0]  wb_tj,
    output wire [31:0] bias0,
    output wire [31:0] bias1,
    output wire [31:0] bias2,
    output wire [31:0] bias3
);
    reg [31:0] bias_bank0 [0:15];
    reg [31:0] bias_bank1 [0:15];
    reg [31:0] bias_bank2 [0:15];
    reg [31:0] bias_bank3 [0:15];

    wire [1:0] host_bank = host_addr[1:0];
    wire [3:0] host_idx  = host_addr[5:2];

    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 16; k = k + 1) begin
                bias_bank0[k] <= 32'd0;
                bias_bank1[k] <= 32'd0;
                bias_bank2[k] <= 32'd0;
                bias_bank3[k] <= 32'd0;
            end
        end else if (host_we) begin
            case (host_bank)
                2'd0:    bias_bank0[host_idx] <= host_wdata;
                2'd1:    bias_bank1[host_idx] <= host_wdata;
                2'd2:    bias_bank2[host_idx] <= host_wdata;
                default: bias_bank3[host_idx] <= host_wdata;
            endcase
        end
    end

    wire [31:0] host_b0 = bias_bank0[host_idx];
    wire [31:0] host_b1 = bias_bank1[host_idx];
    wire [31:0] host_b2 = bias_bank2[host_idx];
    wire [31:0] host_b3 = bias_bank3[host_idx];

    assign host_rdata = (host_bank == 2'd0) ? host_b0 :
                        (host_bank == 2'd1) ? host_b1 :
                        (host_bank == 2'd2) ? host_b2 :
                                              host_b3;

    assign bias0 = bias_bank0[wb_tj];
    assign bias1 = bias_bank1[wb_tj];
    assign bias2 = bias_bank2[wb_tj];
    assign bias3 = bias_bank3[wb_tj];
endmodule
