`timescale 1ns/1ps

// Combinational (d=0) 34-bit signed post-processing unit:
// bias add -> ReLU -> rounding right shift (quant_en=1) -> saturation.
module post_proc_unit (
    input  wire signed [31:0] acc_in,
    input  wire signed [31:0] bias_in,
    input  wire               bias_en,
    input  wire               relu_en,
    input  wire               quant_en,
    input  wire [4:0]         shift_amt,
    output reg  signed [31:0] data_out
);
    localparam signed [33:0] INT32_MAX_34 = 34'sh0_7FFF_FFFF;
    localparam signed [33:0] INT32_MIN_34 = 34'sh3_8000_0000;
    localparam signed [33:0] INT8_MAX_34  = 34'sd127;
    localparam signed [33:0] INT8_MIN_34  = -34'sd128;

    wire signed [33:0] acc_ext;
    wire signed [33:0] bias_raw_ext;
    wire signed [33:0] bias_ext;
    wire signed [33:0] sum_34;
    wire signed [33:0] relu_34;

    reg  signed [33:0] round_off;
    reg  signed [33:0] rounded_34;
    reg  signed [33:0] shifted_34;
    reg  signed [33:0] clamped_34;

    assign acc_ext      = acc_in;
    assign bias_raw_ext = bias_in;
    assign bias_ext     = bias_en ? bias_raw_ext : 34'sd0;
    assign sum_34       = acc_ext + bias_ext;
    assign relu_34      = (relu_en && (sum_34 < 34'sd0)) ? 34'sd0 : sum_34;

    always @(*) begin
        round_off  = 34'sd0;
        rounded_34 = relu_34;
        shifted_34 = relu_34;
        clamped_34 = 34'sd0;
        data_out   = 32'sd0;

        if (quant_en) begin
            if (shift_amt == 5'd0) begin
                shifted_34 = relu_34;
            end else begin
                round_off  = 34'sd1 <<< (shift_amt - 5'd1);
                rounded_34 = relu_34 + round_off;
                shifted_34 = rounded_34 >>> shift_amt;
            end

            if (shifted_34 > INT8_MAX_34) begin
                clamped_34 = INT8_MAX_34;
            end else if (shifted_34 < INT8_MIN_34) begin
                clamped_34 = INT8_MIN_34;
            end else begin
                clamped_34 = shifted_34;
            end
            data_out = $signed(clamped_34[31:0]);
        end else begin
            if (relu_34 > INT32_MAX_34) begin
                clamped_34 = INT32_MAX_34;
            end else if (relu_34 < INT32_MIN_34) begin
                clamped_34 = INT32_MIN_34;
            end else begin
                clamped_34 = relu_34;
            end
            data_out = $signed(clamped_34[31:0]);
        end
    end
endmodule
