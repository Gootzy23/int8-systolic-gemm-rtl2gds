`timescale 1ns/1ps

// Top-level parameterized INT8 GEMM accelerator IP.
// Supports NUM_PE in {1, 4, 16}; unsupported values fail immediately at t=0.
module gemm_accel_top #(
    parameter NUM_PE = 16
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [15:0] req_addr,
    input  wire [31:0] req_wdata,
    output wire        rsp_valid,
    output wire        rsp_err,
    output wire [31:0] rsp_rdata
);
    // Shell-core control and configuration wires
    wire         start_fire;
    wire         busy;
    wire         done;
    wire [4:0]   m_tiles;
    wire [4:0]   n_tiles;
    wire [6:0]   k_len;
    wire         post_bias_en;
    wire         post_relu_en;
    wire         post_quant_en;
    wire [4:0]   post_shift_amt;

    // Core interface wires
    wire         core_re_a;
    wire         core_re_b;
    wire [9:0]   core_addr_a;
    wire [9:0]   core_addr_b;
    wire [9:0]   core_wb_c_addr;
    wire [3:0]   core_wb_tj;
    wire [3:0]   core_lane_we;
    wire [127:0] core_wb_acc;
    wire         core_wb_last;
    wire [4:0]   core_mac_inc;

    // 1-cycle registered feed_valid aligned with synchronous SRAM A/B read latency
    reg feed_valid;

    // Host memory interface wires from MMIO shell
    wire        host_bias_we;
    wire [5:0]  host_bias_addr;
    wire [31:0] host_bias_wdata;
    wire [31:0] host_bias_rdata;

    wire        host_sram_a_we;
    wire        host_sram_a_re;
    wire [9:0]  host_sram_a_addr;
    wire [31:0] host_sram_a_wdata;

    wire        host_sram_b_we;
    wire        host_sram_b_re;
    wire [9:0]  host_sram_b_addr;
    wire [31:0] host_sram_b_wdata;

    wire [3:0]  host_sram_c_we;
    wire [3:0]  host_sram_c_re;
    wire [9:0]  host_sram_c_addr;
    wire [31:0] host_sram_c_wdata;

    // Bias combinational writeback outputs
    wire [31:0] bias0;
    wire [31:0] bias1;
    wire [31:0] bias2;
    wire [31:0] bias3;

    // Post-processing writeback outputs for 4 C banks
    wire signed [31:0] post_out0;
    wire signed [31:0] post_out1;
    wire signed [31:0] post_out2;
    wire signed [31:0] post_out3;

    // Physical SRAM and bias port signals
    wire        bias_we;
    wire        sram_a_we;
    wire        sram_a_re;
    wire [9:0]  sram_a_addr;
    wire [31:0] sram_a_wdata;
    wire [31:0] sram_a_rdata;

    wire        sram_b_we;
    wire        sram_b_re;
    wire [9:0]  sram_b_addr;
    wire [31:0] sram_b_wdata;
    wire [31:0] sram_b_rdata;

    wire        sram_c0_we;
    wire        sram_c1_we;
    wire        sram_c2_we;
    wire        sram_c3_we;
    wire        sram_c0_re;
    wire        sram_c1_re;
    wire        sram_c2_re;
    wire        sram_c3_re;
    wire [9:0]  sram_c_addr;
    wire [31:0] sram_c0_wdata;
    wire [31:0] sram_c1_wdata;
    wire [31:0] sram_c2_wdata;
    wire [31:0] sram_c3_wdata;
    wire [31:0] sram_c0_rdata;
    wire [31:0] sram_c1_rdata;
    wire [31:0] sram_c2_rdata;
    wire [31:0] sram_c3_rdata;

    // Registered feed_valid generation
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            feed_valid <= 1'b0;
        end else if (start_fire) begin
            feed_valid <= 1'b0;
        end else begin
            feed_valid <= core_re_a & core_re_b;
        end
    end

    // Physical SRAM/bias host vs. core arbitration (strictly gated by busy)
    assign bias_we      = busy ? 1'b0             : host_bias_we;

    assign sram_a_we    = busy ? 1'b0             : host_sram_a_we;
    assign sram_a_re    = busy ? core_re_a        : host_sram_a_re;
    assign sram_a_addr  = busy ? core_addr_a      : host_sram_a_addr;
    assign sram_a_wdata = host_sram_a_wdata;

    assign sram_b_we    = busy ? 1'b0             : host_sram_b_we;
    assign sram_b_re    = busy ? core_re_b        : host_sram_b_re;
    assign sram_b_addr  = busy ? core_addr_b      : host_sram_b_addr;
    assign sram_b_wdata = host_sram_b_wdata;

    assign sram_c0_we    = busy ? core_lane_we[0]  : host_sram_c_we[0];
    assign sram_c1_we    = busy ? core_lane_we[1]  : host_sram_c_we[1];
    assign sram_c2_we    = busy ? core_lane_we[2]  : host_sram_c_we[2];
    assign sram_c3_we    = busy ? core_lane_we[3]  : host_sram_c_we[3];
    assign sram_c0_re    = busy ? 1'b0             : host_sram_c_re[0];
    assign sram_c1_re    = busy ? 1'b0             : host_sram_c_re[1];
    assign sram_c2_re    = busy ? 1'b0             : host_sram_c_re[2];
    assign sram_c3_re    = busy ? 1'b0             : host_sram_c_re[3];
    assign sram_c_addr   = busy ? core_wb_c_addr   : host_sram_c_addr;
    assign sram_c0_wdata = busy ? post_out0        : host_sram_c_wdata;
    assign sram_c1_wdata = busy ? post_out1        : host_sram_c_wdata;
    assign sram_c2_wdata = busy ? post_out2        : host_sram_c_wdata;
    assign sram_c3_wdata = busy ? post_out3        : host_sram_c_wdata;

    // MMIO CSR shell
    mmio_csr_shell #(
        .NUM_PE (NUM_PE)
    ) u_mmio (
        .clk               (clk),
        .rst_n             (rst_n),
        .req_valid         (req_valid),
        .req_we            (req_we),
        .req_addr          (req_addr),
        .req_wdata         (req_wdata),
        .rsp_valid         (rsp_valid),
        .rsp_err           (rsp_err),
        .rsp_rdata         (rsp_rdata),
        .start_fire        (start_fire),
        .busy              (busy),
        .done              (done),
        .m_tiles           (m_tiles),
        .n_tiles           (n_tiles),
        .k_len             (k_len),
        .post_bias_en      (post_bias_en),
        .post_relu_en      (post_relu_en),
        .post_quant_en     (post_quant_en),
        .post_shift_amt    (post_shift_amt),
        .core_wb_last      (core_wb_last),
        .core_mac_inc      (core_mac_inc),
        .core_re_a         (core_re_a),
        .core_re_b         (core_re_b),
        .host_bias_we      (host_bias_we),
        .host_bias_addr    (host_bias_addr),
        .host_bias_wdata   (host_bias_wdata),
        .host_bias_rdata   (host_bias_rdata),
        .host_sram_a_we    (host_sram_a_we),
        .host_sram_a_re    (host_sram_a_re),
        .host_sram_a_addr  (host_sram_a_addr),
        .host_sram_a_wdata (host_sram_a_wdata),
        .sram_a_rdata      (sram_a_rdata),
        .host_sram_b_we    (host_sram_b_we),
        .host_sram_b_re    (host_sram_b_re),
        .host_sram_b_addr  (host_sram_b_addr),
        .host_sram_b_wdata (host_sram_b_wdata),
        .sram_b_rdata      (sram_b_rdata),
        .host_sram_c_we    (host_sram_c_we),
        .host_sram_c_re    (host_sram_c_re),
        .host_sram_c_addr  (host_sram_c_addr),
        .host_sram_c_wdata (host_sram_c_wdata),
        .sram_c0_rdata     (sram_c0_rdata),
        .sram_c1_rdata     (sram_c1_rdata),
        .sram_c2_rdata     (sram_c2_rdata),
        .sram_c3_rdata     (sram_c3_rdata)
    );

    // Shared on-chip storage: SRAM A, SRAM B, Bias regfile, 4-bank SRAM C
    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_a (
        .clk   (clk),
        .we    (sram_a_we),
        .re    (sram_a_re),
        .addr  (sram_a_addr),
        .wdata (sram_a_wdata),
        .rdata (sram_a_rdata)
    );

    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_b (
        .clk   (clk),
        .we    (sram_b_we),
        .re    (sram_b_re),
        .addr  (sram_b_addr),
        .wdata (sram_b_wdata),
        .rdata (sram_b_rdata)
    );

    bias_regfile u_bias (
        .clk        (clk),
        .rst_n      (rst_n),
        .host_we    (bias_we),
        .host_addr  (host_bias_addr),
        .host_wdata (host_bias_wdata),
        .host_rdata (host_bias_rdata),
        .wb_tj      (core_wb_tj),
        .bias0      (bias0),
        .bias1      (bias1),
        .bias2      (bias2),
        .bias3      (bias3)
    );

    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_c0 (
        .clk   (clk),
        .we    (sram_c0_we),
        .re    (sram_c0_re),
        .addr  (sram_c_addr),
        .wdata (sram_c0_wdata),
        .rdata (sram_c0_rdata)
    );

    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_c1 (
        .clk   (clk),
        .we    (sram_c1_we),
        .re    (sram_c1_re),
        .addr  (sram_c_addr),
        .wdata (sram_c1_wdata),
        .rdata (sram_c1_rdata)
    );

    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_c2 (
        .clk   (clk),
        .we    (sram_c2_we),
        .re    (sram_c2_re),
        .addr  (sram_c_addr),
        .wdata (sram_c2_wdata),
        .rdata (sram_c2_rdata)
    );

    sync_sram_1rw #(
        .DEPTH  (1024),
        .ADDR_W (10),
        .DATA_W (32)
    ) u_sram_c3 (
        .clk   (clk),
        .we    (sram_c3_we),
        .re    (sram_c3_re),
        .addr  (sram_c_addr),
        .wdata (sram_c3_wdata),
        .rdata (sram_c3_rdata)
    );

    // Parameterized compute core and post-processing selection
    generate
        if (NUM_PE == 1) begin : g_core_1pe
            reg  signed [31:0] post0_acc_sel;
            reg  signed [31:0] post0_bias_sel;
            wire signed [31:0] post0_out;

            gemm_core_1pe u_core (
                .clk        (clk),
                .rst_n      (rst_n),
                .start_fire (start_fire),
                .m_tiles    (m_tiles),
                .n_tiles    (n_tiles),
                .k_len      (k_len),
                .rdata_a    (sram_a_rdata),
                .rdata_b    (sram_b_rdata),
                .feed_valid (feed_valid),
                .re_a       (core_re_a),
                .re_b       (core_re_b),
                .addr_a     (core_addr_a),
                .addr_b     (core_addr_b),
                .wb_c_addr  (core_wb_c_addr),
                .wb_tj      (core_wb_tj),
                .lane_we    (core_lane_we),
                .wb_acc     (core_wb_acc),
                .wb_last    (core_wb_last),
                .mac_inc    (core_mac_inc)
            );

            always @(*) begin
                post0_acc_sel  = $signed(core_wb_acc[31:0]);
                post0_bias_sel = $signed(bias0);
                case (core_lane_we)
                    4'b0001: begin
                        post0_acc_sel  = $signed(core_wb_acc[31:0]);
                        post0_bias_sel = $signed(bias0);
                    end
                    4'b0010: begin
                        post0_acc_sel  = $signed(core_wb_acc[63:32]);
                        post0_bias_sel = $signed(bias1);
                    end
                    4'b0100: begin
                        post0_acc_sel  = $signed(core_wb_acc[95:64]);
                        post0_bias_sel = $signed(bias2);
                    end
                    4'b1000: begin
                        post0_acc_sel  = $signed(core_wb_acc[127:96]);
                        post0_bias_sel = $signed(bias3);
                    end
                    default: begin
                        post0_acc_sel  = $signed(core_wb_acc[31:0]);
                        post0_bias_sel = $signed(bias0);
                    end
                endcase
            end

            post_proc_unit u_post0 (
                .acc_in    (post0_acc_sel),
                .bias_in   (post0_bias_sel),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post0_out)
            );

            assign post_out0 = post0_out;
            assign post_out1 = post0_out;
            assign post_out2 = post0_out;
            assign post_out3 = post0_out;
        end else if (NUM_PE == 4) begin : g_core_4pe
            gemm_core_4pe u_core (
                .clk        (clk),
                .rst_n      (rst_n),
                .start_fire (start_fire),
                .m_tiles    (m_tiles),
                .n_tiles    (n_tiles),
                .k_len      (k_len),
                .rdata_a    (sram_a_rdata),
                .rdata_b    (sram_b_rdata),
                .feed_valid (feed_valid),
                .re_a       (core_re_a),
                .re_b       (core_re_b),
                .addr_a     (core_addr_a),
                .addr_b     (core_addr_b),
                .wb_c_addr  (core_wb_c_addr),
                .wb_tj      (core_wb_tj),
                .lane_we    (core_lane_we),
                .wb_acc     (core_wb_acc),
                .wb_last    (core_wb_last),
                .mac_inc    (core_mac_inc)
            );

            post_proc_unit u_post0 (
                .acc_in    ($signed(core_wb_acc[31:0])),
                .bias_in   ($signed(bias0)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out0)
            );

            post_proc_unit u_post1 (
                .acc_in    ($signed(core_wb_acc[63:32])),
                .bias_in   ($signed(bias1)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out1)
            );

            post_proc_unit u_post2 (
                .acc_in    ($signed(core_wb_acc[95:64])),
                .bias_in   ($signed(bias2)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out2)
            );

            post_proc_unit u_post3 (
                .acc_in    ($signed(core_wb_acc[127:96])),
                .bias_in   ($signed(bias3)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out3)
            );
        end else if (NUM_PE == 16) begin : g_core_16pe
            gemm_core_16pe u_core (
                .clk        (clk),
                .rst_n      (rst_n),
                .start_fire (start_fire),
                .m_tiles    (m_tiles),
                .n_tiles    (n_tiles),
                .k_len      (k_len),
                .rdata_a    (sram_a_rdata),
                .rdata_b    (sram_b_rdata),
                .feed_valid (feed_valid),
                .re_a       (core_re_a),
                .re_b       (core_re_b),
                .addr_a     (core_addr_a),
                .addr_b     (core_addr_b),
                .wb_c_addr  (core_wb_c_addr),
                .wb_tj      (core_wb_tj),
                .lane_we    (core_lane_we),
                .wb_acc     (core_wb_acc),
                .wb_last    (core_wb_last),
                .mac_inc    (core_mac_inc)
            );

            post_proc_unit u_post0 (
                .acc_in    ($signed(core_wb_acc[31:0])),
                .bias_in   ($signed(bias0)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out0)
            );

            post_proc_unit u_post1 (
                .acc_in    ($signed(core_wb_acc[63:32])),
                .bias_in   ($signed(bias1)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out1)
            );

            post_proc_unit u_post2 (
                .acc_in    ($signed(core_wb_acc[95:64])),
                .bias_in   ($signed(bias2)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out2)
            );

            post_proc_unit u_post3 (
                .acc_in    ($signed(core_wb_acc[127:96])),
                .bias_in   ($signed(bias3)),
                .bias_en   (post_bias_en),
                .relu_en   (post_relu_en),
                .quant_en  (post_quant_en),
                .shift_amt (post_shift_amt),
                .data_out  (post_out3)
            );
        end else begin : g_bad_num_pe
            assign core_re_a      = 1'b0;
            assign core_re_b      = 1'b0;
            assign core_addr_a    = 10'd0;
            assign core_addr_b    = 10'd0;
            assign core_wb_c_addr = 10'd0;
            assign core_wb_tj     = 4'd0;
            assign core_lane_we   = 4'd0;
            assign core_wb_acc    = 128'd0;
            assign core_wb_last   = 1'b0;
            assign core_mac_inc   = 5'd0;
            assign post_out0      = 32'sd0;
            assign post_out1      = 32'sd0;
            assign post_out2      = 32'sd0;
            assign post_out3      = 32'sd0;

            initial begin
                $display("FATAL: unsupported NUM_PE=%0d", NUM_PE);
                $stop;
            end
        end
    endgenerate
endmodule
