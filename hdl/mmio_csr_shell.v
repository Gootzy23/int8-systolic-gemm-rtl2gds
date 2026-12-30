`timescale 1ns/1ps

// Single-cycle response 16-bit byte address / 32-bit data MMIO CSR shell.
module mmio_csr_shell #(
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
    output wire [31:0] rsp_rdata,

    output reg         start_fire,
    output wire        busy,
    output wire        done,
    output wire [4:0]  m_tiles,
    output wire [4:0]  n_tiles,
    output wire [6:0]  k_len,
    output wire        post_bias_en,
    output wire        post_relu_en,
    output wire        post_quant_en,
    output wire [4:0]  post_shift_amt,

    input  wire        core_wb_last,
    input  wire [4:0]  core_mac_inc,
    input  wire        core_re_a,
    input  wire        core_re_b,

    output reg         host_bias_we,
    output wire [5:0]  host_bias_addr,
    output wire [31:0] host_bias_wdata,
    input  wire [31:0] host_bias_rdata,

    output reg         host_sram_a_we,
    output reg         host_sram_a_re,
    output wire [9:0]  host_sram_a_addr,
    output wire [31:0] host_sram_a_wdata,
    input  wire [31:0] sram_a_rdata,

    output reg         host_sram_b_we,
    output reg         host_sram_b_re,
    output wire [9:0]  host_sram_b_addr,
    output wire [31:0] host_sram_b_wdata,
    input  wire [31:0] sram_b_rdata,

    output reg  [3:0]  host_sram_c_we,
    output reg  [3:0]  host_sram_c_re,
    output wire [9:0]  host_sram_c_addr,
    output wire [31:0] host_sram_c_wdata,
    input  wire [31:0] sram_c0_rdata,
    input  wire [31:0] sram_c1_rdata,
    input  wire [31:0] sram_c2_rdata,
    input  wire [31:0] sram_c3_rdata
);
    localparam [15:0] ADDR_CMD         = 16'h0000;
    localparam [15:0] ADDR_STATUS      = 16'h0004;
    localparam [15:0] ADDR_ERR         = 16'h0008;
    localparam [15:0] ADDR_DIM_M       = 16'h000C;
    localparam [15:0] ADDR_DIM_N       = 16'h0010;
    localparam [15:0] ADDR_DIM_K       = 16'h0014;
    localparam [15:0] ADDR_POST_CFG    = 16'h0018;
    localparam [15:0] ADDR_CYCLE_CNT   = 16'h001C;
    localparam [15:0] ADDR_MAC_OPS_CNT = 16'h0020;
    localparam [15:0] ADDR_SRAM_RD_CNT = 16'h0024;

    localparam [2:0] RSP_SRC_ZERO = 3'd0;
    localparam [2:0] RSP_SRC_CSR  = 3'd1;
    localparam [2:0] RSP_SRC_A    = 3'd2;
    localparam [2:0] RSP_SRC_B    = 3'd3;
    localparam [2:0] RSP_SRC_C    = 3'd4;

    wire [31:0] num_pe_u32 = NUM_PE;
    wire [7:0]  num_pe_u8  = num_pe_u32[7:0];

    // Architectural registers
    reg        busy_r;
    reg        done_r;
    reg [3:0]  err_r;          // [3] err_addr, [2] err_cfg, [1] err_dim, [0] err_busy
    reg [31:0] dim_m_r;
    reg [31:0] dim_n_r;
    reg [31:0] dim_k_r;
    reg [31:0] post_cfg_r;

    // Latched task configuration (sampled on legal START edge t=0, used from t=1)
    reg [4:0]  m_tiles_r;
    reg [4:0]  n_tiles_r;
    reg [6:0]  k_len_r;
    reg        post_bias_en_r;
    reg        post_relu_en_r;
    reg        post_quant_en_r;
    reg [4:0]  post_shift_amt_r;

    // Performance counters
    reg [31:0] cycle_cnt_r;
    reg [31:0] mac_ops_cnt_r;
    reg [31:0] sram_rd_cnt_r;

    // Single-cycle response pipeline state
    reg        rsp_valid_r;
    reg        rsp_err_r;
    reg [2:0]  rsp_src_r;
    reg [1:0]  rsp_bank_r;
    reg [31:0] rsp_csr_data_r;

    // Address decode
    wire addr_aligned = (req_addr[1:0] == 2'b00);
    wire is_csr_addr  = addr_aligned && (req_addr[15:8] == 8'h00) && (req_addr[7:2] <= 6'h09);
    wire is_bias_addr = addr_aligned && (req_addr[15:8] == 8'h01);
    wire is_sram_a    = addr_aligned && (req_addr[15:12] == 4'h1);
    wire is_sram_b    = addr_aligned && (req_addr[15:12] == 4'h2);
    wire is_sram_c    = addr_aligned && (req_addr[15:14] == 2'b01);
    wire is_mem_win   = is_bias_addr || is_sram_a || is_sram_b || is_sram_c;
    wire is_mapped    = is_csr_addr || is_mem_win;

    wire is_cmd_addr  = (req_addr == ADDR_CMD);
    wire is_ro_csr    = (req_addr == ADDR_STATUS)      ||
                        (req_addr == ADDR_CYCLE_CNT)   ||
                        (req_addr == ADDR_MAC_OPS_CNT) ||
                        (req_addr == ADDR_SRAM_RD_CNT);

    // Full 32-bit START parameter validation
    wire dim_m_ok = (dim_m_r >= 32'd4) && (dim_m_r <= 32'd64) && (dim_m_r[1:0] == 2'b00);
    wire dim_n_ok = (dim_n_r >= 32'd4) && (dim_n_r <= 32'd64) && (dim_n_r[1:0] == 2'b00);
    wire dim_k_ok = (dim_k_r >= 32'd1) && (dim_k_r <= 32'd64);
    wire dim_ok   = dim_m_ok && dim_n_ok && dim_k_ok;
    wire post_ok  = (post_cfg_r[31:8] == 24'd0) &&
                    ((!post_cfg_r[2]) || (post_cfg_r[7:3] <= 5'd24));

    // Pre-edge CSR read snapshot
    reg [31:0] csr_rdata_snap;
    always @(*) begin
        csr_rdata_snap = 32'd0;
        case (req_addr)
            ADDR_STATUS:      csr_rdata_snap = {16'd0, num_pe_u8, 6'd0, done_r, busy_r};
            ADDR_ERR:         csr_rdata_snap = {28'd0, err_r};
            ADDR_DIM_M:       csr_rdata_snap = dim_m_r;
            ADDR_DIM_N:       csr_rdata_snap = dim_n_r;
            ADDR_DIM_K:       csr_rdata_snap = dim_k_r;
            ADDR_POST_CFG:    csr_rdata_snap = post_cfg_r;
            ADDR_CYCLE_CNT:   csr_rdata_snap = cycle_cnt_r;
            ADDR_MAC_OPS_CNT: csr_rdata_snap = mac_ops_cnt_r;
            ADDR_SRAM_RD_CNT: csr_rdata_snap = sram_rd_cnt_r;
            default:          csr_rdata_snap = 32'd0;
        endcase
    end

    // Host memory address/data passthroughs
    wire [1:0] c_bank = req_addr[3:2];
    assign host_bias_addr    = req_addr[7:2];
    assign host_bias_wdata   = req_wdata;
    assign host_sram_a_addr  = req_addr[11:2];
    assign host_sram_a_wdata = req_wdata;
    assign host_sram_b_addr  = req_addr[11:2];
    assign host_sram_b_wdata = req_wdata;
    assign host_sram_c_addr  = req_addr[13:4];
    assign host_sram_c_wdata = req_wdata;

    // Request arbitration and strict 3-step error priority decode
    wire req_active = rst_n && req_valid;

    reg        dec_err;
    reg        set_err_busy;
    reg        set_err_dim;
    reg        set_err_cfg;
    reg        set_err_addr;
    reg        csr_we_valid;
    reg [2:0]  next_rsp_src;
    reg [31:0] next_rsp_csr_data;

    always @(*) begin
        dec_err           = 1'b0;
        set_err_busy      = 1'b0;
        set_err_dim       = 1'b0;
        set_err_cfg       = 1'b0;
        set_err_addr      = 1'b0;
        start_fire        = 1'b0;
        csr_we_valid      = 1'b0;
        next_rsp_src      = RSP_SRC_ZERO;
        next_rsp_csr_data = 32'd0;

        host_bias_we      = 1'b0;
        host_sram_a_we    = 1'b0;
        host_sram_a_re    = 1'b0;
        host_sram_b_we    = 1'b0;
        host_sram_b_re    = 1'b0;
        host_sram_c_we    = 4'b0000;
        host_sram_c_re    = 4'b0000;

        if (req_active) begin
            // Priority 1: Misaligned or unmapped address hole -> err_addr
            if (!addr_aligned || !is_mapped) begin
                dec_err      = 1'b1;
                set_err_addr = 1'b1;
            end
            // Priority 2: Running (pre-edge busy) write or memory window access -> err_busy
            else if (busy_r && (req_we || is_mem_win)) begin
                dec_err      = 1'b1;
                set_err_busy = 1'b1;
            end
            // Priority 3: Direction error (read WO CMD, or idle write RO CSR) -> err_addr
            else if ((!req_we && is_cmd_addr) || (req_we && is_ro_csr)) begin
                dec_err      = 1'b1;
                set_err_addr = 1'b1;
            end
            // Valid mapped request
            else if (req_we) begin
                if (is_cmd_addr) begin
                    if (req_wdata[31:1] != 31'd0) begin
                        dec_err     = 1'b1;
                        set_err_cfg = 1'b1;
                    end else if (req_wdata[0] == 1'b1) begin
                        if (dim_ok && post_ok) begin
                            start_fire = 1'b1;
                        end else begin
                            dec_err     = 1'b1;
                            set_err_dim = !dim_ok;
                            set_err_cfg = !post_ok;
                        end
                    end
                    // req_wdata == 32'd0: valid no-op
                end else if (is_csr_addr) begin
                    csr_we_valid = 1'b1;
                end else if (is_bias_addr) begin
                    host_bias_we = 1'b1;
                end else if (is_sram_a) begin
                    host_sram_a_we = 1'b1;
                end else if (is_sram_b) begin
                    host_sram_b_we = 1'b1;
                end else if (is_sram_c) begin
                    host_sram_c_we = (4'b0001 << c_bank);
                end
            end else begin
                // Valid read
                if (is_csr_addr) begin
                    next_rsp_src      = RSP_SRC_CSR;
                    next_rsp_csr_data = csr_rdata_snap;
                end else if (is_bias_addr) begin
                    next_rsp_src      = RSP_SRC_CSR;
                    next_rsp_csr_data = host_bias_rdata;
                end else if (is_sram_a) begin
                    host_sram_a_re = 1'b1;
                    next_rsp_src   = RSP_SRC_A;
                end else if (is_sram_b) begin
                    host_sram_b_re = 1'b1;
                    next_rsp_src   = RSP_SRC_B;
                end else if (is_sram_c) begin
                    host_sram_c_re = (4'b0001 << c_bank);
                    next_rsp_src   = RSP_SRC_C;
                end
            end
        end
    end

    wire [1:0] rd_inc = {1'b0, core_re_a} + {1'b0, core_re_b};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_r           <= 1'b0;
            done_r           <= 1'b0;
            err_r            <= 4'd0;
            dim_m_r          <= 32'd0;
            dim_n_r          <= 32'd0;
            dim_k_r          <= 32'd0;
            post_cfg_r       <= 32'd0;
            m_tiles_r        <= 5'd0;
            n_tiles_r        <= 5'd0;
            k_len_r          <= 7'd0;
            post_bias_en_r   <= 1'b0;
            post_relu_en_r   <= 1'b0;
            post_quant_en_r  <= 1'b0;
            post_shift_amt_r <= 5'd0;
            cycle_cnt_r      <= 32'd0;
            mac_ops_cnt_r    <= 32'd0;
            sram_rd_cnt_r    <= 32'd0;
            rsp_valid_r      <= 1'b0;
            rsp_err_r        <= 1'b0;
            rsp_src_r        <= RSP_SRC_ZERO;
            rsp_bank_r       <= 2'd0;
            rsp_csr_data_r   <= 32'd0;
        end else begin
            // Single-cycle response pipeline
            rsp_valid_r    <= req_valid;
            rsp_err_r      <= req_valid ? dec_err : 1'b0;
            rsp_src_r      <= (req_valid && !dec_err) ? next_rsp_src : RSP_SRC_ZERO;
            rsp_bank_r     <= c_bank;
            rsp_csr_data_r <= next_rsp_csr_data;

            // Sticky error register update (W1C when idle, sticky OR on errors)
            if (csr_we_valid && (req_addr == ADDR_ERR)) begin
                err_r <= err_r & (~req_wdata[3:0]);
            end else begin
                err_r <= err_r | {set_err_addr, set_err_cfg, set_err_dim, set_err_busy};
            end

            // Idle RW configuration registers
            if (csr_we_valid) begin
                case (req_addr)
                    ADDR_DIM_M:    dim_m_r    <= req_wdata;
                    ADDR_DIM_N:    dim_n_r    <= req_wdata;
                    ADDR_DIM_K:    dim_k_r    <= req_wdata;
                    ADDR_POST_CFG: post_cfg_r <= req_wdata;
                    default: ;
                endcase
            end

            // Task lifecycle and performance counters
            if (start_fire) begin
                busy_r           <= 1'b1;
                done_r           <= 1'b0;
                m_tiles_r        <= dim_m_r[6:2];
                n_tiles_r        <= dim_n_r[6:2];
                k_len_r          <= dim_k_r[6:0];
                post_bias_en_r   <= post_cfg_r[0];
                post_relu_en_r   <= post_cfg_r[1];
                post_quant_en_r  <= post_cfg_r[2];
                post_shift_amt_r <= post_cfg_r[7:3];
                cycle_cnt_r      <= 32'd0;
                mac_ops_cnt_r    <= 32'd0;
                sram_rd_cnt_r    <= 32'd0;
            end else if (busy_r) begin
                cycle_cnt_r   <= cycle_cnt_r + 32'd1;
                mac_ops_cnt_r <= mac_ops_cnt_r + {27'd0, core_mac_inc};
                sram_rd_cnt_r <= sram_rd_cnt_r + {30'd0, rd_inc};
                if (core_wb_last) begin
                    busy_r <= 1'b0;
                    done_r <= 1'b1;
                end
            end
        end
    end

    // Combinational post-MUX for synchronous SRAM and snapshot CSR read data
    reg [31:0] rsp_rdata_mux;
    always @(*) begin
        rsp_rdata_mux = 32'd0;
        if (rsp_valid_r && !rsp_err_r) begin
            case (rsp_src_r)
                RSP_SRC_CSR: rsp_rdata_mux = rsp_csr_data_r;
                RSP_SRC_A:   rsp_rdata_mux = sram_a_rdata;
                RSP_SRC_B:   rsp_rdata_mux = sram_b_rdata;
                RSP_SRC_C: begin
                    case (rsp_bank_r)
                        2'd0:    rsp_rdata_mux = sram_c0_rdata;
                        2'd1:    rsp_rdata_mux = sram_c1_rdata;
                        2'd2:    rsp_rdata_mux = sram_c2_rdata;
                        default: rsp_rdata_mux = sram_c3_rdata;
                    endcase
                end
                default:     rsp_rdata_mux = 32'd0;
            endcase
        end
    end

    assign rsp_valid      = rsp_valid_r;
    assign rsp_err        = rsp_err_r;
    assign rsp_rdata      = rsp_rdata_mux;
    assign busy           = busy_r;
    assign done           = done_r;
    assign m_tiles        = m_tiles_r;
    assign n_tiles        = n_tiles_r;
    assign k_len          = k_len_r;
    assign post_bias_en   = post_bias_en_r;
    assign post_relu_en   = post_relu_en_r;
    assign post_quant_en  = post_quant_en_r;
    assign post_shift_amt = post_shift_amt_r;
endmodule
