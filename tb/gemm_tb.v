`timescale 1ns/1ps

// Unified pure Verilog-2001 self-checking testbench for gemm_accel_top.
// Supports DUT_NUM_PE in {1, 4, 16} plus illegal parameter negative checks.
// Always invoked from sim/run/ with +case=<name> and optional +dump=1.
module gemm_tb;
    parameter DUT_NUM_PE = 16;

    localparam [7:0]  DUT_NUM_PE_U8    = DUT_NUM_PE;
    // MMIO register and memory base addresses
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
    localparam [15:0] BASE_BIAS        = 16'h0100;
    localparam [15:0] BASE_SRAM_A      = 16'h1000;
    localparam [15:0] BASE_SRAM_B      = 16'h2000;
    localparam [15:0] BASE_SRAM_C      = 16'h4000;

    // Clock and DUT interface
    reg         clk;
    reg         rst_n;
    reg         req_valid;
    reg         req_we;
    reg  [15:0] req_addr;
    reg  [31:0] req_wdata;
    wire        rsp_valid;
    wire        rsp_err;
    wire [31:0] rsp_rdata;

    gemm_accel_top #(
        .NUM_PE (DUT_NUM_PE)
    ) u_dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .req_valid (req_valid),
        .req_we    (req_we),
        .req_addr  (req_addr),
        .req_wdata (req_wdata),
        .rsp_valid (rsp_valid),
        .rsp_err   (rsp_err),
        .rsp_rdata (rsp_rdata)
    );

    // 100 MHz nominal simulation clock (10 ns period)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Strict W=8 $fgetc loader
    `include "../../tb/hex_loader_inc.vh"

    // Vector storage buffers
    reg [31:0] vec_a      [0:1023];
    reg [31:0] vec_b      [0:1023];
    reg [31:0] vec_bias   [0:63];
    reg [31:0] vec_golden [0:4095];

    // Accepted host MMIO transaction counter
    integer host_mmio_txns;

    // White-box monitor control signals (driven ONLY on negedge clk by tasks)
    reg        mon_arm;
    reg        mon_active_en;
    reg        mon_check_tile8;
    reg        mon_expect_no_ram_we;
    integer    mon_k;

    // White-box monitor captured state (driven ONLY in always @(posedge clk))
    integer    mon_cycle;
    reg        mon_wb_last_seen;
    integer    mon_wb_last_cycle;
    reg [3:0]  mon_wb_last_lane_we;
    reg [9:0]  mon_wb_last_c_addr;
    integer    mon_max_addr_a;
    integer    mon_max_addr_b;
    integer    mon_max_c_addr;
    reg        mon_seen_a;
    reg        mon_seen_b;
    reg        mon_seen_c;
    integer    mon_tile8_writes;
    integer    mon_tile8_reads;

    // Global posedge white-box monitor (works for all DUT_NUM_PE)
    always @(posedge clk) begin : p_global_mon
        integer t_cur;
        if (!rst_n) begin
            mon_cycle           <= 0;
            mon_wb_last_seen    <= 1'b0;
            mon_wb_last_cycle   <= 0;
            mon_wb_last_lane_we <= 4'd0;
            mon_wb_last_c_addr  <= 10'd0;
            mon_max_addr_a      <= 0;
            mon_max_addr_b      <= 0;
            mon_max_c_addr      <= 0;
            mon_seen_a          <= 1'b0;
            mon_seen_b          <= 1'b0;
            mon_seen_c          <= 1'b0;
            mon_tile8_writes    <= 0;
            mon_tile8_reads     <= 0;
        end else begin
            // Guard failed START edges: zero physical write enables and busy=0
            if (mon_expect_no_ram_we) begin
                if (u_dut.busy !== 1'b0) begin
                    $display("ASSERT_ERR: busy=%b on expected-failed START at time %0t", u_dut.busy, $time);
                    $stop;
                end
                if ((u_dut.sram_a_we  !== 1'b0) || (u_dut.sram_b_we  !== 1'b0) ||
                    (u_dut.bias_we    !== 1'b0) || (u_dut.sram_c0_we !== 1'b0) ||
                    (u_dut.sram_c1_we !== 1'b0) || (u_dut.sram_c2_we !== 1'b0) ||
                    (u_dut.sram_c3_we !== 1'b0)) begin
                    $display("ASSERT_ERR: physical RAM/bias WE active on failed START (a=%b b=%b bias=%b c=%b%b%b%b)",
                             u_dut.sram_a_we, u_dut.sram_b_we, u_dut.bias_we,
                             u_dut.sram_c3_we, u_dut.sram_c2_we, u_dut.sram_c1_we, u_dut.sram_c0_we);
                    $stop;
                end
            end

            if (u_dut.busy === 1'b0) begin
                if (u_dut.core_wb_last !== 1'b0) begin
                    $display("ASSERT_ERR: core_wb_last=%b while busy=0 at time %0t", u_dut.core_wb_last, $time);
                    $stop;
                end
                mon_cycle <= 0;
                if (mon_arm) begin
                    mon_wb_last_seen    <= 1'b0;
                    mon_wb_last_cycle   <= 0;
                    mon_wb_last_lane_we <= 4'd0;
                    mon_wb_last_c_addr  <= 10'd0;
                    mon_max_addr_a      <= 0;
                    mon_max_addr_b      <= 0;
                    mon_max_c_addr      <= 0;
                    mon_seen_a          <= 1'b0;
                    mon_seen_b          <= 1'b0;
                    mon_seen_c          <= 1'b0;
                    mon_tile8_writes    <= 0;
                    mon_tile8_reads     <= 0;
                end
            end else if (u_dut.busy === 1'b1) begin
                if (!mon_active_en) begin
                    $display("ASSERT_ERR: DUT busy=1 while no legal GEMM is expected at time %0t", $time);
                    $stop;
                end
                t_cur = mon_cycle + 1;
                mon_cycle <= t_cur;

                if (u_dut.core_re_a === 1'b1) begin
                    if ((^u_dut.core_addr_a) === 1'bx) begin
                        $display("ASSERT_ERR: core_addr_a has X/Z at t=%0d", t_cur);
                        $stop;
                    end
                    if (!mon_seen_a || (u_dut.core_addr_a > mon_max_addr_a)) begin
                        mon_max_addr_a <= u_dut.core_addr_a;
                    end
                    mon_seen_a <= 1'b1;
                end

                if (u_dut.core_re_b === 1'b1) begin
                    if ((^u_dut.core_addr_b) === 1'bx) begin
                        $display("ASSERT_ERR: core_addr_b has X/Z at t=%0d", t_cur);
                        $stop;
                    end
                    if (!mon_seen_b || (u_dut.core_addr_b > mon_max_addr_b)) begin
                        mon_max_addr_b <= u_dut.core_addr_b;
                    end
                    mon_seen_b <= 1'b1;
                end

                if (u_dut.core_lane_we != 4'b0000) begin
                    if ((^u_dut.core_wb_c_addr) === 1'bx) begin
                        $display("ASSERT_ERR: core_wb_c_addr has X/Z at t=%0d", t_cur);
                        $stop;
                    end
                    if (!mon_seen_c || (u_dut.core_wb_c_addr > mon_max_c_addr)) begin
                        mon_max_c_addr <= u_dut.core_wb_c_addr;
                    end
                    mon_seen_c <= 1'b1;
                end

                if (u_dut.core_wb_last === 1'b1) begin
                    if (mon_wb_last_seen) begin
                        $display("ASSERT_ERR: core_wb_last pulsed twice (first=%0d, second=%0d)",
                                 mon_wb_last_cycle, t_cur);
                        $stop;
                    end
                    mon_wb_last_seen    <= 1'b1;
                    mon_wb_last_cycle   <= t_cur;
                    mon_wb_last_lane_we <= u_dut.core_lane_we;
                    mon_wb_last_c_addr  <= u_dut.core_wb_c_addr;
                end

                // 16-PE tile_8x8 cycle-by-cycle boundary assertions
                if (mon_check_tile8 && (DUT_NUM_PE == 16)) begin
                    if ((t_cur == 19) || (t_cur == 38) || (t_cur == 57) || (t_cur == 76)) begin
                        if (u_dut.core_lane_we !== 4'b1111) begin
                            $display("ASSERT_ERR: tile_8x8 t=%0d expected core_lane_we=4'b1111 got %b",
                                     t_cur, u_dut.core_lane_we);
                            $stop;
                        end
                        if ((t_cur != 76) && (u_dut.core_wb_last !== 1'b0)) begin
                            $display("ASSERT_ERR: tile_8x8 premature core_wb_last at t=%0d", t_cur);
                            $stop;
                        end
                        if (t_cur == 76) begin
                            if (u_dut.core_wb_last !== 1'b1) begin
                                $display("ASSERT_ERR: tile_8x8 expected core_wb_last=1 at t=76");
                                $stop;
                            end
                            if (u_dut.core_wb_c_addr !== 10'd15) begin
                                $display("ASSERT_ERR: tile_8x8 final C bank addr expected 15 got %0d",
                                         u_dut.core_wb_c_addr);
                                $stop;
                            end
                        end
                        mon_tile8_writes <= mon_tile8_writes + 1;
                    end
                    if ((t_cur == 20) || (t_cur == 39) || (t_cur == 58)) begin
                        if ((u_dut.core_re_a !== 1'b1) || (u_dut.core_re_b !== 1'b1)) begin
                            $display("ASSERT_ERR: tile_8x8 zero-bubble read failed at t=%0d (re_a=%b re_b=%b)",
                                     t_cur, u_dut.core_re_a, u_dut.core_re_b);
                            $stop;
                        end
                        mon_tile8_reads <= mon_tile8_reads + 1;
                    end
                end
            end else begin
                $display("ASSERT_ERR: u_dut.busy is X/Z (%b) at time %0t", u_dut.busy, $time);
                $stop;
            end
        end
    end

    // 16-PE per-edge white-box assertion block (elaborated ONLY for DUT_NUM_PE == 16)
    generate
        if (DUT_NUM_PE == 16) begin : g_wb_16pe
            integer wb16_cycle;
            integer wb16_pe_mac_cnt [0:15];
            integer wb16_i;

            always @(posedge clk) begin : p_wb16_assert
                integer p_idx;
                integer r_idx;
                integer c_idx;
                integer t_cur16;
                integer tile_period;
                integer t_in_tile;
                integer mac_after;
                reg     exp_en;
                reg     va_bit;
                reg     vb_bit;
                reg     en_bit;

                if (!rst_n) begin
                    wb16_cycle <= 0;
                    for (wb16_i = 0; wb16_i < 16; wb16_i = wb16_i + 1) begin
                        wb16_pe_mac_cnt[wb16_i] <= 0;
                    end
                end else begin
                    // Every posedge after reset release: strict 2-state check on all 16 PE valids & enables
                    for (p_idx = 0; p_idx < 16; p_idx = p_idx + 1) begin
                        va_bit = u_dut.g_core_16pe.u_core.pe_va_in_flat[p_idx];
                        vb_bit = u_dut.g_core_16pe.u_core.pe_vb_in_flat[p_idx];
                        en_bit = u_dut.g_core_16pe.u_core.pe_en_flat[p_idx];
                        if (!((va_bit === 1'b0) || (va_bit === 1'b1))) begin
                            $display("ASSERT_ERR: 16PE PE(%0d,%0d) va_in=%b non-2-state at time %0t",
                                     p_idx >> 2, p_idx & 3, va_bit, $time);
                            $stop;
                        end
                        if (!((vb_bit === 1'b0) || (vb_bit === 1'b1))) begin
                            $display("ASSERT_ERR: 16PE PE(%0d,%0d) vb_in=%b non-2-state at time %0t",
                                     p_idx >> 2, p_idx & 3, vb_bit, $time);
                            $stop;
                        end
                        if (!((en_bit === 1'b0) || (en_bit === 1'b1))) begin
                            $display("ASSERT_ERR: 16PE PE(%0d,%0d) mac_en=%b non-2-state at time %0t",
                                     p_idx >> 2, p_idx & 3, en_bit, $time);
                            $stop;
                        end
                    end

                    if (u_dut.busy === 1'b0) begin
                        wb16_cycle <= 0;
                        // Ensure no stray PE MAC enable while idle
                        if (u_dut.g_core_16pe.u_core.pe_en_flat !== 16'h0000) begin
                            $display("ASSERT_ERR: 16PE pe_en_flat=%h while busy=0 at time %0t",
                                     u_dut.g_core_16pe.u_core.pe_en_flat, $time);
                            $stop;
                        end
                    end else if (mon_active_en) begin
                        t_cur16 = wb16_cycle + 1;
                        wb16_cycle <= t_cur16;
                        tile_period = mon_k + 11;
                        t_in_tile = ((t_cur16 - 1) % tile_period) + 1;

                        for (r_idx = 0; r_idx < 4; r_idx = r_idx + 1) begin
                            for (c_idx = 0; c_idx < 4; c_idx = c_idx + 1) begin
                                p_idx = (r_idx << 2) + c_idx;
                                exp_en = ((t_in_tile >= (2 + r_idx + c_idx)) &&
                                          (t_in_tile <= (2 + r_idx + c_idx + mon_k - 1))) ? 1'b1 : 1'b0;
                                en_bit = u_dut.g_core_16pe.u_core.pe_en_flat[p_idx];
                                if (en_bit !== exp_en) begin
                                    $display("ASSERT_ERR: 16PE PE(%0d,%0d) t=%0d (t_in_tile=%0d K=%0d) mac_en=%b exp=%b",
                                             r_idx, c_idx, t_cur16, t_in_tile, mon_k, en_bit, exp_en);
                                    $stop;
                                end

                                if (t_in_tile == 1) begin
                                    mac_after = (en_bit === 1'b1) ? 1 : 0;
                                end else begin
                                    mac_after = wb16_pe_mac_cnt[p_idx] + ((en_bit === 1'b1) ? 1 : 0);
                                end
                                wb16_pe_mac_cnt[p_idx] <= mac_after;

                                if (t_in_tile == tile_period) begin
                                    if (mac_after != mon_k) begin
                                        $display("ASSERT_ERR: 16PE PE(%0d,%0d) tile MAC count=%0d exp=%0d at t=%0d",
                                                 r_idx, c_idx, mac_after, mon_k, t_cur16);
                                        $stop;
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    endgenerate

    // Formula helpers
    function integer calc_exp_cycles;
        input integer m;
        input integer n;
        input integer k;
        integer t_cnt;
    begin
        t_cnt = (m >> 2) * (n >> 2);
        if (DUT_NUM_PE == 1) begin
            calc_exp_cycles = 16 * t_cnt * (k + 2);
        end else if (DUT_NUM_PE == 4) begin
            calc_exp_cycles = 4 * t_cnt * (k + 2);
        end else begin
            calc_exp_cycles = t_cnt * (k + 11);
        end
    end
    endfunction

    function integer calc_exp_sram_rd;
        input integer m;
        input integer n;
        input integer k;
        integer t_cnt;
    begin
        t_cnt = (m >> 2) * (n >> 2);
        if (DUT_NUM_PE == 1) begin
            calc_exp_sram_rd = 32 * t_cnt * k;
        end else if (DUT_NUM_PE == 4) begin
            calc_exp_sram_rd = 8 * t_cnt * k;
        end else begin
            calc_exp_sram_rd = 2 * t_cnt * k;
        end
    end
    endfunction

    // Buffer-copying loader wrappers
    task load_vec_a;
        input [8*256-1:0] path;
        input integer     n_words;
        integer i;
    begin
        load_hex_buf(path, n_words);
        for (i = 0; i < n_words; i = i + 1) begin
            vec_a[i] = hex_load_buf[i];
        end
    end
    endtask

    task load_vec_b;
        input [8*256-1:0] path;
        input integer     n_words;
        integer i;
    begin
        load_hex_buf(path, n_words);
        for (i = 0; i < n_words; i = i + 1) begin
            vec_b[i] = hex_load_buf[i];
        end
    end
    endtask

    task load_vec_bias;
        input [8*256-1:0] path;
        input integer     n_words;
        integer i;
    begin
        load_hex_buf(path, n_words);
        for (i = 0; i < n_words; i = i + 1) begin
            vec_bias[i] = hex_load_buf[i];
        end
    end
    endtask

    task load_vec_golden;
        input [8*256-1:0] path;
        input integer     n_words;
        integer i;
    begin
        load_hex_buf(path, n_words);
        for (i = 0; i < n_words; i = i + 1) begin
            vec_golden[i] = hex_load_buf[i];
        end
    end
    endtask

    // Reset task: all stimulus driven strictly on negedge clk
    task apply_reset;
    begin
        @(negedge clk);
        rst_n                = 1'b0;
        req_valid            = 1'b0;
        req_we               = 1'b0;
        req_addr             = 16'd0;
        req_wdata            = 32'd0;
        mon_arm              = 1'b0;
        mon_active_en        = 1'b0;
        mon_check_tile8      = 1'b0;
        mon_expect_no_ram_we = 1'b0;
        mon_k                = 0;
        repeat (3) begin
            @(negedge clk);
            if (rsp_valid !== 1'b0) begin
                $display("PROTO_ERR: rsp_valid=%b during reset", rsp_valid);
                $stop;
            end
        end
        rst_n = 1'b1;
        @(negedge clk);
    end
    endtask

    // Base single-cycle MMIO transaction (called at negedge clk, returns at next negedge clk)
    task mmio_txn;
        input         we;
        input  [15:0] addr;
        input  [31:0] wdata;
        output        err_out;
        output [31:0] rdata_out;
    begin
        req_valid = 1'b1;
        req_we    = we;
        req_addr  = addr;
        req_wdata = wdata;
        @(posedge clk);
        @(negedge clk);
        if (rsp_valid !== 1'b1) begin
            $display("PROTO_ERR: rsp_valid=%b expected 1 (we=%b addr=0x%04x)", rsp_valid, we, addr);
            $stop;
        end
        err_out   = rsp_err;
        rdata_out = rsp_rdata;
        if ((rsp_err === 1'b1) && (rsp_rdata !== 32'd0)) begin
            $display("PROTO_ERR: rsp_err=1 must return rsp_rdata=0, got 0x%08x (addr=0x%04x)", rsp_rdata, addr);
            $stop;
        end
        if ((we === 1'b1) && (rsp_rdata !== 32'd0)) begin
            $display("PROTO_ERR: write response must return rsp_rdata=0, got 0x%08x (addr=0x%04x)", rsp_rdata, addr);
            $stop;
        end
        if (rsp_err === 1'b0) begin
            host_mmio_txns = host_mmio_txns + 1;
        end
        req_valid = 1'b0;
        req_we    = 1'b0;
        req_addr  = 16'd0;
        req_wdata = 32'd0;
    end
    endtask

    task mmio_write_ok;
        input [15:0] addr;
        input [31:0] wdata;
        reg        err;
        reg [31:0] rdata;
    begin
        mmio_txn(1'b1, addr, wdata, err, rdata);
        if (err !== 1'b0) begin
            $display("PROTO_ERR: unexpected rsp_err=1 on write addr=0x%04x wdata=0x%08x", addr, wdata);
            $stop;
        end
    end
    endtask

    task mmio_read_ok;
        input  [15:0] addr;
        output [31:0] rdata;
        reg err;
    begin
        mmio_txn(1'b0, addr, 32'd0, err, rdata);
        if (err !== 1'b0) begin
            $display("PROTO_ERR: unexpected rsp_err=1 on read addr=0x%04x", addr);
            $stop;
        end
    end
    endtask

    task mmio_write_expect_err;
        input [15:0] addr;
        input [31:0] wdata;
        reg        err;
        reg [31:0] rdata;
    begin
        mmio_txn(1'b1, addr, wdata, err, rdata);
        if (err !== 1'b1) begin
            $display("PROTO_ERR: expected rsp_err=1 on write addr=0x%04x wdata=0x%08x", addr, wdata);
            $stop;
        end
    end
    endtask

    task mmio_read_expect_err;
        input [15:0] addr;
        reg        err;
        reg [31:0] rdata;
    begin
        mmio_txn(1'b0, addr, 32'd0, err, rdata);
        if (err !== 1'b1) begin
            $display("PROTO_ERR: expected rsp_err=1 on read addr=0x%04x", addr);
            $stop;
        end
    end
    endtask

    // Issue legal START (CMD=1) at t=0, arming white-box monitors cleanly
    task mmio_start_ok;
        input integer k_val;
        input         check_tile8_en;
        reg        err;
        reg [31:0] rdata;
    begin
        mon_k           = k_val;
        mon_active_en   = 1'b1;
        mon_check_tile8 = check_tile8_en;
        mon_arm         = 1'b1;
        mmio_txn(1'b1, ADDR_CMD, 32'h0000_0001, err, rdata);
        mon_arm         = 1'b0;
        if (err !== 1'b0) begin
            $display("PROTO_ERR: legal START returned rsp_err=1");
            $stop;
        end
    end
    endtask

    // Poison all M*N words of SRAM C via MMIO with golden ^ 1
    task poison_sram_c;
        input integer m;
        input integer n;
        integer idx;
        integer total_c;
        reg [15:0] c_addr;
    begin
        total_c = m * n;
        for (idx = 0; idx < total_c; idx = idx + 1) begin
            c_addr = BASE_SRAM_C + (idx << 2);
            mmio_write_ok(c_addr, vec_golden[idx] ^ 32'h0000_0001);
        end
    end
    endtask

    // Load A, B, bias, dimensions, and POST_CFG into DUT via MMIO
    task program_dut_inputs;
        input integer m;
        input integer n;
        input integer k;
        input [31:0]  post_cfg;
        integer n_a;
        integer n_b;
        integer i;
    begin
        n_a = (m >> 2) * k;
        n_b = (n >> 2) * k;
        for (i = 0; i < n_a; i = i + 1) begin
            mmio_write_ok(BASE_SRAM_A + (i << 2), vec_a[i]);
        end
        for (i = 0; i < n_b; i = i + 1) begin
            mmio_write_ok(BASE_SRAM_B + (i << 2), vec_b[i]);
        end
        for (i = 0; i < n; i = i + 1) begin
            mmio_write_ok(BASE_BIAS + (i << 2), vec_bias[i]);
        end
        mmio_write_ok(ADDR_DIM_M, m);
        mmio_write_ok(ADDR_DIM_N, n);
        mmio_write_ok(ADDR_DIM_K, k);
        mmio_write_ok(ADDR_POST_CFG, post_cfg);
    end
    endtask

    // Wait for GEMM completion with watchdog, verify exact cycle, counters, STATUS, and bit-exact C
    task wait_and_verify_gemm;
        input integer m;
        input integer n;
        input integer k;
        input         print_metric;
        integer exp_cyc;
        integer exp_mac;
        integer exp_rd;
        integer wait_cnt;
        integer idx;
        integer total_c;
        reg [31:0] r_status;
        reg [31:0] r_cyc;
        reg [31:0] r_mac;
        reg [31:0] r_rd;
        reg [31:0] r_c;
        reg [31:0] exp_status;
        reg [15:0] c_addr;
    begin
        exp_cyc = calc_exp_cycles(m, n, k);
        exp_mac = m * n * k;
        exp_rd  = calc_exp_sram_rd(m, n, k);

        // Wait until DUT clears busy and sets done (watchdog = exp_cyc + 64)
        wait_cnt = 0;
        while ((u_dut.busy === 1'b1) && (wait_cnt < (exp_cyc + 64))) begin
            @(negedge clk);
            wait_cnt = wait_cnt + 1;
        end
        if (u_dut.busy !== 1'b0) begin
            $display("TIMEOUT_ERR: DUT still busy after %0d cycles (exp %0d)", wait_cnt, exp_cyc);
            $stop;
        end

        mon_active_en   = 1'b0;
        mon_check_tile8 = 1'b0;

        if (!mon_wb_last_seen || (mon_wb_last_cycle != exp_cyc)) begin
            $display("CYCLE_ERR: wb_last seen=%b at t=%0d exp=%0d",
                     mon_wb_last_seen, mon_wb_last_cycle, exp_cyc);
            $stop;
        end

        exp_status = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b1, 1'b0};
        mmio_read_ok(ADDR_STATUS, r_status);
        if (r_status !== exp_status) begin
            $display("STATUS_ERR: got 0x%08x exp 0x%08x", r_status, exp_status);
            $stop;
        end

        mmio_read_ok(ADDR_CYCLE_CNT, r_cyc);
        mmio_read_ok(ADDR_MAC_OPS_CNT, r_mac);
        mmio_read_ok(ADDR_SRAM_RD_CNT, r_rd);
        if (r_cyc !== exp_cyc) begin
            $display("CNT_ERR: CYCLE_CNT=%0d exp=%0d", r_cyc, exp_cyc);
            $stop;
        end
        if (r_mac !== exp_mac) begin
            $display("CNT_ERR: MAC_OPS_CNT=%0d exp=%0d", r_mac, exp_mac);
            $stop;
        end
        if (r_rd !== exp_rd) begin
            $display("CNT_ERR: SRAM_RD_CNT=%0d exp=%0d", r_rd, exp_rd);
            $stop;
        end

        total_c = m * n;
        for (idx = 0; idx < total_c; idx = idx + 1) begin
            c_addr = BASE_SRAM_C + (idx << 2);
            mmio_read_ok(c_addr, r_c);
            if (r_c !== vec_golden[idx]) begin
                $display("MISMATCH_ERR: addr=0x%04x idx=%0d got=0x%08x exp=0x%08x",
                         c_addr, idx, r_c, vec_golden[idx]);
                $stop;
            end
        end

        if (print_metric) begin
            $display("METRIC,NUM_PE=%0d,M=%0d,N=%0d,K=%0d,CYCLE=%0d,MAC_OPS=%0d,SRAM_RD=%0d,HOST_MMIO_TXNS=%0d",
                     DUT_NUM_PE, m, n, k, r_cyc, r_mac, r_rd, host_mmio_txns);
        end
    end
    endtask

    // Full single-dataset execution: poison C, reset txn count, load, start, verify
    task run_dataset;
        input [8*256-1:0] path_a;
        input [8*256-1:0] path_b;
        input [8*256-1:0] path_bias;
        input [8*256-1:0] path_golden;
        input integer     m;
        input integer     n;
        input integer     k;
        input [31:0]      post_cfg;
        input             check_tile8_en;
        input             print_metric;
        reg [31:0]        r_err;
    begin
        load_vec_a(path_a, (m >> 2) * k);
        load_vec_b(path_b, (n >> 2) * k);
        load_vec_bias(path_bias, n);
        load_vec_golden(path_golden, m * n);

        // Poison C before starting workload MMIO transaction measurement
        poison_sram_c(m, n);
        host_mmio_txns = 0;

        program_dut_inputs(m, n, k, post_cfg);
        mmio_start_ok(k, check_tile8_en);
        wait_and_verify_gemm(m, n, k, print_metric);

        mmio_read_ok(ADDR_ERR, r_err);
        if (r_err !== 32'd0) begin
            $display("ERR_REG_ERR: expected ERR=0 after clean run, got 0x%08x", r_err);
            $stop;
        end
    end
    endtask

    // =========================================================================
    // Test Case Tasks
    // =========================================================================

    task test_basic_poison;
        reg [31:0] r_status;
        reg [31:0] exp_reset_status;
        integer    zero_cnt;
        integer    i;
    begin
        apply_reset();
        exp_reset_status = {16'd0, DUT_NUM_PE_U8, 8'd0};
        mmio_read_ok(ADDR_STATUS, r_status);
        if (r_status !== exp_reset_status) begin
            $display("STATUS_ERR: post-reset STATUS=0x%08x exp=0x%08x", r_status, exp_reset_status);
            $stop;
        end

        // Run 1: raw INT32 accumulation (must include zero outputs to prove poison test)
        run_dataset("../vectors/basic_4x4_k8_a.hex",
                    "../vectors/basic_4x4_k8_b.hex",
                    "../vectors/basic_4x4_k8_bias.hex",
                    "../vectors/basic_4x4_k8_golden.hex",
                    4, 4, 8, 32'h0000_0000, 1'b0, 1'b0);

        zero_cnt = 0;
        for (i = 0; i < 16; i = i + 1) begin
            if (vec_golden[i] == 32'd0) begin
                zero_cnt = zero_cnt + 1;
            end
        end
        if (zero_cnt == 0) begin
            $display("TEST_ERR: basic_4x4_k8 golden must contain at least one zero output");
            $stop;
        end

        // Run 2: bias + ReLU + quant enabled (POST_CFG: shift=4, quant=1, relu=1, bias=1 -> 0x27)
        run_dataset("../vectors/basic_4x4_k8_a.hex",
                    "../vectors/basic_4x4_k8_b.hex",
                    "../vectors/basic_4x4_k8_bias.hex",
                    "../vectors/basic_4x4_k8_post_golden.hex",
                    4, 4, 8, 32'h0000_0027, 1'b0, 1'b0);

        $display("PASS: basic_poison (NUM_PE=%0d, zero_outputs_verified=%0d)", DUT_NUM_PE, zero_cnt);
    end
    endtask

    task test_arb_c;
        integer    t_last;
        reg        err;
        reg [31:0] rdata;
        integer    idx;
        reg [15:0] c_addr;
    begin
        apply_reset();
        t_last = calc_exp_cycles(4, 4, 8);

        load_vec_a("../vectors/basic_4x4_k8_a.hex", 8);
        load_vec_b("../vectors/basic_4x4_k8_b.hex", 8);
        load_vec_bias("../vectors/basic_4x4_k8_bias.hex", 4);
        load_vec_golden("../vectors/basic_4x4_k8_golden.hex", 16);

        poison_sram_c(4, 4);
        program_dut_inputs(4, 4, 8, 32'h0000_0000);

        // t=0: legal START
        mmio_start_ok(8, 1'b0);

        // Advance to negedge immediately before t = T_last
        repeat (t_last - 1) @(negedge clk);

        // t = T_last: host reads 0x4030 -> must be rejected with err_busy while core commits final write
        mmio_txn(1'b0, 16'h4030, 32'd0, err, rdata);
        mon_active_en = 1'b0;

        if ((err !== 1'b1) || (rdata !== 32'd0)) begin
            $display("ARB_ERR: t=%0d read 0x4030 expected err=1 rdata=0, got err=%b rdata=0x%08x",
                     t_last, err, rdata);
            $stop;
        end
        if (!mon_wb_last_seen || (mon_wb_last_cycle != t_last)) begin
            $display("ARB_ERR: core_wb_last seen=%b cycle=%0d exp=%0d",
                     mon_wb_last_seen, mon_wb_last_cycle, t_last);
            $stop;
        end
        if (DUT_NUM_PE == 1) begin
            if (mon_wb_last_lane_we !== 4'b1000) begin
                $display("ARB_ERR: 1-PE expected core_lane_we=4'b1000 at t=%0d, got %b",
                         t_last, mon_wb_last_lane_we);
                $stop;
            end
        end else begin
            if (mon_wb_last_lane_we !== 4'b1111) begin
                $display("ARB_ERR: %0d-PE expected core_lane_we=4'b1111 at t=%0d, got %b",
                         DUT_NUM_PE, t_last, mon_wb_last_lane_we);
                $stop;
            end
        end

        // t = T_last + 1: immediately re-read 0x4030 -> must succeed with golden[12]
        mmio_read_ok(16'h4030, rdata);
        if (rdata !== vec_golden[12]) begin
            $display("ARB_ERR: t=%0d+1 read 0x4030 got 0x%08x exp 0x%08x", t_last, rdata, vec_golden[12]);
            $stop;
        end

        // Verify remaining final-row words 0x4034, 0x4038, 0x403C
        mmio_read_ok(16'h4034, rdata);
        if (rdata !== vec_golden[13]) begin
            $display("ARB_ERR: 0x4034 got 0x%08x exp 0x%08x", rdata, vec_golden[13]);
            $stop;
        end
        mmio_read_ok(16'h4038, rdata);
        if (rdata !== vec_golden[14]) begin
            $display("ARB_ERR: 0x4038 got 0x%08x exp 0x%08x", rdata, vec_golden[14]);
            $stop;
        end
        mmio_read_ok(16'h403C, rdata);
        if (rdata !== vec_golden[15]) begin
            $display("ARB_ERR: 0x403C got 0x%08x exp 0x%08x", rdata, vec_golden[15]);
            $stop;
        end

        // Verify all 16 C words
        for (idx = 0; idx < 16; idx = idx + 1) begin
            c_addr = BASE_SRAM_C + (idx << 2);
            mmio_read_ok(c_addr, rdata);
            if (rdata !== vec_golden[idx]) begin
                $display("MISMATCH_ERR: addr=0x%04x idx=%0d got=0x%08x exp=0x%08x",
                         c_addr, idx, rdata, vec_golden[idx]);
                $stop;
            end
        end

        // Verify ERR has err_busy=1, then W1C clear and confirm ERR==0
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0001) begin
            $display("ARB_ERR: expected ERR=0x00000001 (err_busy), got 0x%08x", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0001);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("ARB_ERR: expected ERR=0 after W1C clear, got 0x%08x", rdata);
            $stop;
        end

        $display("PASS: arb_c (NUM_PE=%0d, T_last=%0d)", DUT_NUM_PE, t_last);
    end
    endtask

    task test_arb_status;
        integer    t_last;
        reg [31:0] r_tlast;
        reg [31:0] r_tnext;
        reg [31:0] exp_busy;
        reg [31:0] exp_done;
        reg [31:0] rdata;
        integer    idx;
    begin
        apply_reset();
        t_last = calc_exp_cycles(4, 4, 8);
        exp_busy = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b0, 1'b1};
        exp_done = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b1, 1'b0};

        load_vec_a("../vectors/basic_4x4_k8_a.hex", 8);
        load_vec_b("../vectors/basic_4x4_k8_b.hex", 8);
        load_vec_bias("../vectors/basic_4x4_k8_bias.hex", 4);
        load_vec_golden("../vectors/basic_4x4_k8_golden.hex", 16);

        poison_sram_c(4, 4);
        program_dut_inputs(4, 4, 8, 32'h0000_0000);
        mmio_start_ok(8, 1'b0);

        repeat (t_last - 1) @(negedge clk);

        // t = T_last: pre-edge STATUS must be (busy=1, done=0, NUM_PE=DUT_NUM_PE)
        mmio_read_ok(ADDR_STATUS, r_tlast);
        mon_active_en = 1'b0;
        // t = T_last + 1: STATUS must be (busy=0, done=1, NUM_PE=DUT_NUM_PE)
        mmio_read_ok(ADDR_STATUS, r_tnext);

        if (r_tlast !== exp_busy) begin
            $display("ARB_STATUS_ERR: t=%0d got 0x%08x exp 0x%08x", t_last, r_tlast, exp_busy);
            $stop;
        end
        if (r_tnext !== exp_done) begin
            $display("ARB_STATUS_ERR: t=%0d+1 got 0x%08x exp 0x%08x", t_last, r_tnext, exp_done);
            $stop;
        end
        if (!mon_wb_last_seen || (mon_wb_last_cycle != t_last)) begin
            $display("ARB_STATUS_ERR: core_wb_last cycle=%0d exp=%0d", mon_wb_last_cycle, t_last);
            $stop;
        end

        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("ARB_STATUS_ERR: expected ERR=0, got 0x%08x", rdata);
            $stop;
        end
        for (idx = 0; idx < 16; idx = idx + 1) begin
            mmio_read_ok(BASE_SRAM_C + (idx << 2), rdata);
            if (rdata !== vec_golden[idx]) begin
                $display("MISMATCH_ERR: arb_status idx=%0d got=0x%08x exp=0x%08x", idx, rdata, vec_golden[idx]);
                $stop;
            end
        end

        $display("PASS: arb_status (NUM_PE=%0d, T_last=%0d)", DUT_NUM_PE, t_last);
    end
    endtask

    task test_arb_cycle;
        integer    t_last;
        reg [31:0] r_tlast;
        reg [31:0] r_tnext;
        reg [31:0] rdata;
        integer    idx;
    begin
        apply_reset();
        t_last = calc_exp_cycles(4, 4, 8);

        load_vec_a("../vectors/basic_4x4_k8_a.hex", 8);
        load_vec_b("../vectors/basic_4x4_k8_b.hex", 8);
        load_vec_bias("../vectors/basic_4x4_k8_bias.hex", 4);
        load_vec_golden("../vectors/basic_4x4_k8_golden.hex", 16);

        poison_sram_c(4, 4);
        program_dut_inputs(4, 4, 8, 32'h0000_0000);
        mmio_start_ok(8, 1'b0);

        repeat (t_last - 1) @(negedge clk);

        // t = T_last: pre-edge CYCLE_CNT must be T_last - 1
        mmio_read_ok(ADDR_CYCLE_CNT, r_tlast);
        mon_active_en = 1'b0;
        // t = T_last + 1: CYCLE_CNT must be T_last
        mmio_read_ok(ADDR_CYCLE_CNT, r_tnext);

        if (r_tlast !== (t_last - 1)) begin
            $display("ARB_CYCLE_ERR: t=%0d got %0d exp %0d", t_last, r_tlast, t_last - 1);
            $stop;
        end
        if (r_tnext !== t_last) begin
            $display("ARB_CYCLE_ERR: t=%0d+1 got %0d exp %0d", t_last, r_tnext, t_last);
            $stop;
        end
        if (!mon_wb_last_seen || (mon_wb_last_cycle != t_last)) begin
            $display("ARB_CYCLE_ERR: core_wb_last cycle=%0d exp=%0d", mon_wb_last_cycle, t_last);
            $stop;
        end

        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("ARB_CYCLE_ERR: expected ERR=0, got 0x%08x", rdata);
            $stop;
        end
        for (idx = 0; idx < 16; idx = idx + 1) begin
            mmio_read_ok(BASE_SRAM_C + (idx << 2), rdata);
            if (rdata !== vec_golden[idx]) begin
                $display("MISMATCH_ERR: arb_cycle idx=%0d got=0x%08x exp=0x%08x", idx, rdata, vec_golden[idx]);
                $stop;
            end
        end

        $display("PASS: arb_cycle (NUM_PE=%0d, T_last=%0d)", DUT_NUM_PE, t_last);
    end
    endtask

    // Helper for checking an illegal START while done=1
    task check_illegal_start_case;
        input [31:0] m_val;
        input [31:0] n_val;
        input [31:0] k_val;
        input [31:0] post_val;
        input [31:0] exp_err_bits;
        input [31:0] saved_cyc;
        input [31:0] saved_mac;
        input [31:0] saved_rd;
        reg [31:0] rdata;
        reg [31:0] exp_done_status;
    begin
        exp_done_status = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b1, 1'b0};

        // Clear sticky ERR first
        mmio_write_ok(ADDR_ERR, 32'h0000_000F);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("ILL_START_ERR: ERR did not clear to 0, got 0x%08x", rdata);
            $stop;
        end

        // Program raw 32-bit values
        mmio_write_ok(ADDR_DIM_M, m_val);
        mmio_write_ok(ADDR_DIM_N, n_val);
        mmio_write_ok(ADDR_DIM_K, k_val);
        mmio_write_ok(ADDR_POST_CFG, post_val);

        // Issue START while guarding physical RAM/bias write enables == 0 and busy == 0
        mon_expect_no_ram_we = 1'b1;
        mmio_write_expect_err(ADDR_CMD, 32'h0000_0001);
        if (u_dut.busy !== 1'b0) begin
            $display("ILL_START_ERR: u_dut.busy became %b after failed START", u_dut.busy);
            $stop;
        end
        mon_expect_no_ram_we = 1'b0;

        // Verify exact ERR bits
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== exp_err_bits) begin
            $display("ILL_START_ERR: (M=%0d N=%0d K=%0d POST=0x%08x) ERR=0x%08x exp=0x%08x",
                     m_val, n_val, k_val, post_val, rdata, exp_err_bits);
            $stop;
        end

        // Verify busy==0 and done stays 1
        mmio_read_ok(ADDR_STATUS, rdata);
        if (rdata !== exp_done_status) begin
            $display("ILL_START_ERR: STATUS changed on failed START, got 0x%08x exp 0x%08x",
                     rdata, exp_done_status);
            $stop;
        end

        // Verify all 3 counters remained unchanged
        mmio_read_ok(ADDR_CYCLE_CNT, rdata);
        if (rdata !== saved_cyc) begin
            $display("ILL_START_ERR: CYCLE_CNT changed (%0d vs %0d)", rdata, saved_cyc);
            $stop;
        end
        mmio_read_ok(ADDR_MAC_OPS_CNT, rdata);
        if (rdata !== saved_mac) begin
            $display("ILL_START_ERR: MAC_OPS_CNT changed (%0d vs %0d)", rdata, saved_mac);
            $stop;
        end
        mmio_read_ok(ADDR_SRAM_RD_CNT, rdata);
        if (rdata !== saved_rd) begin
            $display("ILL_START_ERR: SRAM_RD_CNT changed (%0d vs %0d)", rdata, saved_rd);
            $stop;
        end
    end
    endtask

    task test_mmio_proto_illegal_start;
        reg [31:0] rdata;
        reg [31:0] saved_cyc;
        reg [31:0] saved_mac;
        reg [31:0] saved_rd;
        reg [31:0] exp_busy_status;
        reg [31:0] exp_done_status;
    begin
        apply_reset();
        exp_busy_status = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b0, 1'b1};
        exp_done_status = {16'd0, DUT_NUM_PE_U8, 6'd0, 1'b1, 1'b0};

        // Check idle no-request response outputs
        @(negedge clk);
        if ((rsp_valid !== 1'b0) || (rsp_rdata !== 32'd0)) begin
            $display("PROTO_ERR: idle bus must have rsp_valid=0 rsp_rdata=0, got %b / 0x%08x",
                     rsp_valid, rsp_rdata);
            $stop;
        end

        // ---- Part 1: Idle 3-step error priority and CMD basics ----
        // Misaligned read (0x0002) -> err_addr
        mmio_read_expect_err(16'h0002);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0008) begin
            $display("PROTO_ERR: misaligned 0x0002 ERR=0x%08x exp 0x8", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0008);

        // Unmapped holes (0x0028, 0x0200, 0x3000, 0x8000) -> err_addr
        mmio_read_expect_err(16'h0028);
        mmio_write_expect_err(16'h0028, 32'h1234_5678);
        mmio_read_expect_err(16'h0200);
        mmio_write_expect_err(16'h3000, 32'hDEAD_BEEF);
        mmio_read_expect_err(16'h8000);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0008) begin
            $display("PROTO_ERR: unmapped hole ERR=0x%08x exp 0x8", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0008);

        // Idle write to RO registers (0x0004 STATUS, 0x001C CYCLE_CNT, 0x0020, 0x0024) -> err_addr
        mmio_write_expect_err(ADDR_STATUS, 32'h0000_0001);
        mmio_write_expect_err(ADDR_CYCLE_CNT, 32'h0000_0001);
        mmio_write_expect_err(ADDR_MAC_OPS_CNT, 32'h0000_0001);
        mmio_write_expect_err(ADDR_SRAM_RD_CNT, 32'h0000_0001);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0008) begin
            $display("PROTO_ERR: idle RO write ERR=0x%08x exp 0x8", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0008);

        // Idle read of WO CMD (0x0000) -> err_addr
        mmio_read_expect_err(ADDR_CMD);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0008) begin
            $display("PROTO_ERR: idle CMD read ERR=0x%08x exp 0x8", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0008);

        // Idle write CMD = 0 -> valid no-op (rsp_err=0, busy=0, ERR=0)
        mmio_write_ok(ADDR_CMD, 32'h0000_0000);
        mmio_read_ok(ADDR_STATUS, rdata);
        if (rdata[1:0] !== 2'b00) begin
            $display("PROTO_ERR: CMD=0 changed STATUS[1:0] to %b", rdata[1:0]);
            $stop;
        end
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("PROTO_ERR: CMD=0 set ERR=0x%08x", rdata);
            $stop;
        end

        // Idle write CMD = 32'h2 -> err_cfg
        mmio_write_expect_err(ADDR_CMD, 32'h0000_0002);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0004) begin
            $display("PROTO_ERR: CMD=0x2 ERR=0x%08x exp 0x4", rdata);
            $stop;
        end
        // High bits [31:4] of ERR write ignored, W1C low bits clear
        mmio_write_ok(ADDR_ERR, 32'hFFFF_FFF0);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0004) begin
            $display("PROTO_ERR: ERR high bits unexpectedly cleared bit 2: 0x%08x", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0004);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("PROTO_ERR: ERR did not clear: 0x%08x", rdata);
            $stop;
        end

        // ---- Part 2: Running-state MMIO protocol during M=N=4, K=8 (fits in t=1..18 < 19!) ----
        load_vec_a("../vectors/basic_4x4_k8_a.hex", 8);
        load_vec_b("../vectors/basic_4x4_k8_b.hex", 8);
        load_vec_bias("../vectors/basic_4x4_k8_bias.hex", 4);
        load_vec_golden("../vectors/basic_4x4_k8_golden.hex", 16);
        poison_sram_c(4, 4);
        program_dut_inputs(4, 4, 8, 32'h0000_0000);

        mmio_start_ok(8, 1'b0);

        // t=1: running write CMD -> err_busy (bit 0)
        mmio_write_expect_err(ADDR_CMD, 32'h0000_0001);
        // t=2: running read ERR -> RO valid, sees 0x1
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0001) begin
            $display("PROTO_ERR: running CMD write ERR=0x%08x exp 0x1", rdata);
            $stop;
        end
        // t=3: running read WO CMD -> Priority 3 err_addr (bit 3)
        mmio_read_expect_err(ADDR_CMD);
        // t=4: running read ERR -> sees 0x9 (err_addr | err_busy)
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0009) begin
            $display("PROTO_ERR: running CMD read ERR=0x%08x exp 0x9", rdata);
            $stop;
        end
        // t=5: running write DIM_M -> err_busy (must not overwrite DIM_M=4)
        mmio_write_expect_err(ADDR_DIM_M, 32'd16);
        // t=6: running read DIM_M -> valid snapshot == 4
        mmio_read_ok(ADDR_DIM_M, rdata);
        if (rdata !== 32'd4) begin
            $display("PROTO_ERR: running DIM_M read got %0d exp 4", rdata);
            $stop;
        end
        // t=7: running read POST_CFG -> valid snapshot == 0
        mmio_read_ok(ADDR_POST_CFG, rdata);
        if (rdata !== 32'd0) begin
            $display("PROTO_ERR: running POST_CFG read got 0x%08x exp 0", rdata);
            $stop;
        end
        // t=8: running read STATUS -> valid snapshot (busy=1, done=0, NUM_PE)
        mmio_read_ok(ADDR_STATUS, rdata);
        if (rdata !== exp_busy_status) begin
            $display("PROTO_ERR: running STATUS got 0x%08x exp 0x%08x", rdata, exp_busy_status);
            $stop;
        end
        // t=9: running read CYCLE_CNT -> pre-edge snapshot == 8
        mmio_read_ok(ADDR_CYCLE_CNT, rdata);
        if (rdata !== 32'd8) begin
            $display("PROTO_ERR: running CYCLE_CNT at t=9 got %0d exp 8", rdata);
            $stop;
        end
        // t=10: running write ERR -> err_busy (must not clear ERR!)
        mmio_write_expect_err(ADDR_ERR, 32'h0000_000F);
        // t=11..18: running read/write bias_reg, sram_a, sram_b, sram_c -> all err_busy!
        mmio_read_expect_err(BASE_BIAS);
        mmio_write_expect_err(BASE_BIAS, 32'hDEAD_BEEF);
        mmio_read_expect_err(BASE_SRAM_A);
        mmio_write_expect_err(BASE_SRAM_A, 32'hDEAD_BEEF);
        mmio_read_expect_err(BASE_SRAM_B);
        mmio_write_expect_err(BASE_SRAM_B, 32'hDEAD_BEEF);
        mmio_read_expect_err(BASE_SRAM_C);
        mmio_write_expect_err(BASE_SRAM_C, 32'hDEAD_BEEF);

        // Wait for legal task completion and verify golden + preserved ERR
        wait_and_verify_gemm(4, 4, 8, 1'b0);

        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0009) begin
            $display("PROTO_ERR: post-run ERR expected 0x9, got 0x%08x", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_000F);

        // Record counters while done=1
        mmio_read_ok(ADDR_CYCLE_CNT, saved_cyc);
        mmio_read_ok(ADDR_MAC_OPS_CNT, saved_mac);
        mmio_read_ok(ADDR_SRAM_RD_CNT, saved_rd);

        // Verify bias_reg[0] was not corrupted by running write
        mmio_read_ok(BASE_BIAS, rdata);
        if (rdata !== vec_bias[0]) begin
            $display("PROTO_ERR: bias_reg[0] corrupted by running write: got 0x%08x exp 0x%08x",
                     rdata, vec_bias[0]);
            $stop;
        end

        // ---- Part 3: Illegal START cases while done=1 ----
        // Anti-truncation check: 260 & 0xFF == 4 -> MUST reject with err_dim
        check_illegal_start_case(32'd260, 32'd4,   32'd8,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd4,   32'd260, 32'd8,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd4,   32'd4,   32'd260, 32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        // Non-multiple-of-4 and range bounds
        check_illegal_start_case(32'd5,   32'd4,   32'd8,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd0,   32'd4,   32'd8,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd68,  32'd4,   32'd8,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd4,   32'd4,   32'd0,   32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd4,   32'd4,   32'd65,  32'h0000_0000, 32'h0000_0002, saved_cyc, saved_mac, saved_rd);
        // POST_CFG errors: quant_en=1, shift_amt=25 -> err_cfg; [31:8]!=0 -> err_cfg
        check_illegal_start_case(32'd4,   32'd4,   32'd8,   32'h0000_00CC, 32'h0000_0004, saved_cyc, saved_mac, saved_rd);
        check_illegal_start_case(32'd4,   32'd4,   32'd8,   32'h0000_0100, 32'h0000_0004, saved_cyc, saved_mac, saved_rd);
        // Simultaneous DIM_M=260 AND shift_amt=25 (quant=1) -> BOTH err_dim & err_cfg (0x6)
        check_illegal_start_case(32'd260, 32'd4,   32'd8,   32'h0000_00CC, 32'h0000_0006, saved_cyc, saved_mac, saved_rd);

        // ---- Part 4: Valid edge cases + sticky ERR preservation across legal START ----
        // Note: ERR currently holds 0x6; do NOT clear before legal START!
        load_vec_golden("../vectors/basic_4x4_k8_s24_golden.hex", 16);
        poison_sram_c(4, 4);
        // quant_en=1, bias_en=1, shift_amt=24 -> (24 << 3) | 5 = 0xC5 MUST SUCCEED
        mmio_write_ok(ADDR_DIM_M, 32'd4);
        mmio_write_ok(ADDR_DIM_N, 32'd4);
        mmio_write_ok(ADDR_DIM_K, 32'd8);
        mmio_write_ok(ADDR_POST_CFG, 32'h0000_00C5);
        mmio_start_ok(8, 1'b0);
        wait_and_verify_gemm(4, 4, 8, 1'b0);

        // Verify sticky ERR=0x6 was preserved across legal START, then W1C clear bit-by-bit
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0006) begin
            $display("PROTO_ERR: legal START cleared sticky ERR (got 0x%08x exp 0x6)", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0002);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0004) begin
            $display("PROTO_ERR: partial W1C failed (got 0x%08x exp 0x4)", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0004);
        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'd0) begin
            $display("PROTO_ERR: W1C clear failed (got 0x%08x exp 0)", rdata);
            $stop;
        end

        // quant_en=0, shift_amt=25 -> (25 << 3) = 0xC8 MUST SUCCEED (shift ignored)
        load_vec_golden("../vectors/basic_4x4_k8_golden.hex", 16);
        poison_sram_c(4, 4);
        mmio_write_ok(ADDR_POST_CFG, 32'h0000_00C8);
        mmio_start_ok(8, 1'b0);
        // Also verify Priority 1 (unmapped/misaligned -> err_addr) overrides busy while running!
        mmio_read_expect_err(16'h0102);
        wait_and_verify_gemm(4, 4, 8, 1'b0);

        mmio_read_ok(ADDR_ERR, rdata);
        if (rdata !== 32'h0000_0008) begin
            $display("PROTO_ERR: running misaligned 0x0102 expected err_addr(0x8), got 0x%08x", rdata);
            $stop;
        end
        mmio_write_ok(ADDR_ERR, 32'h0000_0008);

        // Confirm STATUS still done=1
        mmio_read_ok(ADDR_STATUS, rdata);
        if (rdata !== exp_done_status) begin
            $display("PROTO_ERR: final STATUS got 0x%08x exp 0x%08x", rdata, exp_done_status);
            $stop;
        end

        $display("PASS: mmio_proto_illegal_start (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_post_corner;
    begin
        apply_reset();

        // Case A: quant_en=1, relu_en=0, bias_en=1, shift_amt=1 -> POST_CFG = 0x0D
        // Verifies (-3+1)>>>1 = 0xFFFFFFFF, (+3+1)>>>1 = +2, sat +127 & -128
        run_dataset("../vectors/post_a_a.hex",
                    "../vectors/post_a_b.hex",
                    "../vectors/post_a_bias.hex",
                    "../vectors/post_a_golden.hex",
                    4, 4, 4, 32'h0000_000D, 1'b0, 1'b0);

        // Case A0: quant_en=1, relu_en=0, bias_en=1, shift_amt=0 -> POST_CFG = 0x05 (bypass)
        run_dataset("../vectors/post_a_a.hex",
                    "../vectors/post_a_b.hex",
                    "../vectors/post_a_bias.hex",
                    "../vectors/post_a_s0_golden.hex",
                    4, 4, 4, 32'h0000_0005, 1'b0, 1'b0);

        // Case B: quant_en=0, relu_en=1, bias_en=1, shift_amt=0 -> POST_CFG = 0x03
        // Verifies acc+bias > INT32_MAX preserved by ReLU and clamped to 0x7FFFFFFF; neg -> 0
        run_dataset("../vectors/post_b_a.hex",
                    "../vectors/post_b_b.hex",
                    "../vectors/post_b_bias.hex",
                    "../vectors/post_b_golden.hex",
                    4, 4, 4, 32'h0000_0003, 1'b0, 1'b0);

        // Case C: quant_en=0, relu_en=0, bias_en=1, shift_amt=0 -> POST_CFG = 0x01
        // Verifies acc+bias < INT32_MIN clamped to 0x80000000
        run_dataset("../vectors/post_c_a.hex",
                    "../vectors/post_c_b.hex",
                    "../vectors/post_c_bias.hex",
                    "../vectors/post_c_golden.hex",
                    4, 4, 4, 32'h0000_0001, 1'b0, 1'b0);

        $display("PASS: post_corner (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_sweep_18pt;
    begin
        apply_reset();
        run_dataset("../vectors/sweep_k1_a.hex",  "../vectors/sweep_k1_b.hex",
                    "../vectors/sweep_k1_bias.hex",  "../vectors/sweep_k1_golden.hex",
                    4, 4, 1,  32'h0000_0001, 1'b0, 1'b1);
        run_dataset("../vectors/sweep_k4_a.hex",  "../vectors/sweep_k4_b.hex",
                    "../vectors/sweep_k4_bias.hex",  "../vectors/sweep_k4_golden.hex",
                    4, 4, 4,  32'h0000_0001, 1'b0, 1'b1);
        run_dataset("../vectors/sweep_k8_a.hex",  "../vectors/sweep_k8_b.hex",
                    "../vectors/sweep_k8_bias.hex",  "../vectors/sweep_k8_golden.hex",
                    4, 4, 8,  32'h0000_0001, 1'b0, 1'b1);
        run_dataset("../vectors/sweep_k16_a.hex", "../vectors/sweep_k16_b.hex",
                    "../vectors/sweep_k16_bias.hex", "../vectors/sweep_k16_golden.hex",
                    4, 4, 16, 32'h0000_0001, 1'b0, 1'b1);
        run_dataset("../vectors/sweep_k32_a.hex", "../vectors/sweep_k32_b.hex",
                    "../vectors/sweep_k32_bias.hex", "../vectors/sweep_k32_golden.hex",
                    4, 4, 32, 32'h0000_0001, 1'b0, 1'b1);
        run_dataset("../vectors/sweep_k64_a.hex", "../vectors/sweep_k64_b.hex",
                    "../vectors/sweep_k64_bias.hex", "../vectors/sweep_k64_golden.hex",
                    4, 4, 64, 32'h0000_0001, 1'b0, 1'b1);
        $display("PASS: sweep_18pt (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_k5;
    begin
        apply_reset();
        run_dataset("../vectors/k5_a.hex",
                    "../vectors/k5_b.hex",
                    "../vectors/k5_bias.hex",
                    "../vectors/k5_golden.hex",
                    4, 4, 5, 32'h0000_0001, 1'b0, 1'b1);
        $display("PASS: k5 (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_pulse_sparse;
    begin
        apply_reset();
        run_dataset("../vectors/pulse_k0_a.hex",
                    "../vectors/pulse_k0_b.hex",
                    "../vectors/pulse_k0_bias.hex",
                    "../vectors/pulse_k0_golden.hex",
                    4, 4, 8, 32'h0000_0000, 1'b0, 1'b0);
        run_dataset("../vectors/pulse_klast_a.hex",
                    "../vectors/pulse_klast_b.hex",
                    "../vectors/pulse_klast_bias.hex",
                    "../vectors/pulse_klast_golden.hex",
                    4, 4, 8, 32'h0000_0000, 1'b0, 1'b0);
        $display("PASS: pulse_sparse (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_tile_8x8;
    begin
        apply_reset();
        run_dataset("../vectors/tile_8x8_k8_a.hex",
                    "../vectors/tile_8x8_k8_b.hex",
                    "../vectors/tile_8x8_k8_bias.hex",
                    "../vectors/tile_8x8_k8_golden.hex",
                    8, 8, 8, 32'h0000_0001, 1'b1, 1'b1);
        if (DUT_NUM_PE == 16) begin
            if ((mon_tile8_writes != 4) || (mon_tile8_reads != 3)) begin
                $display("TILE8_ERR: expected 4 boundary writes and 3 zero-bubble reads, got %0d / %0d",
                         mon_tile8_writes, mon_tile8_reads);
                $stop;
            end
        end
        if (mon_wb_last_c_addr !== 10'd15) begin
            $display("TILE8_ERR: final C bank addr expected 15, got %0d", mon_wb_last_c_addr);
            $stop;
        end
        $display("PASS: tile_8x8 (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    task test_max_64x64;
    begin
        apply_reset();
        run_dataset("../vectors/max_64x64_k64_a.hex",
                    "../vectors/max_64x64_k64_b.hex",
                    "../vectors/max_64x64_k64_bias.hex",
                    "../vectors/max_64x64_k64_golden.hex",
                    64, 64, 64, 32'h0000_0001, 1'b0, 1'b1);
        if ((!mon_seen_a) || (mon_max_addr_a != 1023)) begin
            $display("MAX_ADDR_ERR: max core_addr_a=%0d exp=1023", mon_max_addr_a);
            $stop;
        end
        if ((!mon_seen_b) || (mon_max_addr_b != 1023)) begin
            $display("MAX_ADDR_ERR: max core_addr_b=%0d exp=1023", mon_max_addr_b);
            $stop;
        end
        if ((!mon_seen_c) || (mon_max_c_addr != 1023)) begin
            $display("MAX_ADDR_ERR: max core_wb_c_addr=%0d exp=1023", mon_max_c_addr);
            $stop;
        end
        $display("PASS: max_64x64 (NUM_PE=%0d, max_a=%0d, max_b=%0d, max_c=%0d)",
                 DUT_NUM_PE, mon_max_addr_a, mon_max_addr_b, mon_max_c_addr);
    end
    endtask

    task test_k8_wave;
    begin
        apply_reset();
        run_dataset("../vectors/basic_4x4_k8_a.hex",
                    "../vectors/basic_4x4_k8_b.hex",
                    "../vectors/basic_4x4_k8_bias.hex",
                    "../vectors/basic_4x4_k8_golden.hex",
                    4, 4, 8, 32'h0000_0000, 1'b0, 1'b0);
        $display("PASS: k8_wave (NUM_PE=%0d)", DUT_NUM_PE);
    end
    endtask

    // Negative tests (each must print first-error marker and $stop)
    task test_neg_bad_golden;
    begin
        apply_reset();
        run_dataset("../vectors/basic_4x4_k8_a.hex",
                    "../vectors/basic_4x4_k8_b.hex",
                    "../vectors/basic_4x4_k8_bias.hex",
                    "../vectors/neg/bad_golden_4x4_k8.hex",
                    4, 4, 8, 32'h0000_0000, 1'b0, 1'b0);
        $display("NEG_FAIL: neg_bad_golden unexpectedly passed");
        $finish;
    end
    endtask

    // =========================================================================
    // Main Entry & Strict +case= Whitelist Dispatch
    // =========================================================================
    reg [8*64-1:0] case_name;
    integer        dump_en;

    initial begin
        rst_n                = 1'b0;
        req_valid            = 1'b0;
        req_we               = 1'b0;
        req_addr             = 16'd0;
        req_wdata            = 32'd0;
        host_mmio_txns       = 0;
        mon_arm              = 1'b0;
        mon_active_en        = 1'b0;
        mon_check_tile8      = 1'b0;
        mon_expect_no_ram_we = 1'b0;
        mon_k                = 0;

        if (!$value$plusargs("case=%s", case_name)) begin
            $display("CASE_ERR: missing required +case=<name> argument");
            $stop;
        end

        dump_en = 0;
        if ($value$plusargs("dump=%d", dump_en) && (dump_en != 0)) begin
            if (case_name == "k8_wave") begin
                $dumpfile("wave1_systolic_k8.vcd");
            end else if (case_name == "arb_c") begin
                $dumpfile("wave2_arb_t19_20.vcd");
            end else if (case_name == "tile_8x8") begin
                $dumpfile("wave3_multitile_76.vcd");
            end else if (case_name == "post_corner") begin
                $dumpfile("wave4_post_round_sat.vcd");
            end else begin
                $dumpfile("gemm_tb.vcd");
            end
            $dumpvars(0, gemm_tb);
        end

        if (case_name == "basic_poison") begin
            test_basic_poison();
        end else if (case_name == "arb_c") begin
            test_arb_c();
        end else if (case_name == "arb_status") begin
            test_arb_status();
        end else if (case_name == "arb_cycle") begin
            test_arb_cycle();
        end else if (case_name == "mmio_proto_illegal_start") begin
            test_mmio_proto_illegal_start();
        end else if (case_name == "post_corner") begin
            test_post_corner();
        end else if (case_name == "sweep_18pt") begin
            test_sweep_18pt();
        end else if (case_name == "k5") begin
            test_k5();
        end else if (case_name == "pulse_sparse") begin
            test_pulse_sparse();
        end else if (case_name == "tile_8x8") begin
            test_tile_8x8();
        end else if (case_name == "max_64x64") begin
            test_max_64x64();
        end else if (case_name == "k8_wave") begin
            test_k8_wave();
        end else if (case_name == "neg_missing_file") begin
            load_hex_buf("../vectors/neg/does_not_exist.hex", 8);
            $display("NEG_FAIL: neg_missing_file unexpectedly passed");
        end else if (case_name == "neg_short_lines") begin
            load_hex_buf("../vectors/neg/bad_short_lines.hex", 8);
            $display("NEG_FAIL: neg_short_lines unexpectedly passed");
        end else if (case_name == "neg_long_line") begin
            load_hex_buf("../vectors/neg/bad_long_line.hex", 8);
            $display("NEG_FAIL: neg_long_line unexpectedly passed");
        end else if (case_name == "neg_bad_char") begin
            load_hex_buf("../vectors/neg/bad_char.hex", 8);
            $display("NEG_FAIL: neg_bad_char unexpectedly passed");
        end else if (case_name == "neg_short_width") begin
            load_hex_buf("../vectors/neg/bad_short_width.hex", 8);
            $display("NEG_FAIL: neg_short_width unexpectedly passed");
        end else if (case_name == "neg_extra_lines") begin
            load_hex_buf("../vectors/neg/bad_extra_lines.hex", 8);
            $display("NEG_FAIL: neg_extra_lines unexpectedly passed");
        end else if (case_name == "neg_no_eof_nl") begin
            load_hex_buf("../vectors/neg/bad_no_eof_nl.hex", 8);
            $display("NEG_FAIL: neg_no_eof_nl unexpectedly passed");
        end else if (case_name == "neg_empty_line") begin
            load_hex_buf("../vectors/neg/bad_empty_line.hex", 8);
            $display("NEG_FAIL: neg_empty_line unexpectedly passed");
        end else if (case_name == "neg_bad_golden") begin
            test_neg_bad_golden();
        end else begin
            $display("CASE_ERR: unknown +case=%0s", case_name);
            $stop;
        end

        $finish;
    end
endmodule
