`timescale 1ns/1ps

// 16-PE (4x4 output-stationary systolic array) GEMM compute core.
// Includes triangular input skew buffers and multiplier-free incremental AGU.
// Cycle count: T x (K + 11), where T = m_tiles x n_tiles.
module gemm_core_16pe (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         start_fire,
    input  wire [4:0]   m_tiles,
    input  wire [4:0]   n_tiles,
    input  wire [6:0]   k_len,
    input  wire [31:0]  rdata_a,
    input  wire [31:0]  rdata_b,
    input  wire         feed_valid,
    output wire         re_a,
    output wire         re_b,
    output wire [9:0]   addr_a,
    output wire [9:0]   addr_b,
    output wire [9:0]   wb_c_addr,
    output wire [3:0]   wb_tj,
    output wire [3:0]   lane_we,
    output wire [127:0] wb_acc,
    output wire         wb_last,
    output wire [4:0]   mac_inc
);
    localparam [2:0] S_IDLE        = 3'd0;
    localparam [2:0] S_TILE_INIT   = 3'd1;
    localparam [2:0] S_STREAM_FEED = 3'd2;
    localparam [2:0] S_DRAIN_ACC   = 3'd3;
    localparam [2:0] S_WRITEBACK   = 3'd4;

    reg [2:0] state;
    reg [4:0] ti;
    reg [4:0] tj;
    reg [9:0] base_a;
    reg [9:0] base_b;
    reg [9:0] c_ti_base;
    reg [9:0] c_row_addr;
    reg [6:0] k_cnt;
    reg [2:0] drain_cnt;
    reg [1:0] wb_row;

    // Triangular skew buffer registers for A rows 1..3
    reg signed [7:0] a_skew_r1_0;
    reg              va_skew_r1_0;

    reg signed [7:0] a_skew_r2_0;
    reg signed [7:0] a_skew_r2_1;
    reg              va_skew_r2_0;
    reg              va_skew_r2_1;

    reg signed [7:0] a_skew_r3_0;
    reg signed [7:0] a_skew_r3_1;
    reg signed [7:0] a_skew_r3_2;
    reg              va_skew_r3_0;
    reg              va_skew_r3_1;
    reg              va_skew_r3_2;

    // Triangular skew buffer registers for B cols 1..3
    reg signed [7:0] b_skew_c1_0;
    reg              vb_skew_c1_0;

    reg signed [7:0] b_skew_c2_0;
    reg signed [7:0] b_skew_c2_1;
    reg              vb_skew_c2_0;
    reg              vb_skew_c2_1;

    reg signed [7:0] b_skew_c3_0;
    reg signed [7:0] b_skew_c3_1;
    reg signed [7:0] b_skew_c3_2;
    reg              vb_skew_c3_0;
    reg              vb_skew_c3_1;
    reg              vb_skew_c3_2;

    wire        acc_clr;
    wire        skew_clr;
    wire        is_last_ti;
    wire        is_last_tj;
    wire        is_last_tile;
    wire        feed_rd_en;
    wire [6:0]  k_rd_idx;
    wire        inj_valid;

    wire signed [7:0] a_raw0;
    wire signed [7:0] a_raw1;
    wire signed [7:0] a_raw2;
    wire signed [7:0] a_raw3;
    wire signed [7:0] b_raw0;
    wire signed [7:0] b_raw1;
    wire signed [7:0] b_raw2;
    wire signed [7:0] b_raw3;

    // 4x4 systolic interconnect meshes
    wire signed [7:0]  a_bus    [0:3][0:4];
    wire               va_bus   [0:3][0:4];
    wire signed [7:0]  b_bus    [0:4][0:3];
    wire               vb_bus   [0:4][0:3];
    wire signed [31:0] acc_grid [0:3][0:3];

    // Flattened white-box probe buses: bit (r << 2) + c corresponds to PE(r, c)
    wire [15:0] pe_va_in_flat;
    wire [15:0] pe_vb_in_flat;
    wire [15:0] pe_en_flat;

    wire [127:0] acc_row0;
    wire [127:0] acc_row1;
    wire [127:0] acc_row2;
    wire [127:0] acc_row3;

    wire [2:0] pop_r0;
    wire [2:0] pop_r1;
    wire [2:0] pop_r2;
    wire [2:0] pop_r3;

    assign acc_clr      = (state == S_TILE_INIT);
    assign skew_clr     = ((state == S_IDLE) && start_fire) || acc_clr;
    assign is_last_ti   = ((ti + 5'd1) == m_tiles);
    assign is_last_tj   = ((tj + 5'd1) == n_tiles);
    assign is_last_tile = is_last_ti && is_last_tj;

    assign feed_rd_en = (state == S_STREAM_FEED) && (k_cnt < k_len);
    assign k_rd_idx   = feed_rd_en ? k_cnt : 7'd0;
    assign inj_valid  = (state == S_STREAM_FEED) & feed_valid;

    assign a_raw0 = inj_valid ? $signed(rdata_a[7:0])   : 8'sd0;
    assign a_raw1 = inj_valid ? $signed(rdata_a[15:8])  : 8'sd0;
    assign a_raw2 = inj_valid ? $signed(rdata_a[23:16]) : 8'sd0;
    assign a_raw3 = inj_valid ? $signed(rdata_a[31:24]) : 8'sd0;

    assign b_raw0 = inj_valid ? $signed(rdata_b[7:0])   : 8'sd0;
    assign b_raw1 = inj_valid ? $signed(rdata_b[15:8])  : 8'sd0;
    assign b_raw2 = inj_valid ? $signed(rdata_b[23:16]) : 8'sd0;
    assign b_raw3 = inj_valid ? $signed(rdata_b[31:24]) : 8'sd0;

    // Skew buffer sequential stage
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_skew_r1_0  <= 8'sd0;
            va_skew_r1_0 <= 1'b0;
            a_skew_r2_0  <= 8'sd0;
            a_skew_r2_1  <= 8'sd0;
            va_skew_r2_0 <= 1'b0;
            va_skew_r2_1 <= 1'b0;
            a_skew_r3_0  <= 8'sd0;
            a_skew_r3_1  <= 8'sd0;
            a_skew_r3_2  <= 8'sd0;
            va_skew_r3_0 <= 1'b0;
            va_skew_r3_1 <= 1'b0;
            va_skew_r3_2 <= 1'b0;

            b_skew_c1_0  <= 8'sd0;
            vb_skew_c1_0 <= 1'b0;
            b_skew_c2_0  <= 8'sd0;
            b_skew_c2_1  <= 8'sd0;
            vb_skew_c2_0 <= 1'b0;
            vb_skew_c2_1 <= 1'b0;
            b_skew_c3_0  <= 8'sd0;
            b_skew_c3_1  <= 8'sd0;
            b_skew_c3_2  <= 8'sd0;
            vb_skew_c3_0 <= 1'b0;
            vb_skew_c3_1 <= 1'b0;
            vb_skew_c3_2 <= 1'b0;
        end else if (skew_clr) begin
            a_skew_r1_0  <= 8'sd0;
            va_skew_r1_0 <= 1'b0;
            a_skew_r2_0  <= 8'sd0;
            a_skew_r2_1  <= 8'sd0;
            va_skew_r2_0 <= 1'b0;
            va_skew_r2_1 <= 1'b0;
            a_skew_r3_0  <= 8'sd0;
            a_skew_r3_1  <= 8'sd0;
            a_skew_r3_2  <= 8'sd0;
            va_skew_r3_0 <= 1'b0;
            va_skew_r3_1 <= 1'b0;
            va_skew_r3_2 <= 1'b0;

            b_skew_c1_0  <= 8'sd0;
            vb_skew_c1_0 <= 1'b0;
            b_skew_c2_0  <= 8'sd0;
            b_skew_c2_1  <= 8'sd0;
            vb_skew_c2_0 <= 1'b0;
            vb_skew_c2_1 <= 1'b0;
            b_skew_c3_0  <= 8'sd0;
            b_skew_c3_1  <= 8'sd0;
            b_skew_c3_2  <= 8'sd0;
            vb_skew_c3_0 <= 1'b0;
            vb_skew_c3_1 <= 1'b0;
            vb_skew_c3_2 <= 1'b0;
        end else begin
            a_skew_r1_0  <= a_raw1;
            va_skew_r1_0 <= inj_valid;

            a_skew_r2_0  <= a_raw2;
            va_skew_r2_0 <= inj_valid;
            a_skew_r2_1  <= a_skew_r2_0;
            va_skew_r2_1 <= va_skew_r2_0;

            a_skew_r3_0  <= a_raw3;
            va_skew_r3_0 <= inj_valid;
            a_skew_r3_1  <= a_skew_r3_0;
            va_skew_r3_1 <= va_skew_r3_0;
            a_skew_r3_2  <= a_skew_r3_1;
            va_skew_r3_2 <= va_skew_r3_1;

            b_skew_c1_0  <= b_raw1;
            vb_skew_c1_0 <= inj_valid;

            b_skew_c2_0  <= b_raw2;
            vb_skew_c2_0 <= inj_valid;
            b_skew_c2_1  <= b_skew_c2_0;
            vb_skew_c2_1 <= vb_skew_c2_0;

            b_skew_c3_0  <= b_raw3;
            vb_skew_c3_0 <= inj_valid;
            b_skew_c3_1  <= b_skew_c3_0;
            vb_skew_c3_1 <= vb_skew_c3_0;
            b_skew_c3_2  <= b_skew_c3_1;
            vb_skew_c3_2 <= vb_skew_c3_1;
        end
    end

    // Drive left edge (A) and top edge (B) into the 4x4 PE array
    assign a_bus[0][0]  = a_raw0;
    assign va_bus[0][0] = inj_valid;
    assign a_bus[1][0]  = a_skew_r1_0;
    assign va_bus[1][0] = va_skew_r1_0;
    assign a_bus[2][0]  = a_skew_r2_1;
    assign va_bus[2][0] = va_skew_r2_1;
    assign a_bus[3][0]  = a_skew_r3_2;
    assign va_bus[3][0] = va_skew_r3_2;

    assign b_bus[0][0]  = b_raw0;
    assign vb_bus[0][0] = inj_valid;
    assign b_bus[0][1]  = b_skew_c1_0;
    assign vb_bus[0][1] = vb_skew_c1_0;
    assign b_bus[0][2]  = b_skew_c2_1;
    assign vb_bus[0][2] = vb_skew_c2_1;
    assign b_bus[0][3]  = b_skew_c3_2;
    assign vb_bus[0][3] = vb_skew_c3_2;

    genvar r;
    genvar c;
    generate
        for (r = 0; r < 4; r = r + 1) begin : g_row
            for (c = 0; c < 4; c = c + 1) begin : g_col
                wire pe_mac_en_w;

                pe_mac u_pe (
                    .clk     (clk),
                    .rst_n   (rst_n),
                    .acc_clr (acc_clr),
                    .a_in    (a_bus[r][c]),
                    .b_in    (b_bus[r][c]),
                    .va_in   (va_bus[r][c]),
                    .vb_in   (vb_bus[r][c]),
                    .a_out   (a_bus[r][c + 1]),
                    .b_out   (b_bus[r + 1][c]),
                    .va_out  (va_bus[r][c + 1]),
                    .vb_out  (vb_bus[r + 1][c]),
                    .acc_out (acc_grid[r][c]),
                    .mac_en  (pe_mac_en_w)
                );

                assign pe_va_in_flat[(r << 2) + c] = va_bus[r][c];
                assign pe_vb_in_flat[(r << 2) + c] = vb_bus[r][c];
                assign pe_en_flat[(r << 2) + c]    = pe_mac_en_w;
            end
        end
    endgenerate

    assign acc_row0 = {acc_grid[0][3], acc_grid[0][2], acc_grid[0][1], acc_grid[0][0]};
    assign acc_row1 = {acc_grid[1][3], acc_grid[1][2], acc_grid[1][1], acc_grid[1][0]};
    assign acc_row2 = {acc_grid[2][3], acc_grid[2][2], acc_grid[2][1], acc_grid[2][0]};
    assign acc_row3 = {acc_grid[3][3], acc_grid[3][2], acc_grid[3][1], acc_grid[3][0]};

    assign pop_r0 = {2'd0, pe_en_flat[0]}  + {2'd0, pe_en_flat[1]}  +
                    {2'd0, pe_en_flat[2]}  + {2'd0, pe_en_flat[3]};
    assign pop_r1 = {2'd0, pe_en_flat[4]}  + {2'd0, pe_en_flat[5]}  +
                    {2'd0, pe_en_flat[6]}  + {2'd0, pe_en_flat[7]};
    assign pop_r2 = {2'd0, pe_en_flat[8]}  + {2'd0, pe_en_flat[9]}  +
                    {2'd0, pe_en_flat[10]} + {2'd0, pe_en_flat[11]};
    assign pop_r3 = {2'd0, pe_en_flat[12]} + {2'd0, pe_en_flat[13]} +
                    {2'd0, pe_en_flat[14]} + {2'd0, pe_en_flat[15]};

    assign re_a      = (state == S_TILE_INIT) || feed_rd_en;
    assign re_b      = re_a;
    assign addr_a    = base_a + {3'd0, k_rd_idx};
    assign addr_b    = base_b + {3'd0, k_rd_idx};
    assign wb_c_addr = c_row_addr;
    assign wb_tj     = tj[3:0];
    assign lane_we   = (state == S_WRITEBACK) ? 4'b1111 : 4'b0000;
    assign wb_acc    = (wb_row == 2'd0) ? acc_row0 :
                       (wb_row == 2'd1) ? acc_row1 :
                       (wb_row == 2'd2) ? acc_row2 :
                                          acc_row3;
    assign wb_last   = (state == S_WRITEBACK) && (wb_row == 2'd3) && is_last_tile;
    assign mac_inc   = {2'd0, pop_r0} + {2'd0, pop_r1} +
                       {2'd0, pop_r2} + {2'd0, pop_r3};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            ti         <= 5'd0;
            tj         <= 5'd0;
            base_a     <= 10'd0;
            base_b     <= 10'd0;
            c_ti_base  <= 10'd0;
            c_row_addr <= 10'd0;
            k_cnt      <= 7'd0;
            drain_cnt  <= 3'd0;
            wb_row     <= 2'd0;
        end else begin
            case (state)
                S_IDLE: begin
                    if (start_fire) begin
                        ti         <= 5'd0;
                        tj         <= 5'd0;
                        base_a     <= 10'd0;
                        base_b     <= 10'd0;
                        c_ti_base  <= 10'd0;
                        c_row_addr <= 10'd0;
                        k_cnt      <= 7'd0;
                        drain_cnt  <= 3'd0;
                        wb_row     <= 2'd0;
                        state      <= S_TILE_INIT;
                    end
                end

                S_TILE_INIT: begin
                    c_row_addr <= c_ti_base + {5'd0, tj};
                    k_cnt      <= 7'd1;
                    state      <= S_STREAM_FEED;
                end

                S_STREAM_FEED: begin
                    if (k_cnt < k_len) begin
                        k_cnt <= k_cnt + 7'd1;
                    end else begin
                        drain_cnt <= 3'd0;
                        state     <= S_DRAIN_ACC;
                    end
                end

                S_DRAIN_ACC: begin
                    if (drain_cnt < 3'd5) begin
                        drain_cnt <= drain_cnt + 3'd1;
                    end else begin
                        wb_row <= 2'd0;
                        state  <= S_WRITEBACK;
                    end
                end

                S_WRITEBACK: begin
                    if (wb_row < 2'd3) begin
                        wb_row     <= wb_row + 2'd1;
                        c_row_addr <= c_row_addr + {5'd0, n_tiles};
                    end else begin
                        wb_row <= 2'd0;
                        if (is_last_tile) begin
                            state <= S_IDLE;
                        end else begin
                            state <= S_TILE_INIT;
                            if (!is_last_tj) begin
                                tj     <= tj + 5'd1;
                                base_b <= base_b + {3'd0, k_len};
                            end else begin
                                tj        <= 5'd0;
                                ti        <= ti + 5'd1;
                                base_b    <= 10'd0;
                                base_a    <= base_a + {3'd0, k_len};
                                c_ti_base <= c_ti_base + {3'd0, n_tiles, 2'b00};
                            end
                        end
                    end
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
