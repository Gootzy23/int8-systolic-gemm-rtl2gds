`timescale 1ns/1ps

// 4-PE (1x4 output-parallel) GEMM compute core with multiplier-free AGU.
// Cycle count: 4 x T x (K + 2), where T = m_tiles x n_tiles.
module gemm_core_4pe (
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
    localparam [1:0] S_IDLE        = 2'd0;
    localparam [1:0] S_PASS_INIT   = 2'd1;
    localparam [1:0] S_STREAM_FEED = 2'd2;
    localparam [1:0] S_WRITEBACK   = 2'd3;

    reg [1:0] state;
    reg [4:0] ti;
    reg [4:0] tj;
    reg [9:0] base_a;
    reg [9:0] base_b;
    reg [9:0] c_ti_base;
    reg [9:0] c_row_addr;
    reg [1:0] row_idx;
    reg [6:0] k_cnt;

    wire               acc_clr;
    wire               is_last_ti;
    wire               is_last_tj;
    wire               is_last_tile;
    wire               feed_rd_en;
    wire [6:0]         k_rd_idx;
    wire               inj_valid;
    wire signed [7:0]  a_byte_sel;
    wire signed [7:0]  pe_a_in;
    wire [3:0]         pe_mac_en;
    wire signed [31:0] pe_acc [0:3];

    assign acc_clr      = (state == S_PASS_INIT);
    assign is_last_ti   = ((ti + 5'd1) == m_tiles);
    assign is_last_tj   = ((tj + 5'd1) == n_tiles);
    assign is_last_tile = is_last_ti && is_last_tj;

    assign feed_rd_en = (state == S_STREAM_FEED) && (k_cnt < k_len);
    assign k_rd_idx   = feed_rd_en ? k_cnt : 7'd0;
    assign inj_valid  = (state == S_STREAM_FEED) & feed_valid;

    assign a_byte_sel = (row_idx == 2'd0) ? $signed(rdata_a[7:0])   :
                        (row_idx == 2'd1) ? $signed(rdata_a[15:8])  :
                        (row_idx == 2'd2) ? $signed(rdata_a[23:16]) :
                                            $signed(rdata_a[31:24]);

    assign pe_a_in = inj_valid ? a_byte_sel : 8'sd0;

    genvar j;
    generate
        for (j = 0; j < 4; j = j + 1) begin : g_pe
            wire signed [7:0] b_lane;

            assign b_lane = inj_valid ? $signed(rdata_b[(j << 3) +: 8]) : 8'sd0;

            pe_mac u_pe (
                .clk     (clk),
                .rst_n   (rst_n),
                .acc_clr (acc_clr),
                .a_in    (pe_a_in),
                .b_in    (b_lane),
                .va_in   (inj_valid),
                .vb_in   (inj_valid),
                .a_out   (),
                .b_out   (),
                .va_out  (),
                .vb_out  (),
                .acc_out (pe_acc[j]),
                .mac_en  (pe_mac_en[j])
            );
        end
    endgenerate

    assign re_a      = (state == S_PASS_INIT) || feed_rd_en;
    assign re_b      = re_a;
    assign addr_a    = base_a + {3'd0, k_rd_idx};
    assign addr_b    = base_b + {3'd0, k_rd_idx};
    assign wb_c_addr = c_row_addr;
    assign wb_tj     = tj[3:0];
    assign lane_we   = (state == S_WRITEBACK) ? 4'b1111 : 4'b0000;
    assign wb_acc    = {pe_acc[3], pe_acc[2], pe_acc[1], pe_acc[0]};
    assign wb_last   = (state == S_WRITEBACK) && (row_idx == 2'd3) && is_last_tile;
    assign mac_inc   = {4'd0, pe_mac_en[0]} + {4'd0, pe_mac_en[1]} +
                       {4'd0, pe_mac_en[2]} + {4'd0, pe_mac_en[3]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            ti         <= 5'd0;
            tj         <= 5'd0;
            base_a     <= 10'd0;
            base_b     <= 10'd0;
            c_ti_base  <= 10'd0;
            c_row_addr <= 10'd0;
            row_idx    <= 2'd0;
            k_cnt      <= 7'd0;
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
                        row_idx    <= 2'd0;
                        k_cnt      <= 7'd0;
                        state      <= S_PASS_INIT;
                    end
                end

                S_PASS_INIT: begin
                    if (row_idx == 2'd0) begin
                        c_row_addr <= c_ti_base + {5'd0, tj};
                    end
                    k_cnt <= 7'd1;
                    state <= S_STREAM_FEED;
                end

                S_STREAM_FEED: begin
                    if (k_cnt < k_len) begin
                        k_cnt <= k_cnt + 7'd1;
                    end else begin
                        state <= S_WRITEBACK;
                    end
                end

                S_WRITEBACK: begin
                    if (row_idx < 2'd3) begin
                        row_idx    <= row_idx + 2'd1;
                        c_row_addr <= c_row_addr + {5'd0, n_tiles};
                        state      <= S_PASS_INIT;
                    end else begin
                        row_idx <= 2'd0;
                        if (is_last_tile) begin
                            state <= S_IDLE;
                        end else begin
                            state <= S_PASS_INIT;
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
