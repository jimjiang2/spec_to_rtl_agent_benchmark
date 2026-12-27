`timescale 1ns/1ps

module spi_slave_reg #(
    parameter int CPOL      = 0,
    parameter int CPHA      = 0,
    parameter int N_BYTES   = 1,
    parameter int REG_DEPTH = 256
) (
    input  logic rst_n,
    input  logic spi_sclk,
    input  logic spi_cs_n,
    input  logic spi_mosi,
    output logic spi_miso
);

    localparam int WORD_BITS = 8 * N_BYTES;
    localparam int ADDR_BITS = (REG_DEPTH > 1) ? $clog2(REG_DEPTH) : 1;

    // Unified sampling clock:
    //   Mode 0 (0,0) & Mode 3 (1,1): sample MOSI on posedge spi_sclk, drive MISO on negedge spi_sclk
    //   Mode 1 (0,1) & Mode 2 (1,0): sample MOSI on negedge spi_sclk, drive MISO on posedge spi_sclk
    wire sample_clk = (CPOL == CPHA) ? spi_sclk : ~spi_sclk;

    // Frame reset active whenever global rst_n==0 OR chip-select deasserted (spi_cs_n==1)
    wire frame_rst_n = rst_n && !spi_cs_n;

    typedef enum logic [1:0] {
        ST_ADDR  = 2'd0,
        ST_OP    = 2'd1,
        ST_WRITE = 2'd2,
        ST_READ  = 2'd3
    } state_t;

    state_t               state;
    logic                 op_nop;
    logic [15:0]          bit_cnt;
    logic [WORD_BITS-1:0] rx_shift;
    logic [7:0]           op_shift;
    logic [ADDR_BITS-1:0] cur_addr;

    // Internal Register Bank (cleared ONLY on rst_n, persists across spi_cs_n frames)
    logic [WORD_BITS-1:0] reg_mem [0:REG_DEPTH-1];

    // MISO output shift registers (updated on negedge sample_clk)
    logic [WORD_BITS-1:0] tx_shift;
    logic                 miso_r;

    assign spi_miso = (!spi_cs_n && state == ST_READ) ? miso_r : 1'b0;

    // Next-bit combinational assemblies for final bit of each field
    wire [WORD_BITS-1:0] next_word = (WORD_BITS == 1) ? spi_mosi : {rx_shift[WORD_BITS-2:0], spi_mosi};
    wire [7:0]           next_op   = {op_shift[6:0], spi_mosi};

    // -------------------------------------------------------------------------
    // Register Bank Write (clocked directly on posedge sample_clk, async rst_n)
    // -------------------------------------------------------------------------
    always_ff @(posedge sample_clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < REG_DEPTH; i++) begin
                reg_mem[i] <= '0;
            end
        end else if (!spi_cs_n && state == ST_WRITE && !op_nop && (bit_cnt == (WORD_BITS - 1))) begin
            reg_mem[cur_addr] <= next_word;
        end
    end

    // -------------------------------------------------------------------------
    // Frame FSM & Receive Shifter (posedge sample_clk, async frame_rst_n)
    // -------------------------------------------------------------------------
    always_ff @(posedge sample_clk or negedge frame_rst_n) begin
        if (!frame_rst_n) begin
            state    <= ST_ADDR;
            op_nop   <= 1'b0;
            bit_cnt  <= 16'd0;
            rx_shift <= '0;
            op_shift <= 8'd0;
            cur_addr <= '0;
        end else begin
            case (state)
                ST_ADDR: begin
                    rx_shift <= next_word;
                    if (bit_cnt == (WORD_BITS - 1)) begin
                        cur_addr <= next_word[ADDR_BITS-1:0];
                        bit_cnt  <= 16'd0;
                        state    <= ST_OP;
                    end else begin
                        bit_cnt <= bit_cnt + 16'd1;
                    end
                end

                ST_OP: begin
                    op_shift <= next_op;
                    if (bit_cnt == 16'd7) begin
                        bit_cnt <= 16'd0;
                        if (next_op == 8'h00) begin
                            op_nop <= 1'b0;
                            state  <= ST_WRITE;
                        end else if (next_op == 8'h01) begin
                            op_nop <= 1'b0;
                            state  <= ST_READ;
                        end else begin
                            op_nop <= 1'b1;
                            state  <= ST_WRITE; // Stay in sink state with op_nop=1
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 16'd1;
                    end
                end

                ST_WRITE: begin
                    rx_shift <= next_word;
                    if (bit_cnt == (WORD_BITS - 1)) begin
                        bit_cnt <= 16'd0;
                        if (!op_nop) begin
                            cur_addr <= cur_addr + {{(ADDR_BITS-1){1'b0}}, 1'b1};
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 16'd1;
                    end
                end

                ST_READ: begin
                    // Master just sampled bit (WORD_BITS - 1 - bit_cnt) on this edge
                    if (bit_cnt == (WORD_BITS - 1)) begin
                        bit_cnt  <= 16'd0;
                        cur_addr <= cur_addr + {{(ADDR_BITS-1){1'b0}}, 1'b1};
                    end else begin
                        bit_cnt <= bit_cnt + 16'd1;
                    end
                end

                default: state <= ST_ADDR;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Transmit Shifter (negedge sample_clk, async frame_rst_n)
    // Fires 1/2 SCLK after op[0] sample and 1/2 SCLK before each data sample!
    // -------------------------------------------------------------------------
    wire [WORD_BITS-1:0] cur_rd_word = reg_mem[cur_addr];

    always_ff @(negedge sample_clk or negedge frame_rst_n) begin
        if (!frame_rst_n) begin
            tx_shift <= '0;
            miso_r   <= 1'b0;
        end else if (state == ST_READ) begin
            if (bit_cnt == 16'd0) begin
                miso_r   <= cur_rd_word[WORD_BITS-1];
                tx_shift <= {cur_rd_word[WORD_BITS-2:0], 1'b0};
            end else begin
                miso_r   <= tx_shift[WORD_BITS-1];
                tx_shift <= {tx_shift[WORD_BITS-2:0], 1'b0};
            end
        end else begin
            miso_r <= 1'b0;
        end
    end

endmodule
