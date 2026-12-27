`timescale 1ns/1ps

module async_pkt_fifo #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_WIDTH = 6
) (
    input  logic                    s_clk,
    input  logic                    s_rst_n,
    input  logic                    s_axis_tvalid,
    output logic                    s_axis_tready,
    input  logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input  logic [DATA_WIDTH/8-1:0] s_axis_tkeep,
    input  logic                    s_axis_tlast,
    input  logic                    s_axis_tuser_err,
    input  logic                    drop_on_overflow,
    output logic [15:0]             drop_err_cnt,
    output logic [15:0]             drop_ovf_cnt,
    output logic [ADDR_WIDTH:0]     s_fifo_level,

    input  logic                    m_clk,
    input  logic                    m_rst_n,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,
    output logic [DATA_WIDTH-1:0]   m_axis_tdata,
    output logic [DATA_WIDTH/8-1:0] m_axis_tkeep,
    output logic                    m_axis_tlast,
    output logic [ADDR_WIDTH:0]     m_fifo_level
);

    localparam int KEEP_WIDTH = DATA_WIDTH / 8;
    localparam int DEPTH      = 1 << ADDR_WIDTH;
    localparam int ENTRY_W    = DATA_WIDTH + KEEP_WIDTH + 1; // {tlast, tkeep, tdata}

    function automatic logic [ADDR_WIDTH:0] bin2gray(input logic [ADDR_WIDTH:0] b);
        bin2gray = (b >> 1) ^ b;
    endfunction

    function automatic logic [ADDR_WIDTH:0] gray2bin(input logic [ADDR_WIDTH:0] g);
        logic [ADDR_WIDTH:0] b;
        b[ADDR_WIDTH] = g[ADDR_WIDTH];
        for (int i = ADDR_WIDTH - 1; i >= 0; i--) begin
            b[i] = b[i + 1] ^ g[i];
        end
        gray2bin = b;
    endfunction

    // Dual-port memory storage
    logic [ENTRY_W-1:0] mem [0:DEPTH-1];

    // -------------------------------------------------------------------------
    // Write (s_clk) Domain Signals
    // -------------------------------------------------------------------------
    logic [ADDR_WIDTH:0] wr_spec_bin;
    logic [ADDR_WIDTH:0] wr_commit_bin;
    logic                pkt_err_sticky;
    logic                pkt_ovf_sticky;
    logic [15:0]         drop_err_r;
    logic [15:0]         drop_ovf_r;

    // CDC: rd_ptr_gray (m_clk) -> 2-FF sync into s_clk
    logic [ADDR_WIDTH:0] rd_ptr_gray;
    logic [ADDR_WIDTH:0] rd_gray_s1, rd_gray_s2;
    wire  [ADDR_WIDTH:0] rd_ptr_sync_bin = gray2bin(rd_gray_s2);

    // CDC: Req/Ack toggle handshake to safely transfer multi-beat wr_commit_bin -> m_clk
    logic                cdc_req_tog;
    logic [ADDR_WIDTH:0] cdc_commit_payload;
    logic                cdc_ack_tog;
    logic                cdc_ack_s1, cdc_ack_s2;

    wire cdc_in_flight = (cdc_req_tog != cdc_ack_s2);

    wire [ADDR_WIDTH:0] s_occ = wr_spec_bin - rd_ptr_sync_bin;
    wire s_full = (s_occ >= DEPTH[ADDR_WIDTH:0]);

    assign s_fifo_level = s_occ;
    assign drop_err_cnt = drop_err_r;
    assign drop_ovf_cnt = drop_ovf_r;

    // Ready logic:
    //  - 0 during reset
    //  - 1 if drop_on_overflow==1 OR already sinking an errored/overflowed packet
    //  - otherwise !s_full
    assign s_axis_tready = s_rst_n && (drop_on_overflow || pkt_err_sticky || pkt_ovf_sticky || !s_full);

    wire s_hs = s_axis_tvalid && s_axis_tready;

    // Synchronize rd_ptr_gray and cdc_ack_tog into s_clk
    always_ff @(posedge s_clk or negedge s_rst_n) begin
        if (!s_rst_n) begin
            rd_gray_s1 <= '0;
            rd_gray_s2 <= '0;
            cdc_ack_s1 <= 1'b0;
            cdc_ack_s2 <= 1'b0;
        end else begin
            rd_gray_s1 <= rd_ptr_gray;
            rd_gray_s2 <= rd_gray_s1;
            cdc_ack_s1 <= cdc_ack_tog;
            cdc_ack_s2 <= cdc_ack_s1;
        end
    end

    // Write pointer, Store-and-Forward commit, atomic rollback, and CDC req launch
    always_ff @(posedge s_clk or negedge s_rst_n) begin
        if (!s_rst_n) begin
            wr_spec_bin        <= '0;
            wr_commit_bin      <= '0;
            pkt_err_sticky     <= 1'b0;
            pkt_ovf_sticky     <= 1'b0;
            drop_err_r         <= 16'd0;
            drop_ovf_r         <= 16'd0;
            cdc_req_tog        <= 1'b0;
            cdc_commit_payload <= '0;
        end else begin
            logic [ADDR_WIDTH:0] next_commit_bin;
            next_commit_bin = wr_commit_bin;

            if (s_hs) begin
                logic beat_err;
                logic beat_ovf;
                beat_err = pkt_err_sticky || s_axis_tuser_err;
                beat_ovf = pkt_ovf_sticky || s_full;

                if (!beat_err && !beat_ovf) begin
                    mem[wr_spec_bin[ADDR_WIDTH-1:0]] <= {s_axis_tlast, s_axis_tkeep, s_axis_tdata};
                end

                if (s_axis_tlast) begin
                    if (beat_err) begin
                        // Atomic rollback on error (takes priority over overflow)
                        wr_spec_bin    <= wr_commit_bin;
                        drop_err_r     <= drop_err_r + 16'd1;
                    end else if (beat_ovf) begin
                        // Atomic rollback on overflow
                        wr_spec_bin    <= wr_commit_bin;
                        drop_ovf_r     <= drop_ovf_r + 16'd1;
                    end else begin
                        // Clean packet commit!
                        next_commit_bin = wr_spec_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
                        wr_spec_bin    <= next_commit_bin;
                        wr_commit_bin  <= next_commit_bin;
                    end
                    pkt_err_sticky <= 1'b0;
                    pkt_ovf_sticky <= 1'b0;
                end else begin
                    if (beat_err) begin
                        pkt_err_sticky <= 1'b1;
                    end else if (beat_ovf) begin
                        pkt_ovf_sticky <= 1'b1;
                    end else begin
                        wr_spec_bin <= wr_spec_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
                    end
                end
            end

            // Launch safe Req/Ack CDC transfer whenever committed pointer moved and channel idle
            if (!cdc_in_flight && (next_commit_bin != cdc_commit_payload)) begin
                cdc_commit_payload <= next_commit_bin;
                cdc_req_tog        <= ~cdc_req_tog;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Read (m_clk) Domain Signals
    // -------------------------------------------------------------------------
    logic                cdc_req_m1, cdc_req_m2, cdc_req_m3;
    logic [ADDR_WIDTH:0] wr_commit_m_bin;

    logic [ADDR_WIDTH:0] rd_ptr_bin;       // RAM read pointer (beats fetched from RAM)
    logic [ADDR_WIDTH:0] rd_out_bin;       // Beats actually consumed by m_axis handshake
    logic                out_valid_r;
    logic [ENTRY_W-1:0]  out_data_r;

    // Synchronize cdc_req_tog into m_clk and capture stable cdc_commit_payload
    always_ff @(posedge m_clk or negedge m_rst_n) begin
        if (!m_rst_n) begin
            cdc_req_m1      <= 1'b0;
            cdc_req_m2      <= 1'b0;
            cdc_req_m3      <= 1'b0;
            cdc_ack_tog     <= 1'b0;
            wr_commit_m_bin <= '0;
        end else begin
            cdc_req_m1 <= cdc_req_tog;
            cdc_req_m2 <= cdc_req_m1;
            cdc_req_m3 <= cdc_req_m2;
            if (cdc_req_m2 != cdc_req_m3) begin
                wr_commit_m_bin <= cdc_commit_payload;
                cdc_ack_tog     <= cdc_req_m2;
            end
        end
    end

    wire ram_has_data = (rd_ptr_bin != wr_commit_m_bin);
    wire m_hs         = out_valid_r && m_axis_tready;
    wire can_fetch    = ram_has_data && (!out_valid_r || m_axis_tready);

    // Registered output stage guarantees strict AXI-Stream stability under backpressure
    always_ff @(posedge m_clk or negedge m_rst_n) begin
        if (!m_rst_n) begin
            rd_ptr_bin  <= '0;
            rd_out_bin  <= '0;
            rd_ptr_gray <= '0;
            out_valid_r <= 1'b0;
            out_data_r  <= '0;
        end else begin
            if (can_fetch) begin
                out_data_r  <= mem[rd_ptr_bin[ADDR_WIDTH-1:0]];
                out_valid_r <= 1'b1;
                rd_ptr_bin  <= rd_ptr_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
            end else if (m_hs) begin
                out_valid_r <= 1'b0;
            end

            // Advance Gray-coded consumed pointer ONLY when beat actually exits m_axis
            // (so s_clk never overwrites RAM slot while out_data_r is holding or reading!)
            if (m_hs) begin
                logic [ADDR_WIDTH:0] next_out;
                next_out     = rd_out_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
                rd_out_bin  <= next_out;
                rd_ptr_gray <= bin2gray(next_out);
            end
        end
    end

    assign m_axis_tvalid = out_valid_r;
    assign m_axis_tdata  = out_data_r[DATA_WIDTH-1:0];
    assign m_axis_tkeep  = out_data_r[DATA_WIDTH +: KEEP_WIDTH];
    assign m_axis_tlast  = out_data_r[ENTRY_W-1];
    assign m_fifo_level  = wr_commit_m_bin - rd_out_bin;

endmodule
