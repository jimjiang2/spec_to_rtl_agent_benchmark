`timescale 1ns/1ps

module sg_axi4_dma (
    input  logic        clk,
    input  logic        rst_n,
    // APB4 Slave CSR
    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [7:0]  paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    input  logic [2:0]  pprot,
    output logic        pready,
    output logic [31:0] prdata,
    output logic        pslverr,
    // Full AXI4 Master
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    // Interrupt
    output logic        irq
);

    wire _unused_pprot = &{1'b0, pprot};
    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    wire apb_wr = psel && penable && pwrite;

    // -------------------------------------------------------------------------
    // Global & Per-Channel CSR State
    // -------------------------------------------------------------------------
    logic        glb_dma_en;
    logic [7:0]  reg_int_en;
    logic [7:0]  reg_int_stat; // [3:0] DONE, [7:4] ERR

    logic [3:0]  ch_busy;
    logic [3:0]  ch_abort_pend;
    logic [3:0]  ch_need_desc; // 1 = must fetch descriptor at ch_desc_ptr[c]
    logic [31:0] ch_desc_ptr   [0:3];
    logic [3:0]  ch_weight     [0:3];
    logic [31:0] ch_xfer_bytes [0:3];

    // Active descriptor context per channel
    logic [31:0] ch_cur_src    [0:3];
    logic [31:0] ch_cur_dst    [0:3];
    logic [15:0] ch_rem_bytes  [0:3];
    logic [3:0]  ch_max_burst  [0:3];
    logic        ch_irq_desc   [0:3];
    logic [31:0] ch_next_desc  [0:3];

    assign irq = |(reg_int_stat & reg_int_en);

    // -------------------------------------------------------------------------
    // 64-byte Staging Buffer (supports up to 60B chunks with arbitrary byte alignment)
    // -------------------------------------------------------------------------
    logic [7:0] byte_buf [0:63];

    // -------------------------------------------------------------------------
    // Engine FSM & Registered AXI4 Master Outputs
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        S_ARB         = 4'd0,
        S_DESC_AR     = 4'd1,
        S_DESC_R      = 4'd2,
        S_DESC_CHECK  = 4'd3,
        S_CHUNK_PREP  = 4'd4,
        S_RD_AR       = 4'd5,
        S_RD_R        = 4'd6,
        S_WR_PREP     = 4'd7,
        S_WR_AW       = 4'd8,
        S_WR_W        = 4'd9,
        S_WR_B        = 4'd10,
        S_CHUNK_DONE  = 4'd11
    } state_t;

    state_t      state;
    logic [1:0]  cur_ch;
    logic [1:0]  rr_ptr;      // Next channel index to inspect first
    logic [3:0]  wrr_rem;     // Remaining chunks in current WRR quantum

    // Descriptor fetch staging
    logic [1:0]  desc_beat;
    logic [31:0] desc_words [0:3];
    logic        err_flag;

    // Chunk transfer state
    logic [31:0] chunk_src_start;
    logic [31:0] chunk_dst_start;
    logic [6:0]  chunk_bytes;       // 1..60 bytes
    logic [31:0] rd_word_cur;
    logic [31:0] rd_word_end;       // inclusive word-aligned last word
    logic [4:0]  rd_burst_beats;
    logic [4:0]  rd_beat_idx;

    logic [31:0] wr_word_cur;
    logic [31:0] wr_word_end;       // inclusive word-aligned last word
    logic [4:0]  wr_burst_beats;
    logic [4:0]  wr_beat_idx;

    // AXI4 output registers
    logic [31:0] awaddr_r;
    logic [7:0]  awlen_r;
    logic        awvalid_r;
    logic [31:0] wdata_r;
    logic [3:0]  wstrb_r;
    logic        wlast_r;
    logic        wvalid_r;
    logic        bready_r;
    logic [31:0] araddr_r;
    logic [7:0]  arlen_r;
    logic        arvalid_r;
    logic        rready_r;

    assign m_axi_awaddr  = awaddr_r;
    assign m_axi_awlen   = awlen_r;
    assign m_axi_awsize  = 3'b010;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awvalid = awvalid_r;
    assign m_axi_wdata   = wdata_r;
    assign m_axi_wstrb   = wstrb_r;
    assign m_axi_wlast   = wlast_r;
    assign m_axi_wvalid  = wvalid_r;
    assign m_axi_bready  = bready_r;
    assign m_axi_araddr  = araddr_r;
    assign m_axi_arlen   = arlen_r;
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arvalid = arvalid_r;
    assign m_axi_rready  = rready_r;

    // Helper: compute max AXI4 burst beats from word-aligned addr, remaining words, and max_burst (0..15)
    // Strictly clamps to 4KB (0x1000) boundary!
    function automatic logic [4:0] calc_burst_beats(
        input logic [31:0] word_addr,
        input logic [31:0] word_end,
        input logic [3:0]  max_b
    );
        logic [31:0] words_rem;
        logic [11:0] bytes_to_4kb;
        logic [10:0] words_to_4kb;
        logic [31:0] lim_max;
        logic [31:0] chosen;
        words_rem    = ((word_end - word_addr) >> 2) + 32'd1;
        bytes_to_4kb = 12'd0 - word_addr[11:0]; // 0 -> 4096 when aligned!
        words_to_4kb = (word_addr[11:0] == 12'd0) ? 11'd1024 : {1'b0, bytes_to_4kb[11:2]};
        lim_max      = {27'd0, {1'b0, max_b} + 5'd1};
        chosen       = words_rem;
        if (chosen > {21'd0, words_to_4kb}) chosen = {21'd0, words_to_4kb};
        if (chosen > lim_max)               chosen = lim_max;
        calc_burst_beats = chosen[4:0];
    endfunction

    // Helper: build write beat (wdata, wstrb) for word address `w_addr` from byte_buf[0..chunk_bytes-1]
    function automatic logic [35:0] build_wr_beat(
        input logic [31:0] w_addr,
        input logic [31:0] dst_start,
        input logic [6:0]  nbytes
    );
        logic [31:0] wd;
        logic [3:0]  ws;
        logic [31:0] b_addr;
        logic [31:0] rel_idx;
        wd = 32'd0;
        ws = 4'd0;
        for (int b = 0; b < 4; b++) begin
            b_addr = w_addr + b;
            if ((b_addr >= dst_start) && (b_addr < (dst_start + {25'd0, nbytes}))) begin
                rel_idx = b_addr - dst_start;
                ws[b] = 1'b1;
                wd[8*b +: 8] = byte_buf[rel_idx[5:0]];
            end
        end
        build_wr_beat = {ws, wd};
    endfunction

    // Round-robin channel picker
    logic       arb_found;
    logic [1:0] arb_sel;
    always_comb begin
        arb_found = 1'b0;
        arb_sel   = rr_ptr;
        for (int k = 0; k < 4; k++) begin
            logic [1:0] cand;
            cand = rr_ptr + k[1:0];
            if (!arb_found && ch_busy[cand] && !ch_abort_pend[cand]) begin
                arb_found = 1'b1;
                arb_sel   = cand;
            end
        end
    end

    // Effective chunk size calculation
    function automatic logic [6:0] calc_chunk_bytes(
        input logic [15:0] rem_b,
        input logic [3:0]  max_b
    );
        logic [15:0] burst_bytes;
        logic [15:0] cap;
        burst_bytes = ({12'd0, max_b} + 16'd1) << 2; // 4..64
        cap = (burst_bytes > 16'd60) ? 16'd60 : burst_bytes;
        if (rem_b < cap) calc_chunk_bytes = rem_b[6:0];
        else             calc_chunk_bytes = cap[6:0];
    endfunction

    // -------------------------------------------------------------------------
    // Main Sequential Logic (CSR + DMA Engine)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            glb_dma_en    <= 1'b0;
            reg_int_en    <= 8'd0;
            reg_int_stat  <= 8'd0;
            ch_busy       <= 4'd0;
            ch_abort_pend <= 4'd0;
            ch_need_desc  <= 4'd0;
            for (int c = 0; c < 4; c++) begin
                ch_desc_ptr[c]   <= 32'd0;
                ch_weight[c]     <= 4'd1;
                ch_xfer_bytes[c] <= 32'd0;
                ch_cur_src[c]    <= 32'd0;
                ch_cur_dst[c]    <= 32'd0;
                ch_rem_bytes[c]  <= 16'd0;
                ch_max_burst[c]  <= 4'd0;
                ch_irq_desc[c]   <= 1'b0;
                ch_next_desc[c]  <= 32'd0;
            end
            for (int i = 0; i < 64; i++) byte_buf[i] <= 8'd0;

            state           <= S_ARB;
            cur_ch          <= 2'd0;
            rr_ptr          <= 2'd0;
            wrr_rem         <= 4'd0;
            desc_beat       <= 2'd0;
            err_flag        <= 1'b0;
            chunk_src_start <= 32'd0;
            chunk_dst_start <= 32'd0;
            chunk_bytes     <= 7'd0;
            rd_word_cur     <= 32'd0;
            rd_word_end     <= 32'd0;
            rd_burst_beats  <= 5'd0;
            rd_beat_idx     <= 5'd0;
            wr_word_cur     <= 32'd0;
            wr_word_end     <= 32'd0;
            wr_burst_beats  <= 5'd0;
            wr_beat_idx     <= 5'd0;

            awaddr_r        <= 32'd0;
            awlen_r         <= 8'd0;
            awvalid_r       <= 1'b0;
            wdata_r         <= 32'd0;
            wstrb_r         <= 4'd0;
            wlast_r         <= 1'b0;
            wvalid_r        <= 1'b0;
            bready_r        <= 1'b0;
            araddr_r        <= 32'd0;
            arlen_r         <= 8'd0;
            arvalid_r       <= 1'b0;
            rready_r        <= 1'b0;
        end else begin
            // 1. APB4 CSR Writes (applied first; HW sets below take priority!)
            if (apb_wr) begin
                case (paddr)
                    8'h00: if (pstrb[0]) glb_dma_en <= pwdata[0];
                    8'h04: if (pstrb[0]) reg_int_en <= pwdata[7:0];
                    8'h08: if (pstrb[0]) reg_int_stat <= reg_int_stat & ~pwdata[7:0];
                    default: begin
                        if (paddr >= 8'h20 && paddr < 8'h60) begin
                            logic [1:0] c_idx;
                            logic [3:0] c_off;
                            c_idx = paddr[5:4] - 2'd2;
                            c_off = paddr[3:0];
                            if (c_off == 4'h0) begin
                                if (pstrb[0]) ch_desc_ptr[c_idx][7:0]   <= pwdata[7:0];
                                if (pstrb[1]) ch_desc_ptr[c_idx][15:8]  <= pwdata[15:8];
                                if (pstrb[2]) ch_desc_ptr[c_idx][23:16] <= pwdata[23:16];
                                if (pstrb[3]) ch_desc_ptr[c_idx][31:24] <= pwdata[31:24];
                            end else if (c_off == 4'h4 && pstrb[0]) begin
                                ch_weight[c_idx] <= (pwdata[7:4] == 4'd0) ? 4'd1 : pwdata[7:4];
                                if (pwdata[1] && ch_busy[c_idx]) begin
                                    ch_abort_pend[c_idx] <= 1'b1;
                                end else if (pwdata[0] && glb_dma_en && !ch_busy[c_idx]) begin
                                    ch_busy[c_idx]       <= 1'b1;
                                    ch_abort_pend[c_idx] <= 1'b0;
                                    ch_need_desc[c_idx]  <= 1'b1;
                                    ch_xfer_bytes[c_idx] <= 32'd0;
                                end
                            end
                        end
                    end
                endcase
            end

            // Immediately retire any queued (non-active) channel that has abort pending
            for (int c = 0; c < 4; c++) begin
                if (ch_busy[c] && ch_abort_pend[c] && !(state != S_ARB && cur_ch == c[1:0])) begin
                    ch_busy[c]       <= 1'b0;
                    ch_abort_pend[c] <= 1'b0;
                    ch_need_desc[c]  <= 1'b0;
                end
            end

            // 2. DMA Engine FSM
            case (state)
                S_ARB: begin
                    awvalid_r <= 1'b0;
                    wvalid_r  <= 1'b0;
                    bready_r  <= 1'b0;
                    arvalid_r <= 1'b0;
                    rready_r  <= 1'b0;
                    if (glb_dma_en && arb_found) begin
                        cur_ch   <= arb_sel;
                        wrr_rem  <= (ch_weight[arb_sel] == 4'd0) ? 4'd1 : ch_weight[arb_sel];
                        err_flag <= 1'b0;
                        if (ch_need_desc[arb_sel]) begin
                            araddr_r  <= {ch_desc_ptr[arb_sel][31:2], 2'b00};
                            arlen_r   <= 8'd3;
                            arvalid_r <= 1'b1;
                            desc_beat <= 2'd0;
                            state     <= S_DESC_AR;
                        end else begin
                            state <= S_CHUNK_PREP;
                        end
                    end
                end

                // ---- Fetch 4-word (16B) Descriptor ----
                S_DESC_AR: begin
                    if (arvalid_r && m_axi_arready) begin
                        arvalid_r <= 1'b0;
                        rready_r  <= 1'b1;
                        desc_beat <= 2'd0;
                        state     <= S_DESC_R;
                    end
                end

                S_DESC_R: begin
                    if (rready_r && m_axi_rvalid) begin
                        desc_words[desc_beat] <= m_axi_rdata;
                        if (m_axi_rresp != 2'b00) err_flag <= 1'b1;
                        if (m_axi_rlast || desc_beat == 2'd3) begin
                            rready_r <= 1'b0;
                            state    <= S_DESC_CHECK;
                        end else begin
                            desc_beat <= desc_beat + 2'd1;
                        end
                    end
                end

                S_DESC_CHECK: begin
                    if (err_flag) begin
                        ch_busy[cur_ch]       <= 1'b0;
                        ch_abort_pend[cur_ch] <= 1'b0;
                        ch_need_desc[cur_ch]  <= 1'b0;
                        reg_int_stat[4 + cur_ch] <= 1'b1;
                        rr_ptr <= cur_ch + 2'd1;
                        state  <= S_ARB;
                    end else if (ch_abort_pend[cur_ch]) begin
                        ch_busy[cur_ch]       <= 1'b0;
                        ch_abort_pend[cur_ch] <= 1'b0;
                        ch_need_desc[cur_ch]  <= 1'b0;
                        rr_ptr <= cur_ch + 2'd1;
                        state  <= S_ARB;
                    end else begin
                        ch_cur_src[cur_ch]   <= desc_words[0];
                        ch_cur_dst[cur_ch]   <= desc_words[1];
                        ch_rem_bytes[cur_ch] <= desc_words[2][15:0];
                        ch_max_burst[cur_ch] <= desc_words[2][19:16];
                        ch_irq_desc[cur_ch]  <= desc_words[2][31];
                        ch_next_desc[cur_ch] <= desc_words[3];
                        ch_need_desc[cur_ch] <= 1'b0;

                        if (desc_words[2][15:0] == 16'd0) begin
                            // 0-byte empty descriptor: skip straight to next descriptor or finish
                            if (desc_words[2][31] || desc_words[3] == 32'd0) begin
                                reg_int_stat[cur_ch] <= 1'b1;
                            end
                            if (desc_words[3] == 32'd0) begin
                                ch_busy[cur_ch] <= 1'b0;
                                rr_ptr          <= cur_ch + 2'd1;
                                state           <= S_ARB;
                            end else begin
                                ch_desc_ptr[cur_ch]  <= desc_words[3];
                                ch_need_desc[cur_ch] <= 1'b1;
                                rr_ptr               <= cur_ch + 2'd1;
                                state                <= S_ARB;
                            end
                        end else begin
                            state <= S_CHUNK_PREP;
                        end
                    end
                end

                // ---- Prepare Next Data Chunk Read ----
                S_CHUNK_PREP: begin
                    if (ch_abort_pend[cur_ch]) begin
                        ch_busy[cur_ch]       <= 1'b0;
                        ch_abort_pend[cur_ch] <= 1'b0;
                        rr_ptr                <= cur_ch + 2'd1;
                        state                 <= S_ARB;
                    end else begin
                        logic [6:0]  cbytes;
                        logic [31:0] s_start, s_wstart, s_wend;
                        logic [4:0]  beats;
                        cbytes   = calc_chunk_bytes(ch_rem_bytes[cur_ch], ch_max_burst[cur_ch]);
                        s_start  = ch_cur_src[cur_ch];
                        s_wstart = {s_start[31:2], 2'b00};
                        s_wend   = {(s_start + {25'd0, cbytes} - 32'd1) & 32'hFFFF_FFFC};
                        beats    = calc_burst_beats(s_wstart, s_wend, ch_max_burst[cur_ch]);

                        chunk_src_start <= s_start;
                        chunk_dst_start <= ch_cur_dst[cur_ch];
                        chunk_bytes     <= cbytes;
                        rd_word_cur     <= s_wstart;
                        rd_word_end     <= s_wend;
                        rd_burst_beats  <= beats;
                        rd_beat_idx     <= 5'd0;
                        err_flag        <= 1'b0;

                        araddr_r        <= s_wstart;
                        arlen_r         <= {3'd0, beats - 5'd1};
                        arvalid_r       <= 1'b1;
                        state           <= S_RD_AR;
                    end
                end

                S_RD_AR: begin
                    if (arvalid_r && m_axi_arready) begin
                        arvalid_r   <= 1'b0;
                        rready_r    <= 1'b1;
                        rd_beat_idx <= 5'd0;
                        state       <= S_RD_R;
                    end
                end

                S_RD_R: begin
                    if (rready_r && m_axi_rvalid) begin
                        logic [31:0] beat_waddr;
                        logic        burst_err;
                        beat_waddr = rd_word_cur + {25'd0, rd_beat_idx, 2'b00};
                        burst_err  = err_flag || (m_axi_rresp != 2'b00);
                        if (m_axi_rresp != 2'b00) err_flag <= 1'b1;

                        // Extract valid bytes belonging to [chunk_src_start, chunk_src_start + chunk_bytes)
                        for (int b = 0; b < 4; b++) begin
                            logic [31:0] b_addr, rel;
                            b_addr = beat_waddr + b;
                            if ((b_addr >= chunk_src_start) &&
                                (b_addr < (chunk_src_start + {25'd0, chunk_bytes}))) begin
                                rel = b_addr - chunk_src_start;
                                byte_buf[rel[5:0]] <= m_axi_rdata[8*b +: 8];
                            end
                        end

                        if (m_axi_rlast || (rd_beat_idx == (rd_burst_beats - 5'd1))) begin
                            logic [31:0] next_waddr;
                            rready_r   <= 1'b0;
                            next_waddr  = rd_word_cur + {25'd0, rd_burst_beats, 2'b00};
                            if (burst_err) begin
                                ch_busy[cur_ch]          <= 1'b0;
                                ch_abort_pend[cur_ch]    <= 1'b0;
                                reg_int_stat[4 + cur_ch] <= 1'b1;
                                rr_ptr                   <= cur_ch + 2'd1;
                                state                    <= S_ARB;
                            end else if (ch_abort_pend[cur_ch]) begin
                                ch_busy[cur_ch]       <= 1'b0;
                                ch_abort_pend[cur_ch] <= 1'b0;
                                rr_ptr                <= cur_ch + 2'd1;
                                state                 <= S_ARB;
                            end else if (next_waddr <= rd_word_end) begin
                                // Issue next split read burst (e.g., after 4KB boundary or MAX_BURST)
                                logic [4:0] nbeats;
                                nbeats          = calc_burst_beats(next_waddr, rd_word_end, ch_max_burst[cur_ch]);
                                rd_word_cur    <= next_waddr;
                                rd_burst_beats <= nbeats;
                                araddr_r       <= next_waddr;
                                arlen_r        <= {3'd0, nbeats - 5'd1};
                                arvalid_r      <= 1'b1;
                                state          <= S_RD_AR;
                            end else begin
                                state <= S_WR_PREP;
                            end
                        end else begin
                            rd_beat_idx <= rd_beat_idx + 5'd1;
                        end
                    end
                end

                // ---- Prepare Chunk Write (with Realigned Byte Strobes & 4KB Splitting) ----
                S_WR_PREP: begin
                    logic [31:0] d_wstart, d_wend;
                    logic [4:0]  beats;
                    d_wstart = {chunk_dst_start[31:2], 2'b00};
                    d_wend   = {(chunk_dst_start + {25'd0, chunk_bytes} - 32'd1) & 32'hFFFF_FFFC};
                    beats    = calc_burst_beats(d_wstart, d_wend, ch_max_burst[cur_ch]);

                    wr_word_cur    <= d_wstart;
                    wr_word_end    <= d_wend;
                    wr_burst_beats <= beats;
                    wr_beat_idx    <= 5'd0;
                    awaddr_r       <= d_wstart;
                    awlen_r        <= {3'd0, beats - 5'd1};
                    awvalid_r      <= 1'b1;
                    state          <= S_WR_AW;
                end

                S_WR_AW: begin
                    if (awvalid_r && m_axi_awready) begin
                        logic [35:0] beat_pack;
                        awvalid_r   <= 1'b0;
                        wr_beat_idx <= 5'd0;
                        beat_pack    = build_wr_beat(wr_word_cur, chunk_dst_start, chunk_bytes);
                        wdata_r     <= beat_pack[31:0];
                        wstrb_r     <= beat_pack[35:32];
                        wlast_r     <= (wr_burst_beats == 5'd1);
                        wvalid_r    <= 1'b1;
                        state       <= S_WR_W;
                    end
                end

                S_WR_W: begin
                    if (wvalid_r && m_axi_wready) begin
                        if (wr_beat_idx == (wr_burst_beats - 5'd1)) begin
                            wvalid_r <= 1'b0;
                            wlast_r  <= 1'b0;
                            bready_r <= 1'b1;
                            state    <= S_WR_B;
                        end else begin
                            logic [4:0]  next_idx;
                            logic [31:0] next_waddr;
                            logic [35:0] beat_pack;
                            next_idx   = wr_beat_idx + 5'd1;
                            next_waddr = wr_word_cur + {25'd0, next_idx, 2'b00};
                            beat_pack  = build_wr_beat(next_waddr, chunk_dst_start, chunk_bytes);
                            wr_beat_idx <= next_idx;
                            wdata_r     <= beat_pack[31:0];
                            wstrb_r     <= beat_pack[35:32];
                            wlast_r     <= (next_idx == (wr_burst_beats - 5'd1));
                        end
                    end
                end

                S_WR_B: begin
                    if (bready_r && m_axi_bvalid) begin
                        logic [31:0] next_waddr;
                        bready_r   <= 1'b0;
                        next_waddr  = wr_word_cur + {25'd0, wr_burst_beats, 2'b00};
                        if (m_axi_bresp != 2'b00) begin
                            ch_busy[cur_ch]          <= 1'b0;
                            ch_abort_pend[cur_ch]    <= 1'b0;
                            reg_int_stat[4 + cur_ch] <= 1'b1;
                            rr_ptr                   <= cur_ch + 2'd1;
                            state                    <= S_ARB;
                        end else if (next_waddr <= wr_word_end) begin
                            if (ch_abort_pend[cur_ch]) begin
                                ch_busy[cur_ch]       <= 1'b0;
                                ch_abort_pend[cur_ch] <= 1'b0;
                                rr_ptr                <= cur_ch + 2'd1;
                                state                 <= S_ARB;
                            end else begin
                                logic [4:0] nbeats;
                                nbeats          = calc_burst_beats(next_waddr, wr_word_end, ch_max_burst[cur_ch]);
                                wr_word_cur    <= next_waddr;
                                wr_burst_beats <= nbeats;
                                awaddr_r       <= next_waddr;
                                awlen_r        <= {3'd0, nbeats - 5'd1};
                                awvalid_r      <= 1'b1;
                                state          <= S_WR_AW;
                            end
                        end else begin
                            state <= S_CHUNK_DONE;
                        end
                    end
                end

                // ---- Advance Channel State & Enforce WRR Quantum ----
                S_CHUNK_DONE: begin
                    logic [15:0] next_rem;
                    next_rem = ch_rem_bytes[cur_ch] - {9'd0, chunk_bytes};
                    ch_cur_src[cur_ch]    <= ch_cur_src[cur_ch] + {25'd0, chunk_bytes};
                    ch_cur_dst[cur_ch]    <= ch_cur_dst[cur_ch] + {25'd0, chunk_bytes};
                    ch_rem_bytes[cur_ch]  <= next_rem;
                    ch_xfer_bytes[cur_ch] <= ch_xfer_bytes[cur_ch] + {25'd0, chunk_bytes};

                    if (ch_abort_pend[cur_ch]) begin
                        ch_busy[cur_ch]       <= 1'b0;
                        ch_abort_pend[cur_ch] <= 1'b0;
                        rr_ptr                <= cur_ch + 2'd1;
                        state                 <= S_ARB;
                    end else if (next_rem == 16'd0) begin
                        // Descriptor finished!
                        if (ch_irq_desc[cur_ch] || ch_next_desc[cur_ch] == 32'd0) begin
                            reg_int_stat[cur_ch] <= 1'b1;
                        end
                        if (ch_next_desc[cur_ch] == 32'd0) begin
                            ch_busy[cur_ch] <= 1'b0;
                            rr_ptr          <= cur_ch + 2'd1;
                            state           <= S_ARB;
                        end else begin
                            ch_desc_ptr[cur_ch]  <= ch_next_desc[cur_ch];
                            ch_need_desc[cur_ch] <= 1'b1;
                            if (wrr_rem > 4'd1) begin
                                wrr_rem   <= wrr_rem - 4'd1;
                                araddr_r  <= {ch_next_desc[cur_ch][31:2], 2'b00};
                                arlen_r   <= 8'd3;
                                arvalid_r <= 1'b1;
                                desc_beat <= 2'd0;
                                err_flag  <= 1'b0;
                                state     <= S_DESC_AR;
                            end else begin
                                rr_ptr <= cur_ch + 2'd1;
                                state  <= S_ARB;
                            end
                        end
                    end else begin
                        // More bytes remain in current descriptor
                        if (wrr_rem > 4'd1) begin
                            wrr_rem <= wrr_rem - 4'd1;
                            state   <= S_CHUNK_PREP;
                        end else begin
                            rr_ptr <= cur_ch + 2'd1;
                            state  <= S_ARB;
                        end
                    end
                end

                default: state <= S_ARB;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // APB4 Read Mux
    // -------------------------------------------------------------------------
    always_comb begin
        prdata = 32'h0;
        case (paddr)
            8'h00: prdata = {31'd0, glb_dma_en};
            8'h04: prdata = {24'd0, reg_int_en};
            8'h08: prdata = {24'd0, reg_int_stat};
            8'h0C: prdata = {28'd0, ch_busy};
            default: begin
                if (paddr >= 8'h20 && paddr < 8'h60) begin
                    logic [1:0] c_idx;
                    logic [3:0] c_off;
                    c_idx = paddr[5:4] - 2'd2;
                    c_off = paddr[3:0];
                    case (c_off)
                        4'h0: prdata = ch_desc_ptr[c_idx];
                        4'h4: prdata = {24'd0, ch_weight[c_idx], 4'd0};
                        4'h8: prdata = ch_xfer_bytes[c_idx];
                        default: prdata = 32'h0;
                    endcase
                end
            end
        endcase
    end

endmodule
