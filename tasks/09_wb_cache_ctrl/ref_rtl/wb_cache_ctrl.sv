`timescale 1ns/1ps

module wb_cache_ctrl #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int NUM_SETS   = 16
) (
    input  logic                    clk,
    input  logic                    rst_n,
    // CPU Request
    input  logic                    cpu_req_valid,
    output logic                    cpu_req_ready,
    input  logic [1:0]              cpu_req_op,
    input  logic                    cpu_req_cacheable,
    input  logic [ADDR_WIDTH-1:0]   cpu_req_addr,
    input  logic [DATA_WIDTH-1:0]   cpu_req_wdata,
    input  logic [DATA_WIDTH/8-1:0] cpu_req_wstrb,
    // CPU Response
    output logic                    cpu_resp_valid,
    input  logic                    cpu_resp_ready,
    output logic [DATA_WIDTH-1:0]   cpu_resp_rdata,
    output logic                    cpu_resp_err,
    // Telemetry
    output logic [31:0]             stat_hit_cnt,
    output logic [31:0]             stat_miss_cnt,
    output logic [31:0]             stat_wb_cnt,
    // Downstream AXI4 Master
    output logic [ADDR_WIDTH-1:0]   m_axi_awaddr,
    output logic [7:0]              m_axi_awlen,
    output logic [2:0]              m_axi_awsize,
    output logic [1:0]              m_axi_awburst,
    output logic                    m_axi_awvalid,
    input  logic                    m_axi_awready,
    output logic [DATA_WIDTH-1:0]   m_axi_wdata,
    output logic [DATA_WIDTH/8-1:0] m_axi_wstrb,
    output logic                    m_axi_wlast,
    output logic                    m_axi_wvalid,
    input  logic                    m_axi_wready,
    input  logic [1:0]              m_axi_bresp,
    input  logic                    m_axi_bvalid,
    output logic                    m_axi_bready,
    output logic [ADDR_WIDTH-1:0]   m_axi_araddr,
    output logic [7:0]              m_axi_arlen,
    output logic [2:0]              m_axi_arsize,
    output logic [1:0]              m_axi_arburst,
    output logic                    m_axi_arvalid,
    input  logic                    m_axi_arready,
    input  logic [DATA_WIDTH-1:0]   m_axi_rdata,
    input  logic [1:0]              m_axi_rresp,
    input  logic                    m_axi_rlast,
    input  logic                    m_axi_rvalid,
    output logic                    m_axi_rready
);

    localparam int STRB_WIDTH = DATA_WIDTH / 8;
    localparam int INDEX_BITS = $clog2(NUM_SETS);
    localparam int OFFSET_BITS = 4; // 4 words * 4 bytes = 16 bytes/line
    localparam int TAG_BITS   = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS;

    localparam logic [1:0] OP_READ   = 2'b00;
    localparam logic [1:0] OP_WRITE  = 2'b01;
    localparam logic [1:0] OP_INVAL  = 2'b10;
    localparam logic [1:0] OP_FLUSH  = 2'b11;

    // -------------------------------------------------------------------------
    // Cache Storage Arrays (NUM_SETS x 2 ways x 4 words)
    // -------------------------------------------------------------------------
    logic                valid_arr [0:NUM_SETS-1][0:1];
    logic                dirty_arr [0:NUM_SETS-1][0:1];
    logic [TAG_BITS-1:0] tag_arr   [0:NUM_SETS-1][0:1];
    logic [31:0]         data_arr  [0:NUM_SETS-1][0:1][0:3];
    logic                lru_arr   [0:NUM_SETS-1]; // points to LRU way (0 or 1)

    // Helper: byte-masked word merge
    function automatic logic [31:0] merge_bytes(
        input logic [31:0] old_w,
        input logic [31:0] new_w,
        input logic [3:0]  strb
    );
        logic [31:0] res;
        res = old_w;
        for (int b = 0; b < 4; b++) begin
            if (strb[b]) res[8*b +: 8] = new_w[8*b +: 8];
        end
        merge_bytes = res;
    endfunction

    // -------------------------------------------------------------------------
    // FSM & Latched Request State
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        S_IDLE          = 4'd0,
        S_LOOKUP        = 4'd1,
        S_WB_AW         = 4'd2,
        S_WB_W          = 4'd3,
        S_WB_B          = 4'd4,
        S_REFILL_AR     = 4'd5,
        S_REFILL_R      = 4'd6,
        S_NC_WR_AW      = 4'd7,
        S_NC_WR_W       = 4'd8,
        S_NC_WR_B       = 4'd9,
        S_NC_RD_AR      = 4'd10,
        S_NC_RD_R       = 4'd11,
        S_FLUSH_SCAN    = 4'd12,
        S_RESP          = 4'd13
    } state_t;

    state_t                state;
    logic [1:0]            req_op;
    logic                  req_cacheable;
    logic [ADDR_WIDTH-1:0] req_addr;
    logic [31:0]           req_wdata;
    logic [3:0]            req_wstrb;

    wire [TAG_BITS-1:0]    req_tag  = req_addr[ADDR_WIDTH-1 : INDEX_BITS+OFFSET_BITS];
    wire [INDEX_BITS-1:0]  req_set  = req_addr[INDEX_BITS+OFFSET_BITS-1 : OFFSET_BITS];
    wire [1:0]             req_word = req_addr[3:2];

    // Active line writeback / refill tracking
    logic [INDEX_BITS-1:0] wb_set;
    logic                  wb_way;
    logic [1:0]            wb_reason; // 0=miss_evict, 1=nc_coherent, 2=flush_all
    logic [1:0]            beat_cnt;
    logic                  victim_way;
    logic                  err_sticky;
    logic [31:0]           resp_rdata_r;

    // Flush scanner indices
    logic [INDEX_BITS:0]   flush_set_idx;
    logic                  flush_way_idx;

    // Telemetry counters
    logic [31:0] hit_cnt_r, miss_cnt_r, wb_cnt_r;
    assign stat_hit_cnt  = hit_cnt_r;
    assign stat_miss_cnt = miss_cnt_r;
    assign stat_wb_cnt   = wb_cnt_r;

    // Registered outputs
    logic [ADDR_WIDTH-1:0] awaddr_r;
    logic [7:0]            awlen_r;
    logic                  awvalid_r;
    logic [31:0]           wdata_r;
    logic [3:0]            wstrb_r;
    logic                  wlast_r;
    logic                  wvalid_r;
    logic                  bready_r;
    logic [ADDR_WIDTH-1:0] araddr_r;
    logic [7:0]            arlen_r;
    logic                  arvalid_r;
    logic                  rready_r;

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

    assign cpu_req_ready  = rst_n && (state == S_IDLE);
    assign cpu_resp_valid = (state == S_RESP);
    assign cpu_resp_rdata = resp_rdata_r;
    assign cpu_resp_err   = err_sticky;

    // Combinational lookup match for current latched request
    wire hit_w0 = valid_arr[req_set][0] && (tag_arr[req_set][0] == req_tag);
    wire hit_w1 = valid_arr[req_set][1] && (tag_arr[req_set][1] == req_tag);
    wire is_hit = hit_w0 || hit_w1;
    wire hit_way = hit_w1 ? 1'b1 : 1'b0;

    // Victim way selection for miss
    wire chosen_victim = !valid_arr[req_set][0] ? 1'b0 :
                         !valid_arr[req_set][1] ? 1'b1 :
                                                  lru_arr[req_set];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            req_op        <= 2'd0;
            req_cacheable <= 1'b0;
            req_addr      <= '0;
            req_wdata     <= 32'd0;
            req_wstrb     <= 4'd0;
            wb_set        <= '0;
            wb_way        <= 1'b0;
            wb_reason     <= 2'd0;
            beat_cnt      <= 2'd0;
            victim_way    <= 1'b0;
            err_sticky    <= 1'b0;
            resp_rdata_r  <= 32'd0;
            flush_set_idx <= '0;
            flush_way_idx <= 1'b0;
            hit_cnt_r     <= 32'd0;
            miss_cnt_r    <= 32'd0;
            wb_cnt_r      <= 32'd0;

            awaddr_r      <= '0;
            awlen_r       <= 8'd0;
            awvalid_r     <= 1'b0;
            wdata_r       <= 32'd0;
            wstrb_r       <= 4'd0;
            wlast_r       <= 1'b0;
            wvalid_r      <= 1'b0;
            bready_r      <= 1'b0;
            araddr_r      <= '0;
            arlen_r       <= 8'd0;
            arvalid_r     <= 1'b0;
            rready_r      <= 1'b0;

            for (int s = 0; s < NUM_SETS; s++) begin
                lru_arr[s]      <= 1'b0;
                valid_arr[s][0] <= 1'b0;
                valid_arr[s][1] <= 1'b0;
                dirty_arr[s][0] <= 1'b0;
                dirty_arr[s][1] <= 1'b0;
                tag_arr[s][0]   <= '0;
                tag_arr[s][1]   <= '0;
                for (int w = 0; w < 4; w++) begin
                    data_arr[s][0][w] <= 32'd0;
                    data_arr[s][1][w] <= 32'd0;
                end
            end
        end else begin
            case (state)
                S_IDLE: begin
                    awvalid_r <= 1'b0;
                    wvalid_r  <= 1'b0;
                    bready_r  <= 1'b0;
                    arvalid_r <= 1'b0;
                    rready_r  <= 1'b0;
                    if (cpu_req_valid) begin
                        req_op        <= cpu_req_op;
                        req_cacheable <= cpu_req_cacheable;
                        req_addr      <= {cpu_req_addr[ADDR_WIDTH-1:2], 2'b00};
                        req_wdata     <= cpu_req_wdata;
                        req_wstrb     <= cpu_req_wstrb;
                        err_sticky    <= 1'b0;
                        resp_rdata_r  <= 32'd0;
                        if (cpu_req_op == OP_FLUSH) begin
                            flush_set_idx <= '0;
                            flush_way_idx <= 1'b0;
                            state         <= S_FLUSH_SCAN;
                        end else begin
                            state <= S_LOOKUP;
                        end
                    end
                end

                S_LOOKUP: begin
                    if (req_op == OP_INVAL) begin
                        if (is_hit) begin
                            valid_arr[req_set][hit_way] <= 1'b0;
                            dirty_arr[req_set][hit_way] <= 1'b0;
                        end
                        state <= S_RESP;
                    end else if (!req_cacheable) begin
                        // Non-Cacheable coherent bypass
                        if (is_hit && dirty_arr[req_set][hit_way]) begin
                            // Write back dirty hit line first, then invalidate & bypass
                            wb_set    <= req_set;
                            wb_way    <= hit_way;
                            wb_reason <= 2'd1;
                            awaddr_r  <= {tag_arr[req_set][hit_way], req_set, 4'b0000};
                            awlen_r   <= 8'd3;
                            awvalid_r <= 1'b1;
                            state     <= S_WB_AW;
                        end else begin
                            if (is_hit && req_op == OP_WRITE) begin
                                valid_arr[req_set][hit_way] <= 1'b0;
                            end
                            if (req_op == OP_WRITE) begin
                                awaddr_r  <= req_addr;
                                awlen_r   <= 8'd0;
                                awvalid_r <= 1'b1;
                                state     <= S_NC_WR_AW;
                            end else begin
                                araddr_r  <= req_addr;
                                arlen_r   <= 8'd0;
                                arvalid_r <= 1'b1;
                                state     <= S_NC_RD_AR;
                            end
                        end
                    end else begin
                        // Cacheable READ or WRITE
                        if (is_hit) begin
                            hit_cnt_r        <= hit_cnt_r + 32'd1;
                            lru_arr[req_set] <= ~hit_way;
                            if (req_op == OP_READ) begin
                                resp_rdata_r <= data_arr[req_set][hit_way][req_word];
                            end else begin
                                data_arr[req_set][hit_way][req_word] <= merge_bytes(
                                    data_arr[req_set][hit_way][req_word], req_wdata, req_wstrb
                                );
                                dirty_arr[req_set][hit_way] <= 1'b1;
                            end
                            state <= S_RESP;
                        end else begin
                            // Cache Miss
                            miss_cnt_r <= miss_cnt_r + 32'd1;
                            victim_way <= chosen_victim;
                            if (valid_arr[req_set][chosen_victim] && dirty_arr[req_set][chosen_victim]) begin
                                wb_set    <= req_set;
                                wb_way    <= chosen_victim;
                                wb_reason <= 2'd0;
                                awaddr_r  <= {tag_arr[req_set][chosen_victim], req_set, 4'b0000};
                                awlen_r   <= 8'd3;
                                awvalid_r <= 1'b1;
                                state     <= S_WB_AW;
                            end else begin
                                araddr_r  <= {req_tag, req_set, 4'b0000};
                                arlen_r   <= 8'd3;
                                arvalid_r <= 1'b1;
                                beat_cnt  <= 2'd0;
                                state     <= S_REFILL_AR;
                            end
                        end
                    end
                end

                // ---- 4-Beat Dirty Cache Line Write-Back ----
                S_WB_AW: begin
                    if (awvalid_r && m_axi_awready) begin
                        awvalid_r <= 1'b0;
                        beat_cnt  <= 2'd0;
                        wdata_r   <= data_arr[wb_set][wb_way][0];
                        wstrb_r   <= 4'hF;
                        wlast_r   <= 1'b0;
                        wvalid_r  <= 1'b1;
                        state     <= S_WB_W;
                    end
                end

                S_WB_W: begin
                    if (wvalid_r && m_axi_wready) begin
                        if (beat_cnt == 2'd3) begin
                            wvalid_r <= 1'b0;
                            wlast_r  <= 1'b0;
                            bready_r <= 1'b1;
                            state    <= S_WB_B;
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                            wdata_r  <= data_arr[wb_set][wb_way][beat_cnt + 2'd1];
                            wlast_r  <= (beat_cnt == 2'd2);
                        end
                    end
                end

                S_WB_B: begin
                    if (bready_r && m_axi_bvalid) begin
                        bready_r <= 1'b0;
                        wb_cnt_r <= wb_cnt_r + 32'd1;
                        if (m_axi_bresp != 2'b00) err_sticky <= 1'b1;

                        if (wb_reason == 2'd0) begin
                            // Eviction WB finished -> start 4-beat refill
                            dirty_arr[wb_set][wb_way] <= 1'b0;
                            araddr_r  <= {req_tag, req_set, 4'b0000};
                            arlen_r   <= 8'd3;
                            arvalid_r <= 1'b1;
                            beat_cnt  <= 2'd0;
                            state     <= S_REFILL_AR;
                        end else if (wb_reason == 2'd1) begin
                            // Coherent NC WB finished -> invalidate line & run 1-beat NC bypass
                            valid_arr[wb_set][wb_way] <= 1'b0;
                            dirty_arr[wb_set][wb_way] <= 1'b0;
                            if (req_op == OP_WRITE) begin
                                awaddr_r  <= req_addr;
                                awlen_r   <= 8'd0;
                                awvalid_r <= 1'b1;
                                state     <= S_NC_WR_AW;
                            end else begin
                                araddr_r  <= req_addr;
                                arlen_r   <= 8'd0;
                                arvalid_r <= 1'b1;
                                state     <= S_NC_RD_AR;
                            end
                        end else begin
                            // FLUSH_ALL WB finished -> mark clean, keep valid, advance scanner
                            dirty_arr[wb_set][wb_way] <= 1'b0;
                            if (flush_way_idx == 1'b0) begin
                                flush_way_idx <= 1'b1;
                            end else begin
                                flush_way_idx <= 1'b0;
                                flush_set_idx <= flush_set_idx + {{INDEX_BITS{1'b0}}, 1'b1};
                            end
                            state <= S_FLUSH_SCAN;
                        end
                    end
                end

                // ---- 4-Beat Cache Line Refill ----
                S_REFILL_AR: begin
                    if (arvalid_r && m_axi_arready) begin
                        arvalid_r <= 1'b0;
                        rready_r  <= 1'b1;
                        beat_cnt  <= 2'd0;
                        state     <= S_REFILL_R;
                    end
                end

                S_REFILL_R: begin
                    if (rready_r && m_axi_rvalid) begin
                        logic beat_err;
                        beat_err = err_sticky || (m_axi_rresp != 2'b00);
                        if (m_axi_rresp != 2'b00) err_sticky <= 1'b1;

                        // Store refilled word (applying masked write directly if write-allocate on matching word)
                        if ((req_op == OP_WRITE) && (beat_cnt == req_word)) begin
                            data_arr[req_set][victim_way][beat_cnt] <= merge_bytes(
                                m_axi_rdata, req_wdata, req_wstrb
                            );
                        end else begin
                            data_arr[req_set][victim_way][beat_cnt] <= m_axi_rdata;
                        end

                        if ((req_op == OP_READ) && (beat_cnt == req_word)) begin
                            resp_rdata_r <= m_axi_rdata;
                        end

                        if (m_axi_rlast || beat_cnt == 2'd3) begin
                            rready_r <= 1'b0;
                            if (!beat_err) begin
                                valid_arr[req_set][victim_way] <= 1'b1;
                                tag_arr[req_set][victim_way]   <= req_tag;
                                dirty_arr[req_set][victim_way] <= (req_op == OP_WRITE);
                                lru_arr[req_set]               <= ~victim_way;
                            end else begin
                                // On refill bus error, leave victim invalid so corrupted line is never cached
                                valid_arr[req_set][victim_way] <= 1'b0;
                                dirty_arr[req_set][victim_way] <= 1'b0;
                            end
                            state <= S_RESP;
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                        end
                    end
                end

                // ---- 1-Beat Non-Cacheable Write ----
                S_NC_WR_AW: begin
                    if (awvalid_r && m_axi_awready) begin
                        awvalid_r <= 1'b0;
                        wdata_r   <= req_wdata;
                        wstrb_r   <= req_wstrb;
                        wlast_r   <= 1'b1;
                        wvalid_r  <= 1'b1;
                        state     <= S_NC_WR_W;
                    end
                end

                S_NC_WR_W: begin
                    if (wvalid_r && m_axi_wready) begin
                        wvalid_r <= 1'b0;
                        wlast_r  <= 1'b0;
                        bready_r <= 1'b1;
                        state    <= S_NC_WR_B;
                    end
                end

                S_NC_WR_B: begin
                    if (bready_r && m_axi_bvalid) begin
                        bready_r <= 1'b0;
                        if (m_axi_bresp != 2'b00) err_sticky <= 1'b1;
                        state <= S_RESP;
                    end
                end

                // ---- 1-Beat Non-Cacheable Read ----
                S_NC_RD_AR: begin
                    if (arvalid_r && m_axi_arready) begin
                        arvalid_r <= 1'b0;
                        rready_r  <= 1'b1;
                        state     <= S_NC_RD_R;
                    end
                end

                S_NC_RD_R: begin
                    if (rready_r && m_axi_rvalid) begin
                        rready_r     <= 1'b0;
                        resp_rdata_r <= m_axi_rdata;
                        if (m_axi_rresp != 2'b00) err_sticky <= 1'b1;
                        state <= S_RESP;
                    end
                end

                // ---- FLUSH_ALL Scanner ----
                S_FLUSH_SCAN: begin
                    if (flush_set_idx == NUM_SETS[INDEX_BITS:0]) begin
                        state <= S_RESP;
                    end else if (valid_arr[flush_set_idx[INDEX_BITS-1:0]][flush_way_idx] &&
                                 dirty_arr[flush_set_idx[INDEX_BITS-1:0]][flush_way_idx]) begin
                        wb_set    <= flush_set_idx[INDEX_BITS-1:0];
                        wb_way    <= flush_way_idx;
                        wb_reason <= 2'd2;
                        awaddr_r  <= {tag_arr[flush_set_idx[INDEX_BITS-1:0]][flush_way_idx],
                                      flush_set_idx[INDEX_BITS-1:0], 4'b0000};
                        awlen_r   <= 8'd3;
                        awvalid_r <= 1'b1;
                        state     <= S_WB_AW;
                    end else begin
                        if (flush_way_idx == 1'b0) begin
                            flush_way_idx <= 1'b1;
                        end else begin
                            flush_way_idx <= 1'b0;
                            flush_set_idx <= flush_set_idx + {{INDEX_BITS{1'b0}}, 1'b1};
                        end
                    end
                end

                // ---- CPU Response Handshake ----
                S_RESP: begin
                    if (cpu_resp_ready) begin
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
