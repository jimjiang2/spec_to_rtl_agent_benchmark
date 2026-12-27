`timescale 1ns/1ps

module nb_cache_mshr (
    input  logic        clk,
    input  logic        rst_n,
    // CPU Tagged Request / Out-of-Order Response Interface
    input  logic        cpu_req_valid,
    output logic        cpu_req_ready,
    input  logic [3:0]  cpu_req_id,
    input  logic        cpu_req_write,
    input  logic [31:0] cpu_req_addr,
    input  logic [31:0] cpu_req_wdata,
    input  logic [3:0]  cpu_req_wstrb,
    output logic        cpu_rsp_valid,
    input  logic        cpu_rsp_ready,
    output logic [3:0]  cpu_rsp_id,
    output logic        cpu_rsp_write,
    output logic [31:0] cpu_rsp_rdata,
    // AXI4 Master Interface
    output logic [3:0]  m_axi_arid,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [3:0]  m_axi_rid,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    output logic [3:0]  m_axi_awid,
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
    input  logic [3:0]  m_axi_bid,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready
);

    wire _unused_axi = &{1'b0, m_axi_rresp, m_axi_rlast, m_axi_bid, m_axi_bresp};

    localparam int NUM_SETS   = 16;
    localparam int NUM_MSHR   = 4;
    localparam int MAX_MERGE  = 4;
    localparam int WB_DEPTH   = 2;
    localparam int RSP_DEPTH  = 16;

    function automatic logic [31:0] apply_strb(
        input logic [31:0] old_d,
        input logic [31:0] new_d,
        input logic [3:0]  strb
    );
        logic [31:0] res;
        res = old_d;
        for (int b = 0; b < 4; b++) begin
            if (strb[b]) res[b*8 +: 8] = new_d[b*8 +: 8];
        end
        apply_strb = res;
    endfunction

    logic rst_seen;

    // -------------------------------------------------------------------------
    // 2-Way Set-Associative Cache Arrays (16 Sets x 2 Ways x 4 Words)
    // -------------------------------------------------------------------------
    logic        c_valid [0:NUM_SETS-1][0:1];
    logic        c_dirty [0:NUM_SETS-1][0:1];
    logic [23:0] c_tag   [0:NUM_SETS-1][0:1];
    logic [31:0] c_data  [0:NUM_SETS-1][0:1][0:3];
    logic        c_lru   [0:NUM_SETS-1]; // 0 => way 0 is LRU, 1 => way 1 is LRU

    // -------------------------------------------------------------------------
    // 4-Entry MSHR Table (each merges up to 4 CPU requests in FIFO order)
    // -------------------------------------------------------------------------
    logic        mshr_valid    [0:NUM_MSHR-1];
    logic [23:0] mshr_tag      [0:NUM_MSHR-1];
    logic [3:0]  mshr_set      [0:NUM_MSHR-1];
    logic        mshr_ar_sent  [0:NUM_MSHR-1];
    logic [2:0]  mshr_beat_cnt [0:NUM_MSHR-1]; // 0..4
    logic [31:0] mshr_line     [0:NUM_MSHR-1][0:3];
    logic [2:0]  mshr_req_cnt  [0:NUM_MSHR-1]; // 0..4
    logic [3:0]  mshr_req_id   [0:NUM_MSHR-1][0:MAX_MERGE-1];
    logic        mshr_req_wr   [0:NUM_MSHR-1][0:MAX_MERGE-1];
    logic [1:0]  mshr_req_woff [0:NUM_MSHR-1][0:MAX_MERGE-1];
    logic [31:0] mshr_req_wdat [0:NUM_MSHR-1][0:MAX_MERGE-1];
    logic [3:0]  mshr_req_strb [0:NUM_MSHR-1][0:MAX_MERGE-1];

    // MSHR Refill Install & Coalesced-Request Replay State
    logic        replay_active;
    logic [1:0]  replay_mshr;
    logic        replay_way;
    logic [2:0]  replay_idx;

    // -------------------------------------------------------------------------
    // 2-Entry Victim Write-Back Buffer (FIFO draining asynchronously to AXI4)
    // -------------------------------------------------------------------------
    logic        wb_valid  [0:WB_DEPTH-1];
    logic [27:0] wb_laddr  [0:WB_DEPTH-1]; // {tag[23:0], set[3:0]}
    logic [31:0] wb_data   [0:WB_DEPTH-1][0:3];
    logic        wb_aw_done;
    logic [2:0]  wb_w_cnt;                 // 0..4 beats sent
    logic        wb_wptr, wb_rptr;
    logic [1:0]  wb_cnt;

    // -------------------------------------------------------------------------
    // CPU Response FIFO (depth 16)
    // -------------------------------------------------------------------------
    logic [3:0]  rsp_id_mem   [0:RSP_DEPTH-1];
    logic        rsp_wr_mem   [0:RSP_DEPTH-1];
    logic [31:0] rsp_dat_mem  [0:RSP_DEPTH-1];
    logic [3:0]  rsp_wptr, rsp_rptr;
    logic [4:0]  rsp_cnt;

    assign cpu_rsp_valid = rst_seen && (rsp_cnt > 5'd0);
    assign cpu_rsp_id    = cpu_rsp_valid ? rsp_id_mem[rsp_rptr]  : 4'd0;
    assign cpu_rsp_write = cpu_rsp_valid ? rsp_wr_mem[rsp_rptr]  : 1'b0;
    assign cpu_rsp_rdata = cpu_rsp_valid ? rsp_dat_mem[rsp_rptr] : 32'd0;
    wire   cpu_rsp_hs    = cpu_rsp_valid && cpu_rsp_ready;

    // -------------------------------------------------------------------------
    // Lookup & Hazard Decode for Incoming CPU Request
    // -------------------------------------------------------------------------
    wire [23:0] req_tag  = cpu_req_addr[31:8];
    wire [3:0]  req_set  = cpu_req_addr[7:4];
    wire [1:0]  req_woff = cpu_req_addr[3:2];
    wire [27:0] req_laddr = cpu_req_addr[31:4];

    logic hit_w0, hit_w1, req_hit, hit_way;
    logic mshr_line_hit, mshr_line_full, mshr_set_conflict, mshr_has_free;
    logic [1:0] mshr_hit_idx, mshr_free_idx;
    logic wb_hazard;

    always_comb begin
        hit_w0  = c_valid[req_set][0] && (c_tag[req_set][0] == req_tag);
        hit_w1  = c_valid[req_set][1] && (c_tag[req_set][1] == req_tag);
        req_hit = hit_w0 || hit_w1;
        hit_way = hit_w1;

        mshr_line_hit     = 1'b0;
        mshr_line_full    = 1'b0;
        mshr_hit_idx      = 2'd0;
        mshr_set_conflict = 1'b0;
        mshr_has_free     = 1'b0;
        mshr_free_idx     = 2'd0;

        for (int m = 0; m < NUM_MSHR; m++) begin
            if (mshr_valid[m]) begin
                if (mshr_set[m] == req_set) begin
                    if (mshr_tag[m] == req_tag) begin
                        mshr_line_hit  = 1'b1;
                        mshr_hit_idx   = m[1:0];
                        mshr_line_full = (mshr_req_cnt[m] >= MAX_MERGE);
                    end else begin
                        mshr_set_conflict = 1'b1;
                    end
                end
            end else if (!mshr_has_free) begin
                mshr_has_free = 1'b1;
                mshr_free_idx = m[1:0];
            end
        end

        wb_hazard = 1'b0;
        for (int k = 0; k < WB_DEPTH; k++) begin
            if (wb_valid[k] && (wb_laddr[k] == req_laddr)) wb_hazard = 1'b1;
        end
    end

    // Pick ready completed MSHR to install (when not currently replaying)
    logic       inst_ready;
    logic [1:0] inst_mshr;
    logic       inst_way;
    logic       inst_needs_wb;

    always_comb begin
        inst_ready    = 1'b0;
        inst_mshr     = 2'd0;
        inst_way      = 1'b0;
        inst_needs_wb = 1'b0;
        if (rst_seen && !replay_active) begin
            for (int m = 0; m < NUM_MSHR; m++) begin
                if (!inst_ready && mshr_valid[m] && (mshr_beat_cnt[m] == 3'd4)) begin
                    logic [3:0] st;
                    logic       wy, need_wb;
                    st = mshr_set[m];
                    if (!c_valid[st][0])      wy = 1'b0;
                    else if (!c_valid[st][1]) wy = 1'b1;
                    else                      wy = c_lru[st];
                    need_wb = c_valid[st][wy] && c_dirty[st][wy];
                    if (!need_wb || (wb_cnt < WB_DEPTH)) begin
                        inst_ready    = 1'b1;
                        inst_mshr     = m[1:0];
                        inst_way      = wy;
                        inst_needs_wb = need_wb;
                    end
                end
            end
        end
    end

    // CPU request acceptance (never collide with replay/install cycle so array writes stay single-port!)
    logic can_accept_req;
    always_comb begin
        can_accept_req = 1'b0;
        if (rst_seen && !replay_active && !inst_ready) begin
            if (req_hit) begin
                can_accept_req = (rsp_cnt < RSP_DEPTH);
            end else if (mshr_line_hit) begin
                can_accept_req = !mshr_line_full;
            end else if (!wb_hazard && !mshr_set_conflict && mshr_has_free) begin
                can_accept_req = 1'b1;
            end
        end
    end

    assign cpu_req_ready = can_accept_req;
    wire   cpu_req_hs    = cpu_req_valid && cpu_req_ready;

    // -------------------------------------------------------------------------
    // AXI4 AR Channel (Registered/Sticky Lock so AR payload stays 100% stable!)
    // -------------------------------------------------------------------------
    logic       ar_lock;
    logic [1:0] ar_lock_m;
    logic       ar_pick_v;
    logic [1:0] ar_pick_m;

    always_comb begin
        ar_pick_v = 1'b0;
        ar_pick_m = 2'd0;
        if (rst_seen) begin
            if (ar_lock) begin
                ar_pick_v = 1'b1;
                ar_pick_m = ar_lock_m;
            end else begin
                for (int m = 0; m < NUM_MSHR; m++) begin
                    if (!ar_pick_v && mshr_valid[m] && !mshr_ar_sent[m]) begin
                        ar_pick_v = 1'b1;
                        ar_pick_m = m[1:0];
                    end
                end
            end
        end
    end

    assign m_axi_arvalid = ar_pick_v;
    assign m_axi_arid    = {2'b00, ar_pick_m};
    assign m_axi_araddr  = {mshr_tag[ar_pick_m], mshr_set[ar_pick_m], 4'b0000};
    assign m_axi_arlen   = 8'd3;
    assign m_axi_arsize  = 3'd2;
    assign m_axi_arburst = 2'b01;

    // AXI4 R Channel (always ready whenever reset released — routes by m_axi_rid[1:0]!)
    assign m_axi_rready = rst_seen;

    // AXI4 AW / W / B Channels (driven from Victim Write-Buffer head wb_rptr)
    assign m_axi_awvalid = rst_seen && (wb_cnt > 2'd0) && !wb_aw_done;
    assign m_axi_awid    = 4'd0;
    assign m_axi_awaddr  = {wb_laddr[wb_rptr], 4'b0000};
    assign m_axi_awlen   = 8'd3;
    assign m_axi_awsize  = 3'd2;
    assign m_axi_awburst = 2'b01;

    assign m_axi_wvalid  = rst_seen && (wb_cnt > 2'd0) && (wb_w_cnt < 3'd4);
    assign m_axi_wdata   = wb_data[wb_rptr][wb_w_cnt[1:0]];
    assign m_axi_wstrb   = 4'hF;
    assign m_axi_wlast   = (wb_w_cnt == 3'd3);

    assign m_axi_bready  = rst_seen && (wb_cnt > 2'd0) && wb_aw_done && (wb_w_cnt == 3'd4);

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen      <= 1'b0;
            replay_active <= 1'b0;
            replay_mshr   <= 2'd0;
            replay_way    <= 1'b0;
            replay_idx    <= 3'd0;
            ar_lock       <= 1'b0;
            ar_lock_m     <= 2'd0;
            wb_aw_done    <= 1'b0;
            wb_w_cnt      <= 3'd0;
            wb_wptr       <= 1'b0;
            wb_rptr       <= 1'b0;
            wb_cnt        <= 2'd0;
            rsp_wptr      <= 4'd0;
            rsp_rptr      <= 4'd0;
            rsp_cnt       <= 5'd0;
            for (int s = 0; s < NUM_SETS; s++) begin
                c_lru[s] <= 1'b0;
                for (int w = 0; w < 2; w++) begin
                    c_valid[s][w] <= 1'b0;
                    c_dirty[s][w] <= 1'b0;
                    c_tag[s][w]   <= 24'd0;
                    for (int k = 0; k < 4; k++) c_data[s][w][k] <= 32'd0;
                end
            end
            for (int m = 0; m < NUM_MSHR; m++) begin
                mshr_valid[m]    <= 1'b0;
                mshr_tag[m]      <= 24'd0;
                mshr_set[m]      <= 4'd0;
                mshr_ar_sent[m]  <= 1'b0;
                mshr_beat_cnt[m] <= 3'd0;
                mshr_req_cnt[m]  <= 3'd0;
                for (int k = 0; k < 4; k++) mshr_line[m][k] <= 32'd0;
            end
            for (int k = 0; k < WB_DEPTH; k++) begin
                wb_valid[k] <= 1'b0;
                wb_laddr[k] <= 28'd0;
                for (int w = 0; w < 4; w++) wb_data[k][w] <= 32'd0;
            end
        end else begin
            logic rsp_push;
            logic [3:0]  rsp_push_id;
            logic        rsp_push_wr;
            logic [31:0] rsp_push_dat;
            logic wb_push, wb_pop;

            rst_seen     <= 1'b1;
            rsp_push      = 1'b0;
            rsp_push_id   = 4'd0;
            rsp_push_wr   = 1'b0;
            rsp_push_dat  = 32'd0;
            wb_push       = 1'b0;
            wb_pop        = 1'b0;

            // --- 1. AXI4 AR Handshake & Sticky Lock ---
            if (m_axi_arvalid && m_axi_arready) begin
                mshr_ar_sent[ar_pick_m] <= 1'b1;
                ar_lock                 <= 1'b0;
            end else if (m_axi_arvalid && !m_axi_arready) begin
                ar_lock   <= 1'b1;
                ar_lock_m <= ar_pick_m;
            end

            // --- 2. AXI4 R Refill Beat Capture (Out-of-Order by m_axi_rid[1:0]) ---
            if (m_axi_rvalid && m_axi_rready) begin
                logic [1:0] rm;
                rm = m_axi_rid[1:0];
                if (mshr_valid[rm] && (mshr_beat_cnt[rm] < 3'd4)) begin
                    mshr_line[rm][mshr_beat_cnt[rm][1:0]] <= m_axi_rdata;
                    mshr_beat_cnt[rm]                     <= mshr_beat_cnt[rm] + 3'd1;
                end
            end

            // --- 3. Victim Write-Buffer AXI4 AW / W / B Drain ---
            if (m_axi_awvalid && m_axi_awready) wb_aw_done <= 1'b1;
            if (m_axi_wvalid  && m_axi_wready)  wb_w_cnt   <= wb_w_cnt + 3'd1;
            if (m_axi_bvalid  && m_axi_bready) begin
                wb_valid[wb_rptr] <= 1'b0;
                wb_rptr           <= ~wb_rptr;
                wb_aw_done        <= 1'b0;
                wb_w_cnt          <= 3'd0;
                wb_pop             = 1'b1;
            end

            // --- 4. MSHR Refill Install / Replay OR Incoming CPU Request ---
            if (replay_active) begin
                if (rsp_cnt < RSP_DEPTH) begin
                    logic [3:0]  st;
                    logic [1:0]  woff;
                    logic        is_wr;
                    logic [31:0] wdat;
                    logic [3:0]  strb;
                    st    = mshr_set[replay_mshr];
                    woff  = mshr_req_woff[replay_mshr][replay_idx[1:0]];
                    is_wr = mshr_req_wr[replay_mshr][replay_idx[1:0]];
                    wdat  = mshr_req_wdat[replay_mshr][replay_idx[1:0]];
                    strb  = mshr_req_strb[replay_mshr][replay_idx[1:0]];

                    rsp_push    = 1'b1;
                    rsp_push_id = mshr_req_id[replay_mshr][replay_idx[1:0]];
                    rsp_push_wr = is_wr;
                    if (is_wr) begin
                        c_data[st][replay_way][woff] <= apply_strb(c_data[st][replay_way][woff], wdat, strb);
                        c_dirty[st][replay_way]      <= 1'b1;
                        rsp_push_dat                  = 32'd0;
                    end else begin
                        rsp_push_dat                  = c_data[st][replay_way][woff];
                    end

                    if ((replay_idx + 3'd1) >= mshr_req_cnt[replay_mshr]) begin
                        mshr_valid[replay_mshr]    <= 1'b0;
                        mshr_ar_sent[replay_mshr]  <= 1'b0;
                        mshr_beat_cnt[replay_mshr] <= 3'd0;
                        mshr_req_cnt[replay_mshr]  <= 3'd0;
                        replay_active              <= 1'b0;
                    end else begin
                        replay_idx <= replay_idx + 3'd1;
                    end
                end
            end else if (inst_ready) begin
                logic [3:0] st;
                st = mshr_set[inst_mshr];
                if (inst_needs_wb) begin
                    wb_valid[wb_wptr] <= 1'b1;
                    wb_laddr[wb_wptr] <= {c_tag[st][inst_way], st};
                    for (int k = 0; k < 4; k++) wb_data[wb_wptr][k] <= c_data[st][inst_way][k];
                    wb_wptr <= ~wb_wptr;
                    wb_push  = 1'b1;
                end
                c_valid[st][inst_way] <= 1'b1;
                c_dirty[st][inst_way] <= 1'b0;
                c_tag[st][inst_way]   <= mshr_tag[inst_mshr];
                for (int k = 0; k < 4; k++) c_data[st][inst_way][k] <= mshr_line[inst_mshr][k];
                c_lru[st]             <= ~inst_way;

                replay_active <= 1'b1;
                replay_mshr   <= inst_mshr;
                replay_way    <= inst_way;
                replay_idx    <= 3'd0;
            end else if (cpu_req_hs) begin
                if (req_hit) begin
                    // Cache Hit (works even while 4 MSHRs are stalled on AXI4!)
                    c_lru[req_set] <= ~hit_way;
                    rsp_push        = 1'b1;
                    rsp_push_id     = cpu_req_id;
                    rsp_push_wr     = cpu_req_write;
                    if (cpu_req_write) begin
                        c_data[req_set][hit_way][req_woff] <= apply_strb(c_data[req_set][hit_way][req_woff], cpu_req_wdata, cpu_req_wstrb);
                        c_dirty[req_set][hit_way]          <= 1'b1;
                        rsp_push_dat                        = 32'd0;
                    end else begin
                        rsp_push_dat                        = c_data[req_set][hit_way][req_woff];
                    end
                end else if (mshr_line_hit) begin
                    // Secondary Miss Coalescing into existing MSHR!
                    logic [1:0] midx;
                    logic [1:0] slot;
                    midx = mshr_hit_idx;
                    slot = mshr_req_cnt[midx][1:0];
                    mshr_req_id[midx][slot]   <= cpu_req_id;
                    mshr_req_wr[midx][slot]   <= cpu_req_write;
                    mshr_req_woff[midx][slot] <= req_woff;
                    mshr_req_wdat[midx][slot] <= cpu_req_wdata;
                    mshr_req_strb[midx][slot] <= cpu_req_wstrb;
                    mshr_req_cnt[midx]        <= mshr_req_cnt[midx] + 3'd1;
                end else begin
                    // Primary Miss Allocation into free MSHR!
                    logic [1:0] midx;
                    midx = mshr_free_idx;
                    mshr_valid[midx]       <= 1'b1;
                    mshr_tag[midx]         <= req_tag;
                    mshr_set[midx]         <= req_set;
                    mshr_ar_sent[midx]     <= 1'b0;
                    mshr_beat_cnt[midx]    <= 3'd0;
                    mshr_req_cnt[midx]     <= 3'd1;
                    mshr_req_id[midx][0]   <= cpu_req_id;
                    mshr_req_wr[midx][0]   <= cpu_req_write;
                    mshr_req_woff[midx][0] <= req_woff;
                    mshr_req_wdat[midx][0] <= cpu_req_wdata;
                    mshr_req_strb[midx][0] <= cpu_req_wstrb;
                end
            end

            // Update WB count
            case ({wb_push, wb_pop})
                2'b10:   wb_cnt <= wb_cnt + 2'd1;
                2'b01:   wb_cnt <= wb_cnt - 2'd1;
                default: wb_cnt <= wb_cnt;
            endcase

            // Update CPU Response FIFO
            if (rsp_push) begin
                rsp_id_mem[rsp_wptr]  <= rsp_push_id;
                rsp_wr_mem[rsp_wptr]  <= rsp_push_wr;
                rsp_dat_mem[rsp_wptr] <= rsp_push_dat;
                rsp_wptr              <= rsp_wptr + 4'd1;
            end
            if (cpu_rsp_hs) rsp_rptr <= rsp_rptr + 4'd1;
            case ({rsp_push, cpu_rsp_hs})
                2'b10:   rsp_cnt <= rsp_cnt + 5'd1;
                2'b01:   rsp_cnt <= rsp_cnt - 5'd1;
                default: rsp_cnt <= rsp_cnt;
            endcase
        end
    end

endmodule
