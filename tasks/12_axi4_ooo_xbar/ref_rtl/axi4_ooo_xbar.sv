`timescale 1ns/1ps

module axi4_ooo_xbar #(
    parameter int NUM_MASTERS     = 4,
    parameter int NUM_SLAVES      = 4,
    parameter int ADDR_WIDTH      = 32,
    parameter int DATA_WIDTH      = 32,
    parameter int M_ID_WIDTH      = 4,
    parameter int S_ID_WIDTH      = 6,
    parameter int MAX_OUTSTANDING = 4
) (
    input  logic                                    clk,
    input  logic                                    rst_n,
    // Upstream Master Ports
    input  logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_awid,
    input  logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_awaddr,
    input  logic [NUM_MASTERS*8-1:0]                m_awlen,
    input  logic [NUM_MASTERS*3-1:0]                m_awsize,
    input  logic [NUM_MASTERS*2-1:0]                m_awburst,
    input  logic [NUM_MASTERS-1:0]                  m_awvalid,
    output logic [NUM_MASTERS-1:0]                  m_awready,
    input  logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_wdata,
    input  logic [NUM_MASTERS*(DATA_WIDTH/8)-1:0]   m_wstrb,
    input  logic [NUM_MASTERS-1:0]                  m_wlast,
    input  logic [NUM_MASTERS-1:0]                  m_wvalid,
    output logic [NUM_MASTERS-1:0]                  m_wready,
    output logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_bid,
    output logic [NUM_MASTERS*2-1:0]                m_bresp,
    output logic [NUM_MASTERS-1:0]                  m_bvalid,
    input  logic [NUM_MASTERS-1:0]                  m_bready,
    input  logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_arid,
    input  logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_araddr,
    input  logic [NUM_MASTERS*8-1:0]                m_arlen,
    input  logic [NUM_MASTERS*3-1:0]                m_arsize,
    input  logic [NUM_MASTERS*2-1:0]                m_arburst,
    input  logic [NUM_MASTERS-1:0]                  m_arvalid,
    output logic [NUM_MASTERS-1:0]                  m_arready,
    output logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_rid,
    output logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_rdata,
    output logic [NUM_MASTERS*2-1:0]                m_rresp,
    output logic [NUM_MASTERS-1:0]                  m_rlast,
    output logic [NUM_MASTERS-1:0]                  m_rvalid,
    input  logic [NUM_MASTERS-1:0]                  m_rready,
    // Downstream Slave Ports
    output logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_awid,
    output logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_awaddr,
    output logic [NUM_SLAVES*8-1:0]                 s_awlen,
    output logic [NUM_SLAVES*3-1:0]                 s_awsize,
    output logic [NUM_SLAVES*2-1:0]                 s_awburst,
    output logic [NUM_SLAVES-1:0]                   s_awvalid,
    input  logic [NUM_SLAVES-1:0]                   s_awready,
    output logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_wdata,
    output logic [NUM_SLAVES*(DATA_WIDTH/8)-1:0]    s_wstrb,
    output logic [NUM_SLAVES-1:0]                   s_wlast,
    output logic [NUM_SLAVES-1:0]                   s_wvalid,
    input  logic [NUM_SLAVES-1:0]                   s_wready,
    input  logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_bid,
    input  logic [NUM_SLAVES*2-1:0]                 s_bresp,
    input  logic [NUM_SLAVES-1:0]                   s_bvalid,
    output logic [NUM_SLAVES-1:0]                   s_bready,
    output logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_arid,
    output logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_araddr,
    output logic [NUM_SLAVES*8-1:0]                 s_arlen,
    output logic [NUM_SLAVES*3-1:0]                 s_arsize,
    output logic [NUM_SLAVES*2-1:0]                 s_arburst,
    output logic [NUM_SLAVES-1:0]                   s_arvalid,
    input  logic [NUM_SLAVES-1:0]                   s_arready,
    input  logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_rid,
    input  logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_rdata,
    input  logic [NUM_SLAVES*2-1:0]                 s_rresp,
    input  logic [NUM_SLAVES-1:0]                   s_rlast,
    input  logic [NUM_SLAVES-1:0]                   s_rvalid,
    output logic [NUM_SLAVES-1:0]                   s_rready
);

    localparam int STRB_WIDTH = DATA_WIDTH / 8;
    localparam int TARGET_DECERR = NUM_SLAVES; // 3'd4
    localparam int SLV_W_DEPTH = 16;           // >= NUM_MASTERS * MAX_OUTSTANDING

    logic rst_seen;

    // -------------------------------------------------------------------------
    // Helper: Decode target (0..3 = Slave 0..3, 4 = DECERR)
    // -------------------------------------------------------------------------
    function automatic logic [2:0] decode_target(input logic [ADDR_WIDTH-1:0] addr);
        if (addr[ADDR_WIDTH-1:16] < NUM_SLAVES) decode_target = {1'b0, addr[17:16]};
        else                                    decode_target = 3'd4;
    endfunction

    // Helper: Fair Round-Robin picker (4-way and 5-way)
    function automatic logic [2:0] rr_pick4(input logic [3:0] req, input logic [1:0] ptr, output logic found);
        logic [1:0] idx;
        found    = 1'b0;
        rr_pick4 = 3'd0;
        for (int k = 0; k < 4; k++) begin
            idx = ptr + k[1:0];
            if (!found && req[idx]) begin
                found    = 1'b1;
                rr_pick4 = {1'b0, idx};
            end
        end
    endfunction

    function automatic logic [2:0] rr_pick5(input logic [4:0] req, input logic [2:0] ptr, output logic found);
        logic [3:0] sum;
        logic [2:0] idx;
        found    = 1'b0;
        rr_pick5 = 3'd0;
        for (int k = 0; k < 5; k++) begin
            sum = {1'b0, ptr} + k[3:0];
            idx = (sum >= 4'd5) ? (sum[2:0] - 3'd5) : sum[2:0];
            if (!found && req[idx]) begin
                found    = 1'b1;
                rr_pick5 = idx;
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Per-Master Outstanding & Same-ID Ordering Tables (Reads and Writes)
    // -------------------------------------------------------------------------
    logic                  rd_trk_valid  [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [M_ID_WIDTH-1:0] rd_trk_id     [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [2:0]            rd_trk_target [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [2:0]            rd_trk_cnt    [0:NUM_MASTERS-1];

    logic                  wr_trk_valid  [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [M_ID_WIDTH-1:0] wr_trk_id     [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [2:0]            wr_trk_target [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [2:0]            wr_trk_cnt    [0:NUM_MASTERS-1];

    // -------------------------------------------------------------------------
    // Per-Master W-Route FIFO (depth = MAX_OUTSTANDING)
    // -------------------------------------------------------------------------
    logic [2:0]            m_wroute_tgt  [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [M_ID_WIDTH-1:0] m_wroute_id   [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [1:0]            m_wroute_wptr [0:NUM_MASTERS-1];
    logic [1:0]            m_wroute_rptr [0:NUM_MASTERS-1];
    logic [2:0]            m_wroute_cnt  [0:NUM_MASTERS-1];

    // -------------------------------------------------------------------------
    // Per-Slave W-Owner FIFO (depth = 16, records originating master in AW order)
    // -------------------------------------------------------------------------
    logic [1:0]            s_wowner_m    [0:NUM_SLAVES-1][0:SLV_W_DEPTH-1];
    logic [3:0]            s_wowner_wptr [0:NUM_SLAVES-1];
    logic [3:0]            s_wowner_rptr [0:NUM_SLAVES-1];
    logic [4:0]            s_wowner_cnt  [0:NUM_SLAVES-1];

    // -------------------------------------------------------------------------
    // Per-Master Local DECERR Read & Write Responders
    // -------------------------------------------------------------------------
    logic [M_ID_WIDTH-1:0] dec_r_id      [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [7:0]            dec_r_len     [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [1:0]            dec_r_wptr    [0:NUM_MASTERS-1];
    logic [1:0]            dec_r_rptr    [0:NUM_MASTERS-1];
    logic [2:0]            dec_r_cnt     [0:NUM_MASTERS-1];
    logic [7:0]            dec_r_beat    [0:NUM_MASTERS-1];

    logic [M_ID_WIDTH-1:0] dec_b_id      [0:NUM_MASTERS-1][0:MAX_OUTSTANDING-1];
    logic [1:0]            dec_b_wptr    [0:NUM_MASTERS-1];
    logic [1:0]            dec_b_rptr    [0:NUM_MASTERS-1];
    logic [2:0]            dec_b_cnt     [0:NUM_MASTERS-1];

    // -------------------------------------------------------------------------
    // Sticky Round-Robin Arbiter States (AW, AR per slave; B, R per master)
    // -------------------------------------------------------------------------
    logic [1:0] aw_rr_ptr [0:NUM_SLAVES-1];
    logic       aw_lock   [0:NUM_SLAVES-1];
    logic [1:0] aw_lock_m [0:NUM_SLAVES-1];

    logic [1:0] ar_rr_ptr [0:NUM_SLAVES-1];
    logic       ar_lock   [0:NUM_SLAVES-1];
    logic [1:0] ar_lock_m [0:NUM_SLAVES-1];

    logic [2:0] b_rr_ptr  [0:NUM_MASTERS-1];
    logic       b_lock    [0:NUM_MASTERS-1];
    logic [2:0] b_lock_s  [0:NUM_MASTERS-1];

    logic [2:0] r_rr_ptr  [0:NUM_MASTERS-1];
    logic       r_lock    [0:NUM_MASTERS-1];
    logic [2:0] r_lock_s  [0:NUM_MASTERS-1];

    // -------------------------------------------------------------------------
    // Eligibility Checks (Same-ID Ordering & Capacity)
    // -------------------------------------------------------------------------
    logic [2:0] m_aw_tgt [0:NUM_MASTERS-1];
    logic [2:0] m_ar_tgt [0:NUM_MASTERS-1];
    logic [NUM_MASTERS-1:0] m_aw_elig;
    logic [NUM_MASTERS-1:0] m_ar_elig;

    always_comb begin
        for (int m = 0; m < NUM_MASTERS; m++) begin
            logic [M_ID_WIDTH-1:0] awid_m, arid_m;
            logic same_id_diff_wr, same_id_diff_rd;
            m_aw_tgt[m] = decode_target(m_awaddr[m*ADDR_WIDTH +: ADDR_WIDTH]);
            m_ar_tgt[m] = decode_target(m_araddr[m*ADDR_WIDTH +: ADDR_WIDTH]);
            awid_m      = m_awid[m*M_ID_WIDTH +: M_ID_WIDTH];
            arid_m      = m_arid[m*M_ID_WIDTH +: M_ID_WIDTH];

            same_id_diff_wr = 1'b0;
            same_id_diff_rd = 1'b0;
            for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                if (wr_trk_valid[m][e] && (wr_trk_id[m][e] == awid_m) && (wr_trk_target[m][e] != m_aw_tgt[m])) begin
                    same_id_diff_wr = 1'b1;
                end
                if (rd_trk_valid[m][e] && (rd_trk_id[m][e] == arid_m) && (rd_trk_target[m][e] != m_ar_tgt[m])) begin
                    same_id_diff_rd = 1'b1;
                end
            end

            m_aw_elig[m] = rst_seen && m_awvalid[m] &&
                           (wr_trk_cnt[m] < MAX_OUTSTANDING) &&
                           (m_wroute_cnt[m] < MAX_OUTSTANDING) &&
                           !same_id_diff_wr;

            m_ar_elig[m] = rst_seen && m_arvalid[m] &&
                           (rd_trk_cnt[m] < MAX_OUTSTANDING) &&
                           !same_id_diff_rd &&
                           ((m_ar_tgt[m] != TARGET_DECERR) || (dec_r_cnt[m] < MAX_OUTSTANDING));
        end
    end

    // -------------------------------------------------------------------------
    // AW Channel Routing & Per-Slave Arbitration
    // -------------------------------------------------------------------------
    logic [NUM_SLAVES-1:0] aw_gnt_v;
    logic [1:0]            aw_gnt_m [0:NUM_SLAVES-1];

    always_comb begin
        m_awready = '0;
        s_awvalid = '0;
        s_awid    = '0;
        s_awaddr  = '0;
        s_awlen   = '0;
        s_awsize  = '0;
        s_awburst = '0;

        for (int s = 0; s < NUM_SLAVES; s++) begin
            logic [3:0] req;
            logic       fnd;
            logic [2:0] pick;
            req = 4'b0;
            for (int m = 0; m < NUM_MASTERS; m++) begin
                if (m_aw_elig[m] && (m_aw_tgt[m] == s[2:0]) && (s_wowner_cnt[s] < SLV_W_DEPTH)) begin
                    req[m] = 1'b1;
                end
            end
            if (aw_lock[s]) begin
                aw_gnt_v[s] = 1'b1;
                aw_gnt_m[s] = aw_lock_m[s];
            end else begin
                pick        = rr_pick4(req, aw_rr_ptr[s], fnd);
                aw_gnt_v[s] = fnd;
                aw_gnt_m[s] = pick[1:0];
            end

            if (aw_gnt_v[s]) begin
                int gm;
                gm = int'(aw_gnt_m[s]);
                s_awvalid[s]                       = 1'b1;
                s_awid[s*S_ID_WIDTH +: S_ID_WIDTH] = {aw_gnt_m[s], m_awid[gm*M_ID_WIDTH +: M_ID_WIDTH]};
                s_awaddr[s*ADDR_WIDTH +: ADDR_WIDTH] = m_awaddr[gm*ADDR_WIDTH +: ADDR_WIDTH];
                s_awlen[s*8 +: 8]                  = m_awlen[gm*8 +: 8];
                s_awsize[s*3 +: 3]                 = m_awsize[gm*3 +: 3];
                s_awburst[s*2 +: 2]                = m_awburst[gm*2 +: 2];
                if (s_awready[s]) m_awready[gm]    = 1'b1;
            end
        end

        // Unmapped DECERR AW accepted immediately into master's W-route FIFO
        for (int m = 0; m < NUM_MASTERS; m++) begin
            if (m_aw_elig[m] && (m_aw_tgt[m] == TARGET_DECERR)) begin
                m_awready[m] = 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // W Channel Routing (Strict Per-Slave AW Order + Local DECERR Drain)
    // -------------------------------------------------------------------------
    always_comb begin
        m_wready = '0;
        s_wvalid = '0;
        s_wdata  = '0;
        s_wstrb  = '0;
        s_wlast  = '0;

        for (int s = 0; s < NUM_SLAVES; s++) begin
            if (rst_seen && s_wowner_cnt[s] > 0) begin
                logic [1:0] om;
                om = s_wowner_m[s][s_wowner_rptr[s]];
                if ((m_wroute_cnt[om] > 0) && (m_wroute_tgt[om][m_wroute_rptr[om]] == s[2:0])) begin
                    s_wvalid[s]                        = m_wvalid[om];
                    s_wdata[s*DATA_WIDTH +: DATA_WIDTH] = m_wdata[om*DATA_WIDTH +: DATA_WIDTH];
                    s_wstrb[s*STRB_WIDTH +: STRB_WIDTH] = m_wstrb[om*STRB_WIDTH +: STRB_WIDTH];
                    s_wlast[s]                         = m_wlast[om];
                    m_wready[om]                       = s_wready[s];
                end
            end
        end

        for (int m = 0; m < NUM_MASTERS; m++) begin
            if (rst_seen && (m_wroute_cnt[m] > 0) && (m_wroute_tgt[m][m_wroute_rptr[m]] == TARGET_DECERR)) begin
                // Drain W beats locally; on WLAST ensure dec_b FIFO has room
                if (!m_wlast[m] || (dec_b_cnt[m] < MAX_OUTSTANDING)) begin
                    m_wready[m] = 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // AR Channel Routing & Per-Slave Arbitration
    // -------------------------------------------------------------------------
    logic [NUM_SLAVES-1:0] ar_gnt_v;
    logic [1:0]            ar_gnt_m [0:NUM_SLAVES-1];

    always_comb begin
        m_arready = '0;
        s_arvalid = '0;
        s_arid    = '0;
        s_araddr  = '0;
        s_arlen   = '0;
        s_arsize  = '0;
        s_arburst = '0;

        for (int s = 0; s < NUM_SLAVES; s++) begin
            logic [3:0] req;
            logic       fnd;
            logic [2:0] pick;
            req = 4'b0;
            for (int m = 0; m < NUM_MASTERS; m++) begin
                if (m_ar_elig[m] && (m_ar_tgt[m] == s[2:0])) req[m] = 1'b1;
            end
            if (ar_lock[s]) begin
                ar_gnt_v[s] = 1'b1;
                ar_gnt_m[s] = ar_lock_m[s];
            end else begin
                pick        = rr_pick4(req, ar_rr_ptr[s], fnd);
                ar_gnt_v[s] = fnd;
                ar_gnt_m[s] = pick[1:0];
            end

            if (ar_gnt_v[s]) begin
                int gm;
                gm = int'(ar_gnt_m[s]);
                s_arvalid[s]                         = 1'b1;
                s_arid[s*S_ID_WIDTH +: S_ID_WIDTH]   = {ar_gnt_m[s], m_arid[gm*M_ID_WIDTH +: M_ID_WIDTH]};
                s_araddr[s*ADDR_WIDTH +: ADDR_WIDTH] = m_araddr[gm*ADDR_WIDTH +: ADDR_WIDTH];
                s_arlen[s*8 +: 8]                    = m_arlen[gm*8 +: 8];
                s_arsize[s*3 +: 3]                   = m_arsize[gm*3 +: 3];
                s_arburst[s*2 +: 2]                  = m_arburst[gm*2 +: 2];
                if (s_arready[s]) m_arready[gm]      = 1'b1;
            end
        end

        for (int m = 0; m < NUM_MASTERS; m++) begin
            if (m_ar_elig[m] && (m_ar_tgt[m] == TARGET_DECERR)) begin
                m_arready[m] = 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // B Channel Routing & Per-Master 5-Way Arbitration (Slaves 0..3 + DECERR)
    // -------------------------------------------------------------------------
    logic [NUM_MASTERS-1:0] b_gnt_v;
    logic [2:0]             b_gnt_s [0:NUM_MASTERS-1];

    always_comb begin
        m_bvalid = '0;
        m_bid    = '0;
        m_bresp  = '0;
        s_bready = '0;

        for (int m = 0; m < NUM_MASTERS; m++) begin
            logic [4:0] req;
            logic       fnd;
            logic [2:0] pick;
            req = 5'b0;
            for (int s = 0; s < NUM_SLAVES; s++) begin
                logic [S_ID_WIDTH-1:0] sbid;
                sbid = s_bid[s*S_ID_WIDTH +: S_ID_WIDTH];
                if (rst_seen && s_bvalid[s] && (sbid[S_ID_WIDTH-1:M_ID_WIDTH] == m[1:0])) begin
                    req[s] = 1'b1;
                end
            end
            if (rst_seen && (dec_b_cnt[m] > 0)) req[4] = 1'b1;

            if (b_lock[m]) begin
                b_gnt_v[m] = 1'b1;
                b_gnt_s[m] = b_lock_s[m];
            end else begin
                pick       = rr_pick5(req, b_rr_ptr[m], fnd);
                b_gnt_v[m] = fnd;
                b_gnt_s[m] = pick;
            end

            if (b_gnt_v[m]) begin
                m_bvalid[m] = 1'b1;
                if (b_gnt_s[m] == 3'd4) begin
                    m_bid[m*M_ID_WIDTH +: M_ID_WIDTH] = dec_b_id[m][dec_b_rptr[m]];
                    m_bresp[m*2 +: 2]                 = 2'b11; // DECERR
                end else begin
                    int gs;
                    logic [S_ID_WIDTH-1:0] sbid;
                    gs   = int'(b_gnt_s[m]);
                    sbid = s_bid[gs*S_ID_WIDTH +: S_ID_WIDTH];
                    m_bid[m*M_ID_WIDTH +: M_ID_WIDTH] = sbid[M_ID_WIDTH-1:0];
                    m_bresp[m*2 +: 2]                 = s_bresp[gs*2 +: 2];
                    if (m_bready[m]) s_bready[gs]     = 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // R Channel Routing & Per-Master 5-Way Arbitration (Slaves 0..3 + DECERR)
    // -------------------------------------------------------------------------
    logic [NUM_MASTERS-1:0] r_gnt_v;
    logic [2:0]             r_gnt_s [0:NUM_MASTERS-1];

    always_comb begin
        m_rvalid = '0;
        m_rid    = '0;
        m_rdata  = '0;
        m_rresp  = '0;
        m_rlast  = '0;
        s_rready = '0;

        for (int m = 0; m < NUM_MASTERS; m++) begin
            logic [4:0] req;
            logic       fnd;
            logic [2:0] pick;
            req = 5'b0;
            for (int s = 0; s < NUM_SLAVES; s++) begin
                logic [S_ID_WIDTH-1:0] srid;
                srid = s_rid[s*S_ID_WIDTH +: S_ID_WIDTH];
                if (rst_seen && s_rvalid[s] && (srid[S_ID_WIDTH-1:M_ID_WIDTH] == m[1:0])) begin
                    req[s] = 1'b1;
                end
            end
            if (rst_seen && (dec_r_cnt[m] > 0)) req[4] = 1'b1;

            if (r_lock[m]) begin
                r_gnt_v[m] = 1'b1;
                r_gnt_s[m] = r_lock_s[m];
            end else begin
                pick       = rr_pick5(req, r_rr_ptr[m], fnd);
                r_gnt_v[m] = fnd;
                r_gnt_s[m] = pick;
            end

            if (r_gnt_v[m]) begin
                m_rvalid[m] = 1'b1;
                if (r_gnt_s[m] == 3'd4) begin
                    m_rid[m*M_ID_WIDTH +: M_ID_WIDTH]   = dec_r_id[m][dec_r_rptr[m]];
                    m_rdata[m*DATA_WIDTH +: DATA_WIDTH] = '0;
                    m_rresp[m*2 +: 2]                   = 2'b11; // DECERR
                    m_rlast[m]                          = (dec_r_beat[m] == dec_r_len[m][dec_r_rptr[m]]);
                end else begin
                    int gs;
                    logic [S_ID_WIDTH-1:0] srid;
                    gs   = int'(r_gnt_s[m]);
                    srid = s_rid[gs*S_ID_WIDTH +: S_ID_WIDTH];
                    m_rid[m*M_ID_WIDTH +: M_ID_WIDTH]   = srid[M_ID_WIDTH-1:0];
                    m_rdata[m*DATA_WIDTH +: DATA_WIDTH] = s_rdata[gs*DATA_WIDTH +: DATA_WIDTH];
                    m_rresp[m*2 +: 2]                   = s_rresp[gs*2 +: 2];
                    m_rlast[m]                          = s_rlast[gs];
                    if (m_rready[m]) s_rready[gs]       = 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Sequential State Updates
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen <= 1'b0;
            for (int m = 0; m < NUM_MASTERS; m++) begin
                rd_trk_cnt[m]    <= 3'd0;
                wr_trk_cnt[m]    <= 3'd0;
                m_wroute_wptr[m] <= 2'd0;
                m_wroute_rptr[m] <= 2'd0;
                m_wroute_cnt[m]  <= 3'd0;
                dec_r_wptr[m]    <= 2'd0;
                dec_r_rptr[m]    <= 2'd0;
                dec_r_cnt[m]     <= 3'd0;
                dec_r_beat[m]    <= 8'd0;
                dec_b_wptr[m]    <= 2'd0;
                dec_b_rptr[m]    <= 2'd0;
                dec_b_cnt[m]     <= 3'd0;
                b_rr_ptr[m]      <= 3'd0;
                b_lock[m]        <= 1'b0;
                b_lock_s[m]      <= 3'd0;
                r_rr_ptr[m]      <= 3'd0;
                r_lock[m]        <= 1'b0;
                r_lock_s[m]      <= 3'd0;
                for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                    rd_trk_valid[m][e]  <= 1'b0;
                    rd_trk_id[m][e]     <= '0;
                    rd_trk_target[m][e] <= 3'd0;
                    wr_trk_valid[m][e]  <= 1'b0;
                    wr_trk_id[m][e]     <= '0;
                    wr_trk_target[m][e] <= 3'd0;
                    m_wroute_tgt[m][e]  <= 3'd0;
                    m_wroute_id[m][e]   <= '0;
                    dec_r_id[m][e]      <= '0;
                    dec_r_len[m][e]     <= 8'd0;
                    dec_b_id[m][e]      <= '0;
                end
            end
            for (int s = 0; s < NUM_SLAVES; s++) begin
                s_wowner_wptr[s] <= 4'd0;
                s_wowner_rptr[s] <= 4'd0;
                s_wowner_cnt[s]  <= 5'd0;
                aw_rr_ptr[s]     <= 2'd0;
                aw_lock[s]       <= 1'b0;
                aw_lock_m[s]     <= 2'd0;
                ar_rr_ptr[s]     <= 2'd0;
                ar_lock[s]       <= 1'b0;
                ar_lock_m[s]     <= 2'd0;
                for (int k = 0; k < SLV_W_DEPTH; k++) s_wowner_m[s][k] <= 2'd0;
            end
        end else begin
            rst_seen <= 1'b1;

            // --- Per-Slave AW/AR Sticky Locks, RR Pointers, & W-Owner FIFOs ---
            for (int s = 0; s < NUM_SLAVES; s++) begin
                logic s_aw_hs, s_w_last_hs, s_ar_hs;
                s_aw_hs     = s_awvalid[s] && s_awready[s];
                s_w_last_hs = s_wvalid[s]  && s_wready[s] && s_wlast[s];
                s_ar_hs     = s_arvalid[s] && s_arready[s];

                if (s_awvalid[s] && !s_awready[s]) begin
                    aw_lock[s]   <= 1'b1;
                    aw_lock_m[s] <= aw_gnt_m[s];
                end else if (s_aw_hs) begin
                    aw_lock[s]   <= 1'b0;
                    aw_rr_ptr[s] <= aw_gnt_m[s] + 2'd1;
                end

                if (s_arvalid[s] && !s_arready[s]) begin
                    ar_lock[s]   <= 1'b1;
                    ar_lock_m[s] <= ar_gnt_m[s];
                end else if (s_ar_hs) begin
                    ar_lock[s]   <= 1'b0;
                    ar_rr_ptr[s] <= ar_gnt_m[s] + 2'd1;
                end

                if (s_aw_hs) begin
                    s_wowner_m[s][s_wowner_wptr[s]] <= aw_gnt_m[s];
                    s_wowner_wptr[s]                <= s_wowner_wptr[s] + 4'd1;
                end
                if (s_w_last_hs) begin
                    s_wowner_rptr[s] <= s_wowner_rptr[s] + 4'd1;
                end
                case ({s_aw_hs, s_w_last_hs})
                    2'b10:   s_wowner_cnt[s] <= s_wowner_cnt[s] + 5'd1;
                    2'b01:   s_wowner_cnt[s] <= s_wowner_cnt[s] - 5'd1;
                    default: s_wowner_cnt[s] <= s_wowner_cnt[s];
                endcase
            end

            // --- Per-Master Trackers, W-Route FIFOs, DECERR FIFOs, B/R Locks ---
            for (int m = 0; m < NUM_MASTERS; m++) begin
                logic m_aw_hs, m_w_last_hs, m_b_hs, m_ar_hs, m_r_hs, m_r_last_hs;
                logic dec_b_push, dec_b_pop, dec_r_push, dec_r_pop;
                logic [M_ID_WIDTH-1:0] awid_m, bid_m, arid_m, rid_m;

                m_aw_hs     = m_awvalid[m] && m_awready[m];
                m_w_last_hs = m_wvalid[m]  && m_wready[m] && m_wlast[m];
                m_b_hs      = m_bvalid[m]  && m_bready[m];
                m_ar_hs     = m_arvalid[m] && m_arready[m];
                m_r_hs      = m_rvalid[m]  && m_rready[m];
                m_r_last_hs = m_r_hs && m_rlast[m];

                awid_m = m_awid[m*M_ID_WIDTH +: M_ID_WIDTH];
                bid_m  = m_bid[m*M_ID_WIDTH +: M_ID_WIDTH];
                arid_m = m_arid[m*M_ID_WIDTH +: M_ID_WIDTH];
                rid_m  = m_rid[m*M_ID_WIDTH +: M_ID_WIDTH];

                // B & R sticky locks & RR pointers
                if (m_bvalid[m] && !m_bready[m]) begin
                    b_lock[m]   <= 1'b1;
                    b_lock_s[m] <= b_gnt_s[m];
                end else if (m_b_hs) begin
                    b_lock[m]   <= 1'b0;
                    b_rr_ptr[m] <= (b_gnt_s[m] == 3'd4) ? 3'd0 : (b_gnt_s[m] + 3'd1);
                end

                if (m_rvalid[m] && !m_rready[m]) begin
                    r_lock[m]   <= 1'b1;
                    r_lock_s[m] <= r_gnt_s[m];
                end else if (m_r_hs) begin
                    r_lock[m]   <= 1'b0;
                    r_rr_ptr[m] <= (r_gnt_s[m] == 3'd4) ? 3'd0 : (r_gnt_s[m] + 3'd1);
                end

                // W-Route FIFO
                if (m_aw_hs) begin
                    m_wroute_tgt[m][m_wroute_wptr[m]] <= m_aw_tgt[m];
                    m_wroute_id[m][m_wroute_wptr[m]]  <= awid_m;
                    m_wroute_wptr[m]                  <= m_wroute_wptr[m] + 2'd1;
                end
                if (m_w_last_hs) begin
                    m_wroute_rptr[m] <= m_wroute_rptr[m] + 2'd1;
                end
                case ({m_aw_hs, m_w_last_hs})
                    2'b10:   m_wroute_cnt[m] <= m_wroute_cnt[m] + 3'd1;
                    2'b01:   m_wroute_cnt[m] <= m_wroute_cnt[m] - 3'd1;
                    default: m_wroute_cnt[m] <= m_wroute_cnt[m];
                endcase

                // Local DECERR B FIFO
                dec_b_push = m_w_last_hs && (m_wroute_cnt[m] > 0) && (m_wroute_tgt[m][m_wroute_rptr[m]] == TARGET_DECERR);
                dec_b_pop  = m_b_hs && (b_gnt_s[m] == 3'd4);
                if (dec_b_push) begin
                    dec_b_id[m][dec_b_wptr[m]] <= m_wroute_id[m][m_wroute_rptr[m]];
                    dec_b_wptr[m]              <= dec_b_wptr[m] + 2'd1;
                end
                if (dec_b_pop) dec_b_rptr[m] <= dec_b_rptr[m] + 2'd1;
                case ({dec_b_push, dec_b_pop})
                    2'b10:   dec_b_cnt[m] <= dec_b_cnt[m] + 3'd1;
                    2'b01:   dec_b_cnt[m] <= dec_b_cnt[m] - 3'd1;
                    default: dec_b_cnt[m] <= dec_b_cnt[m];
                endcase

                // Local DECERR R FIFO
                dec_r_push = m_ar_hs && (m_ar_tgt[m] == TARGET_DECERR);
                dec_r_pop  = m_r_last_hs && (r_gnt_s[m] == 3'd4);
                if (dec_r_push) begin
                    dec_r_id[m][dec_r_wptr[m]]  <= arid_m;
                    dec_r_len[m][dec_r_wptr[m]] <= m_arlen[m*8 +: 8];
                    dec_r_wptr[m]               <= dec_r_wptr[m] + 2'd1;
                end
                if (m_r_hs && (r_gnt_s[m] == 3'd4)) begin
                    if (m_rlast[m]) begin
                        dec_r_rptr[m] <= dec_r_rptr[m] + 2'd1;
                        dec_r_beat[m] <= 8'd0;
                    end else begin
                        dec_r_beat[m] <= dec_r_beat[m] + 8'd1;
                    end
                end
                case ({dec_r_push, dec_r_pop})
                    2'b10:   dec_r_cnt[m] <= dec_r_cnt[m] + 3'd1;
                    2'b01:   dec_r_cnt[m] <= dec_r_cnt[m] - 3'd1;
                    default: dec_r_cnt[m] <= dec_r_cnt[m];
                endcase

                // Write Outstanding Tracker (allocate on m_aw_hs, free 1 matching slot on m_b_hs)
                begin
                    logic alloc_done, free_done;
                    int   freed_slot;
                    alloc_done = 1'b0;
                    free_done  = 1'b0;
                    freed_slot = -1;
                    if (m_b_hs) begin
                        for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                            if (!free_done && wr_trk_valid[m][e] && (wr_trk_id[m][e] == bid_m)) begin
                                wr_trk_valid[m][e] <= 1'b0;
                                free_done          = 1'b1;
                                freed_slot         = e;
                            end
                        end
                    end
                    if (m_aw_hs) begin
                        for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                            if (!alloc_done && (!wr_trk_valid[m][e] || (e == freed_slot))) begin
                                wr_trk_valid[m][e]  <= 1'b1;
                                wr_trk_id[m][e]     <= awid_m;
                                wr_trk_target[m][e] <= m_aw_tgt[m];
                                alloc_done          = 1'b1;
                            end
                        end
                    end
                    case ({m_aw_hs, m_b_hs})
                        2'b10:   wr_trk_cnt[m] <= wr_trk_cnt[m] + 3'd1;
                        2'b01:   wr_trk_cnt[m] <= wr_trk_cnt[m] - 3'd1;
                        default: wr_trk_cnt[m] <= wr_trk_cnt[m];
                    endcase
                end

                // Read Outstanding Tracker (allocate on m_ar_hs, free 1 matching slot on m_r_last_hs)
                begin
                    logic alloc_done, free_done;
                    int   freed_slot;
                    alloc_done = 1'b0;
                    free_done  = 1'b0;
                    freed_slot = -1;
                    if (m_r_last_hs) begin
                        for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                            if (!free_done && rd_trk_valid[m][e] && (rd_trk_id[m][e] == rid_m)) begin
                                rd_trk_valid[m][e] <= 1'b0;
                                free_done          = 1'b1;
                                freed_slot         = e;
                            end
                        end
                    end
                    if (m_ar_hs) begin
                        for (int e = 0; e < MAX_OUTSTANDING; e++) begin
                            if (!alloc_done && (!rd_trk_valid[m][e] || (e == freed_slot))) begin
                                rd_trk_valid[m][e]  <= 1'b1;
                                rd_trk_id[m][e]     <= arid_m;
                                rd_trk_target[m][e] <= m_ar_tgt[m];
                                alloc_done          = 1'b1;
                            end
                        end
                    end
                    case ({m_ar_hs, m_r_last_hs})
                        2'b10:   rd_trk_cnt[m] <= rd_trk_cnt[m] + 3'd1;
                        2'b01:   rd_trk_cnt[m] <= rd_trk_cnt[m] - 3'd1;
                        default: rd_trk_cnt[m] <= rd_trk_cnt[m];
                    endcase
                end
            end
        end
    end

endmodule
