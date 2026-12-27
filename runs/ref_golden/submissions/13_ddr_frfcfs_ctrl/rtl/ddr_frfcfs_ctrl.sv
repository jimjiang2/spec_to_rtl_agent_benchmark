`timescale 1ns/1ps

module ddr_frfcfs_ctrl #(
    parameter int ADDR_WIDTH  = 18,
    parameter int DATA_WIDTH  = 32,
    parameter int ID_WIDTH    = 4,
    parameter int QUEUE_DEPTH = 8,
    parameter int T_RCD       = 3,
    parameter int T_RP        = 3,
    parameter int T_RAS       = 7,
    parameter int T_CAS       = 3,
    parameter int T_WR        = 3,
    parameter int T_WTR       = 2,
    parameter int T_RTW       = 4,
    parameter int T_RFC       = 8,
    parameter int T_REFI      = 128
) (
    input  logic                    clk,
    input  logic                    rst_n,
    // Host Request Channel
    input  logic                    req_valid,
    output logic                    req_ready,
    input  logic [ID_WIDTH-1:0]     req_id,
    input  logic                    req_write,
    input  logic [ADDR_WIDTH-1:0]   req_addr,
    input  logic [DATA_WIDTH-1:0]   req_wdata,
    input  logic [DATA_WIDTH/8-1:0] req_wstrb,
    // Host Response Channel
    output logic                    rsp_valid,
    input  logic                    rsp_ready,
    output logic [ID_WIDTH-1:0]     rsp_id,
    output logic                    rsp_write,
    output logic [DATA_WIDTH-1:0]   rsp_rdata,
    // SDRAM / DDR Command & Data Interface
    output logic [2:0]              ddr_cmd,
    output logic [1:0]              ddr_bank,
    output logic [7:0]              ddr_row,
    output logic [7:0]              ddr_col,
    output logic                    ddr_pre_all,
    output logic [DATA_WIDTH-1:0]   ddr_wdata,
    output logic [DATA_WIDTH/8-1:0] ddr_wstrb,
    input  logic [DATA_WIDTH-1:0]   ddr_rdata,
    input  logic                    ddr_rvalid
);

    localparam int STRB_WIDTH = DATA_WIDTH / 8;
    localparam int RSP_DEPTH  = 16;

    localparam logic [2:0] CMD_NOP = 3'd0;
    localparam logic [2:0] CMD_ACT = 3'd1;
    localparam logic [2:0] CMD_RD  = 3'd2;
    localparam logic [2:0] CMD_WR  = 3'd3;
    localparam logic [2:0] CMD_PRE = 3'd4;
    localparam logic [2:0] CMD_REF = 3'd5;

    logic rst_seen;

    // -------------------------------------------------------------------------
    // Compacting 8-Entry Age-Ordered Lookahead Queue (index 0 = oldest)
    // -------------------------------------------------------------------------
    logic                  q_valid [0:QUEUE_DEPTH-1];
    logic [ID_WIDTH-1:0]   q_id    [0:QUEUE_DEPTH-1];
    logic                  q_write [0:QUEUE_DEPTH-1];
    logic [ADDR_WIDTH-1:0] q_addr  [0:QUEUE_DEPTH-1];
    logic [DATA_WIDTH-1:0] q_wdata [0:QUEUE_DEPTH-1];
    logic [STRB_WIDTH-1:0] q_wstrb [0:QUEUE_DEPTH-1];
    logic [3:0]            q_cnt;

    assign req_ready = rst_seen && (q_cnt < QUEUE_DEPTH);
    wire   req_hs    = req_valid && req_ready;

    // -------------------------------------------------------------------------
    // 4-Bank Open-Page State & JEDEC Timing Down-Counters
    // -------------------------------------------------------------------------
    logic       bank_open [0:3];
    logic [7:0] bank_row  [0:3];
    logic [4:0] cnt_rcd   [0:3];
    logic [4:0] cnt_rp    [0:3];
    logic [4:0] cnt_ras   [0:3];
    logic [4:0] cnt_wr    [0:3];
    logic [4:0] cnt_wtr;
    logic [4:0] cnt_rtw;
    logic [4:0] cnt_rfc;

    // Periodic Auto-Refresh Tracker
    logic [15:0] ref_timer;
    logic [3:0]  ref_pending;

    // In-flight Read ID FIFO (matches ddr_rvalid returning T_CAS cycles after CMD_RD)
    logic [ID_WIDTH-1:0] rd_id_mem  [0:RSP_DEPTH-1];
    logic [3:0]          rd_id_wptr;
    logic [3:0]          rd_id_rptr;
    logic [4:0]          inflight_rds;

    // Host Response FIFO (supports up to 2 pushes/cycle: ddr_rvalid + CMD_WR)
    logic [ID_WIDTH-1:0]   rsp_id_mem    [0:RSP_DEPTH-1];
    logic                  rsp_wr_mem    [0:RSP_DEPTH-1];
    logic [DATA_WIDTH-1:0] rsp_data_mem  [0:RSP_DEPTH-1];
    logic [3:0]            rsp_wptr;
    logic [3:0]            rsp_rptr;
    logic [4:0]            rsp_cnt;

    assign rsp_valid = rst_seen && (rsp_cnt > 5'd0);
    assign rsp_id    = rsp_valid ? rsp_id_mem[rsp_rptr]   : '0;
    assign rsp_write = rsp_valid ? rsp_wr_mem[rsp_rptr]   : 1'b0;
    assign rsp_rdata = rsp_valid ? rsp_data_mem[rsp_rptr] : '0;
    wire   rsp_hs    = rsp_valid && rsp_ready;

    // Leave >= 2 slots headroom for simultaneous CMD_WR + returning ddr_rvalid
    wire rsp_space_ok = (rsp_cnt + inflight_rds) <= (RSP_DEPTH - 2);

    // -------------------------------------------------------------------------
    // Combinational Same-Address Hazard Detection & FR-FCFS Command Selection
    // -------------------------------------------------------------------------
    logic [QUEUE_DEPTH-1:0] q_hazard;
    logic [3:0]             bank_has_hit;

    logic [2:0]             sched_cmd;
    logic [1:0]             sched_bank;
    logic [7:0]             sched_row;
    logic [7:0]             sched_col;
    logic                   sched_pre_all;
    logic [DATA_WIDTH-1:0]  sched_wdata;
    logic [STRB_WIDTH-1:0]  sched_wstrb;
    logic                   sched_issue_cas;
    logic [2:0]             sched_cas_idx;
    logic [ID_WIDTH-1:0]    sched_cas_id;

    always_comb begin
        // 1. Same-address hazard check (RAW / WAR / WAW): entry i blocked if any j < i has same addr
        for (int i = 0; i < QUEUE_DEPTH; i++) begin
            q_hazard[i] = 1'b0;
            if (q_valid[i]) begin
                for (int j = 0; j < i; j++) begin
                    if (q_valid[j] && (q_addr[j] == q_addr[i])) begin
                        q_hazard[i] = 1'b1;
                    end
                end
            end
        end

        // 2. Check which open banks currently have a hazard-free queued row-hit
        bank_has_hit = 4'b0;
        for (int i = 0; i < QUEUE_DEPTH; i++) begin
            if (q_valid[i] && !q_hazard[i]) begin
                logic [1:0] b;
                logic [7:0] r;
                b = q_addr[i][9:8];
                r = q_addr[i][17:10];
                if (bank_open[b] && (bank_row[b] == r)) begin
                    bank_has_hit[b] = 1'b1;
                end
            end
        end

        // 3. FR-FCFS Command Arbitration
        sched_cmd       = CMD_NOP;
        sched_bank      = 2'd0;
        sched_row       = 8'd0;
        sched_col       = 8'd0;
        sched_pre_all   = 1'b0;
        sched_wdata     = '0;
        sched_wstrb     = '0;
        sched_issue_cas = 1'b0;
        sched_cas_idx   = 3'd0;
        sched_cas_id    = '0;

        if (rst_seen) begin
            if (ref_pending > 4'd0) begin
                // Priority 1: Periodic Auto-Refresh Preemption
                logic any_open;
                logic all_pre_ok;
                logic all_rp_ok;
                any_open   = bank_open[0] || bank_open[1] || bank_open[2] || bank_open[3];
                all_pre_ok = 1'b1;
                all_rp_ok  = (cnt_rfc == 5'd0);
                for (int b = 0; b < 4; b++) begin
                    if (bank_open[b] && ((cnt_ras[b] != 5'd0) || (cnt_wr[b] != 5'd0))) begin
                        all_pre_ok = 1'b0;
                    end
                    if (cnt_rp[b] != 5'd0) begin
                        all_rp_ok = 1'b0;
                    end
                end

                if (any_open) begin
                    if (all_pre_ok) begin
                        sched_cmd     = CMD_PRE;
                        sched_pre_all = 1'b1;
                    end
                end else if (all_rp_ok) begin
                    sched_cmd = CMD_REF;
                end
            end else begin
                logic picked;
                picked = 1'b0;

                // Priority 2: Oldest Hazard-Free Ready Row-Hit (RD or WR)
                if (rsp_space_ok) begin
                    for (int i = 0; i < QUEUE_DEPTH; i++) begin
                        if (!picked && q_valid[i] && !q_hazard[i]) begin
                            logic [1:0] b;
                            logic [7:0] r;
                            logic [7:0] c;
                            logic       timing_ok;
                            b = q_addr[i][9:8];
                            r = q_addr[i][17:10];
                            c = q_addr[i][7:0];
                            if (bank_open[b] && (bank_row[b] == r)) begin
                                timing_ok = (cnt_rcd[b] == 5'd0) &&
                                            (q_write[i] ? (cnt_rtw == 5'd0) : (cnt_wtr == 5'd0));
                                if (timing_ok) begin
                                    picked          = 1'b1;
                                    sched_cmd       = q_write[i] ? CMD_WR : CMD_RD;
                                    sched_bank      = b;
                                    sched_row       = r;
                                    sched_col       = c;
                                    sched_wdata     = q_wdata[i];
                                    sched_wstrb     = q_wstrb[i];
                                    sched_issue_cas = 1'b1;
                                    sched_cas_idx   = i[2:0];
                                    sched_cas_id    = q_id[i];
                                end
                            end
                        end
                    end
                end

                // Priority 3: Oldest Eligible Bank Preparation (ACT closed bank, or PRE conflicting bank with no hits)
                if (!picked) begin
                    for (int i = 0; i < QUEUE_DEPTH; i++) begin
                        if (!picked && q_valid[i] && !q_hazard[i]) begin
                            logic [1:0] b;
                            logic [7:0] r;
                            b = q_addr[i][9:8];
                            r = q_addr[i][17:10];
                            if (!bank_open[b]) begin
                                if ((cnt_rp[b] == 5'd0) && (cnt_rfc == 5'd0)) begin
                                    picked     = 1'b1;
                                    sched_cmd  = CMD_ACT;
                                    sched_bank = b;
                                    sched_row  = r;
                                end
                            end else if ((bank_row[b] != r) && !bank_has_hit[b]) begin
                                if ((cnt_ras[b] == 5'd0) && (cnt_wr[b] == 5'd0)) begin
                                    picked        = 1'b1;
                                    sched_cmd     = CMD_PRE;
                                    sched_bank    = b;
                                    sched_pre_all = 1'b0;
                                end
                            end
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Registered SDRAM Command Outputs
    // -------------------------------------------------------------------------
    logic [2:0]              ddr_cmd_q;
    logic [1:0]              ddr_bank_q;
    logic [7:0]              ddr_row_q;
    logic [7:0]              ddr_col_q;
    logic                    ddr_pre_all_q;
    logic [DATA_WIDTH-1:0]   ddr_wdata_q;
    logic [STRB_WIDTH-1:0]   ddr_wstrb_q;

    assign ddr_cmd     = ddr_cmd_q;
    assign ddr_bank    = ddr_bank_q;
    assign ddr_row     = ddr_row_q;
    assign ddr_col     = ddr_col_q;
    assign ddr_pre_all = ddr_pre_all_q;
    assign ddr_wdata   = ddr_wdata_q;
    assign ddr_wstrb   = ddr_wstrb_q;

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen      <= 1'b0;
            q_cnt         <= 4'd0;
            for (int i = 0; i < QUEUE_DEPTH; i++) begin
                q_valid[i] <= 1'b0;
                q_id[i]    <= '0;
                q_write[i] <= 1'b0;
                q_addr[i]  <= '0;
                q_wdata[i] <= '0;
                q_wstrb[i] <= '0;
            end
            for (int b = 0; b < 4; b++) begin
                bank_open[b] <= 1'b0;
                bank_row[b]  <= 8'd0;
                cnt_rcd[b]   <= 5'd0;
                cnt_rp[b]    <= 5'd0;
                cnt_ras[b]   <= 5'd0;
                cnt_wr[b]    <= 5'd0;
            end
            cnt_wtr       <= 5'd0;
            cnt_rtw       <= 5'd0;
            cnt_rfc       <= 5'd0;
            ref_timer     <= 16'd0;
            ref_pending   <= 4'd0;
            rd_id_wptr    <= 4'd0;
            rd_id_rptr    <= 4'd0;
            inflight_rds  <= 5'd0;
            rsp_wptr      <= 4'd0;
            rsp_rptr      <= 4'd0;
            rsp_cnt       <= 5'd0;
            ddr_cmd_q     <= CMD_NOP;
            ddr_bank_q    <= 2'd0;
            ddr_row_q     <= 8'd0;
            ddr_col_q     <= 8'd0;
            ddr_pre_all_q <= 1'b0;
            ddr_wdata_q   <= '0;
            ddr_wstrb_q   <= '0;
        end else begin
            rst_seen <= 1'b1;

            // Default countdown decrements
            for (int b = 0; b < 4; b++) begin
                if (cnt_rcd[b] > 5'd0) cnt_rcd[b] <= cnt_rcd[b] - 5'd1;
                if (cnt_rp[b]  > 5'd0) cnt_rp[b]  <= cnt_rp[b]  - 5'd1;
                if (cnt_ras[b] > 5'd0) cnt_ras[b] <= cnt_ras[b] - 5'd1;
                if (cnt_wr[b]  > 5'd0) cnt_wr[b]  <= cnt_wr[b]  - 5'd1;
            end
            if (cnt_wtr > 5'd0) cnt_wtr <= cnt_wtr - 5'd1;
            if (cnt_rtw > 5'd0) cnt_rtw <= cnt_rtw - 5'd1;
            if (cnt_rfc > 5'd0) cnt_rfc <= cnt_rfc - 5'd1;

            // Refresh timer & pending counter
            begin
                logic ref_tick, ref_issued;
                ref_tick   = (T_REFI > 0) && (ref_timer >= (T_REFI - 1));
                ref_issued = (sched_cmd == CMD_REF);
                if (T_REFI > 0) begin
                    if (ref_tick) ref_timer <= 16'd0;
                    else          ref_timer <= ref_timer + 16'd1;
                end
                case ({ref_tick, ref_issued})
                    2'b10:   if (ref_pending < 4'd15) ref_pending <= ref_pending + 4'd1;
                    2'b01:   if (ref_pending > 4'd0)  ref_pending <= ref_pending - 4'd1;
                    default: ref_pending <= ref_pending;
                endcase
            end

            // Register scheduled SDRAM command & update bank state / timers
            ddr_cmd_q     <= sched_cmd;
            ddr_bank_q    <= sched_bank;
            ddr_row_q     <= sched_row;
            ddr_col_q     <= sched_col;
            ddr_pre_all_q <= sched_pre_all;
            ddr_wdata_q   <= sched_wdata;
            ddr_wstrb_q   <= sched_wstrb;

            case (sched_cmd)
                CMD_ACT: begin
                    bank_open[sched_bank] <= 1'b1;
                    bank_row[sched_bank]  <= sched_row;
                    cnt_rcd[sched_bank]   <= (T_RCD > 1) ? 5'(T_RCD - 1) : 5'd0;
                    cnt_ras[sched_bank]   <= (T_RAS > 1) ? 5'(T_RAS - 1) : 5'd0;
                end
                CMD_PRE: begin
                    if (sched_pre_all) begin
                        for (int b = 0; b < 4; b++) begin
                            if (bank_open[b]) begin
                                bank_open[b] <= 1'b0;
                                cnt_rp[b]    <= (T_RP > 1) ? 5'(T_RP - 1) : 5'd0;
                            end
                        end
                    end else begin
                        bank_open[sched_bank] <= 1'b0;
                        cnt_rp[sched_bank]    <= (T_RP > 1) ? 5'(T_RP - 1) : 5'd0;
                    end
                end
                CMD_RD: begin
                    cnt_rtw <= (T_RTW > 1) ? 5'(T_RTW - 1) : 5'd0;
                end
                CMD_WR: begin
                    cnt_wr[sched_bank] <= (T_WR > 1)  ? 5'(T_WR - 1)  : 5'd0;
                    cnt_wtr            <= (T_WTR > 1) ? 5'(T_WTR - 1) : 5'd0;
                end
                CMD_REF: begin
                    cnt_rfc <= (T_RFC > 1) ? 5'(T_RFC - 1) : 5'd0;
                end
                default: ;
            endcase

            // Compacting 8-Entry Lookahead Queue Update (pop sched_cas_idx, push req_hs)
            begin
                logic [3:0] new_cnt;
                new_cnt = q_cnt;
                if (sched_issue_cas) begin
                    for (int i = 0; i < QUEUE_DEPTH - 1; i++) begin
                        if (i >= int'(sched_cas_idx)) begin
                            q_valid[i] <= q_valid[i + 1];
                            q_id[i]    <= q_id[i + 1];
                            q_write[i] <= q_write[i + 1];
                            q_addr[i]  <= q_addr[i + 1];
                            q_wdata[i] <= q_wdata[i + 1];
                            q_wstrb[i] <= q_wstrb[i + 1];
                        end
                    end
                    q_valid[QUEUE_DEPTH - 1] <= 1'b0;
                    new_cnt = q_cnt - 4'd1;
                end
                if (req_hs) begin
                    q_valid[new_cnt[2:0]] <= 1'b1;
                    q_id[new_cnt[2:0]]    <= req_id;
                    q_write[new_cnt[2:0]] <= req_write;
                    q_addr[new_cnt[2:0]]  <= req_addr;
                    q_wdata[new_cnt[2:0]] <= req_wdata;
                    q_wstrb[new_cnt[2:0]] <= req_wstrb;
                    new_cnt = new_cnt + 4'd1;
                end
                q_cnt <= new_cnt;
            end

            // In-flight Read ID FIFO
            begin
                logic rd_push, rd_pop;
                rd_push = (sched_cmd == CMD_RD);
                rd_pop  = ddr_rvalid && (inflight_rds > 5'd0);
                if (rd_push) begin
                    rd_id_mem[rd_id_wptr] <= sched_cas_id;
                    rd_id_wptr            <= rd_id_wptr + 4'd1;
                end
                if (rd_pop) rd_id_rptr <= rd_id_rptr + 4'd1;
                case ({rd_push, rd_pop})
                    2'b10:   inflight_rds <= inflight_rds + 5'd1;
                    2'b01:   inflight_rds <= inflight_rds - 5'd1;
                    default: inflight_rds <= inflight_rds;
                endcase
            end

            // Host Response FIFO (handles 0, 1, or 2 simultaneous pushes: ddr_rvalid + CMD_WR)
            begin
                logic       push_rd, push_wr;
                logic [3:0] wp;
                logic [4:0] pushes;
                push_rd = ddr_rvalid && (inflight_rds > 5'd0);
                push_wr = (sched_cmd == CMD_WR);
                wp      = rsp_wptr;
                pushes  = 5'd0;

                if (push_rd) begin
                    rsp_id_mem[wp]   <= rd_id_mem[rd_id_rptr];
                    rsp_wr_mem[wp]   <= 1'b0;
                    rsp_data_mem[wp] <= ddr_rdata;
                    wp               = wp + 4'd1;
                    pushes           = pushes + 5'd1;
                end
                if (push_wr) begin
                    rsp_id_mem[wp]   <= sched_cas_id;
                    rsp_wr_mem[wp]   <= 1'b1;
                    rsp_data_mem[wp] <= '0;
                    wp               = wp + 4'd1;
                    pushes           = pushes + 5'd1;
                end

                rsp_wptr <= wp;
                if (rsp_hs) rsp_rptr <= rsp_rptr + 4'd1;
                rsp_cnt <= rsp_cnt + pushes - (rsp_hs ? 5'd1 : 5'd0);
            end
        end
    end

endmodule
