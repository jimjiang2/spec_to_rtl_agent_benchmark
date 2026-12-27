`timescale 1ns/1ps

module ooo_tomasulo_core (
    input  logic        clk,
    input  logic        rst_n,
    // Pre-Decoded Micro-Op Dispatch Interface
    input  logic        disp_valid,
    output logic        disp_ready,
    input  logic [3:0]  disp_op,
    input  logic [31:0] disp_pc,
    input  logic [3:0]  disp_rd,
    input  logic [3:0]  disp_rs1,
    input  logic [3:0]  disp_rs2,
    input  logic [31:0] disp_imm,
    input  logic [3:0]  disp_strb,
    input  logic        disp_pred_taken,
    // External Data Memory Read Port
    output logic        mem_rd_valid,
    input  logic        mem_rd_ready,
    output logic [31:0] mem_rd_addr,
    input  logic        mem_rd_rvalid,
    input  logic [31:0] mem_rd_rdata,
    // External Data Memory Write Port (non-speculative ROB head only)
    output logic        mem_wr_valid,
    input  logic        mem_wr_ready,
    output logic [31:0] mem_wr_addr,
    output logic [31:0] mem_wr_wdata,
    output logic [3:0]  mem_wr_wstrb,
    // In-Order Architectural Commit Trace
    output logic        commit_valid,
    output logic [31:0] commit_pc,
    output logic        commit_we,
    output logic [3:0]  commit_rd,
    output logic [31:0] commit_wdata,
    // Branch Misprediction Redirect
    output logic        br_mispredict,
    output logic [31:0] br_redirect_pc,
    // Common Data Bus (CDB) Observability
    output logic        cdb_valid,
    output logic [31:0] cdb_pc
);

    localparam int ROB_DEPTH = 8;

    localparam logic [3:0] OP_ADD  = 4'd0;
    localparam logic [3:0] OP_SUB  = 4'd1;
    localparam logic [3:0] OP_XOR  = 4'd2;
    localparam logic [3:0] OP_ADDI = 4'd3;
    localparam logic [3:0] OP_MUL  = 4'd4;
    localparam logic [3:0] OP_DIVU = 4'd5;
    localparam logic [3:0] OP_LD   = 4'd6;
    localparam logic [3:0] OP_ST   = 4'd7;
    localparam logic [3:0] OP_BEQ  = 4'd8;
    localparam logic [3:0] OP_BNE  = 4'd9;

    function automatic logic op_writes_rd(input logic [3:0] op, input logic [3:0] rd);
        op_writes_rd = (rd != 4'd0) && (op != OP_ST) && (op != OP_BEQ) && (op != OP_BNE);
    endfunction

    function automatic logic op_uses_rs2(input logic [3:0] op);
        op_uses_rs2 = (op == OP_ADD) || (op == OP_SUB) || (op == OP_XOR) ||
                      (op == OP_MUL) || (op == OP_DIVU) || (op == OP_ST) ||
                      (op == OP_BEQ) || (op == OP_BNE);
    endfunction

    // Age distance from head (0..7)
    function automatic logic [2:0] rob_age(input logic [2:0] idx, input logic [2:0] head);
        rob_age = idx - head;
    endfunction

    logic rst_seen;

    // -------------------------------------------------------------------------
    // Architectural Register File (R0..R15) & Register Alias Table (RAT)
    // -------------------------------------------------------------------------
    logic [31:0] arf       [0:15];
    logic        rat_valid [0:15];
    logic [2:0]  rat_tag   [0:15];

    // -------------------------------------------------------------------------
    // Unified 8-Entry ROB / Reservation Station / Store Buffer
    // -------------------------------------------------------------------------
    logic        rob_valid     [0:ROB_DEPTH-1];
    logic        rob_issued    [0:ROB_DEPTH-1];
    logic        rob_ready     [0:ROB_DEPTH-1];
    logic [3:0]  rob_op        [0:ROB_DEPTH-1];
    logic [31:0] rob_pc        [0:ROB_DEPTH-1];
    logic [3:0]  rob_rd        [0:ROB_DEPTH-1];
    logic [31:0] rob_imm       [0:ROB_DEPTH-1];
    logic [3:0]  rob_strb      [0:ROB_DEPTH-1];
    logic        rob_pred      [0:ROB_DEPTH-1];
    logic        rob_s1_rdy    [0:ROB_DEPTH-1];
    logic [2:0]  rob_s1_tag    [0:ROB_DEPTH-1];
    logic [31:0] rob_s1_val    [0:ROB_DEPTH-1];
    logic        rob_s2_rdy    [0:ROB_DEPTH-1];
    logic [2:0]  rob_s2_tag    [0:ROB_DEPTH-1];
    logic [31:0] rob_s2_val    [0:ROB_DEPTH-1];
    logic [31:0] rob_res       [0:ROB_DEPTH-1];
    logic        rob_st_av     [0:ROB_DEPTH-1]; // Store address valid
    logic [31:0] rob_st_addr   [0:ROB_DEPTH-1];

    logic [3:0]  rob_head; // [2:0] = index, [3] = wrap bit
    logic [3:0]  rob_tail;
    wire  [3:0]  rob_cnt = rob_tail - rob_head;
    wire         rob_full = (rob_cnt == 4'd8);
    wire         rob_empty = (rob_cnt == 4'd0);

    // -------------------------------------------------------------------------
    // Multi-Cycle Functional Units: MUL (3 cyc), DIVU (6 cyc), MEM_RD
    // -------------------------------------------------------------------------
    logic        mul_busy;
    logic [1:0]  mul_cnt;   // counts down 2 -> 0 (total 3 cycles)
    logic [2:0]  mul_tag;
    logic [31:0] mul_res;

    logic        div_busy;
    logic [2:0]  div_cnt;   // counts down 5 -> 0 (total 6 cycles)
    logic [2:0]  div_tag;
    logic [31:0] div_res;

    logic        ld_busy;
    logic        ld_req_sent;
    logic        ld_squashed;
    logic [2:0]  ld_tag;
    logic [31:0] ld_addr_q;
    logic        ld_done_buf;
    logic [31:0] ld_data_buf;

    // Output Trace Registers
    logic        commit_v_q;
    logic [31:0] commit_pc_q;
    logic        commit_we_q;
    logic [3:0]  commit_rd_q;
    logic [31:0] commit_wd_q;

    logic        br_misp_q;
    logic [31:0] br_redir_q;

    logic        cdb_v_q;
    logic [31:0] cdb_pc_q;

    assign commit_valid   = commit_v_q;
    assign commit_pc      = commit_pc_q;
    assign commit_we      = commit_we_q;
    assign commit_rd      = commit_rd_q;
    assign commit_wdata   = commit_wd_q;
    assign br_mispredict  = br_misp_q;
    assign br_redirect_pc = br_redir_q;
    assign cdb_valid      = cdb_v_q;
    assign cdb_pc         = cdb_pc_q;

    // -------------------------------------------------------------------------
    // Combinational Issue Selection (ALU/BR, MUL, DIVU, LD/FWD) & CDB Arb
    // -------------------------------------------------------------------------
    // 1) Pick oldest ready ALU/BR op
    logic        alu_pick_v;
    logic [2:0]  alu_pick_idx;
    logic [31:0] alu_pick_res;
    logic        alu_pick_is_br;
    logic        alu_pick_misp;
    logic [31:0] alu_pick_target;

    // 2) Pick oldest ready MUL op (when !mul_busy)
    logic        mul_pick_v;
    logic [2:0]  mul_pick_idx;

    // 3) Pick oldest ready DIVU op (when !div_busy)
    logic        div_pick_v;
    logic [2:0]  div_pick_idx;

    // 4) Pick oldest ready LD (either immediate Store-to-Load Forward OR external mem_rd)
    logic        fwd_pick_v;
    logic [2:0]  fwd_pick_idx;
    logic [31:0] fwd_pick_val;

    logic        memld_pick_v;
    logic [2:0]  memld_pick_idx;
    logic [31:0] memld_pick_addr;

    always_comb begin
        alu_pick_v      = 1'b0;
        alu_pick_idx    = 3'd0;
        alu_pick_res    = 32'd0;
        alu_pick_is_br  = 1'b0;
        alu_pick_misp   = 1'b0;
        alu_pick_target = 32'd0;
        mul_pick_v      = 1'b0;
        mul_pick_idx    = 3'd0;
        div_pick_v      = 1'b0;
        div_pick_idx    = 3'd0;
        fwd_pick_v      = 1'b0;
        fwd_pick_idx    = 3'd0;
        fwd_pick_val    = 32'd0;
        memld_pick_v    = 1'b0;
        memld_pick_idx  = 3'd0;
        memld_pick_addr = 32'd0;

        if (rst_seen) begin
            for (int a = 0; a < ROB_DEPTH; a++) begin
                if (a < int'(rob_cnt)) begin
                    logic [2:0] idx;
                    logic [3:0] op;
                    idx = rob_head[2:0] + a[2:0];
                    op  = rob_op[idx];
                    if (rob_valid[idx] && !rob_issued[idx] && !rob_ready[idx]) begin
                        // ALU / Branch
                        if (!alu_pick_v && rob_s1_rdy[idx] && (!op_uses_rs2(op) || rob_s2_rdy[idx]) &&
                            (op == OP_ADD || op == OP_SUB || op == OP_XOR || op == OP_ADDI ||
                             op == OP_BEQ || op == OP_BNE)) begin
                            alu_pick_v   = 1'b1;
                            alu_pick_idx = idx;
                            case (op)
                                OP_ADD:  alu_pick_res = rob_s1_val[idx] + rob_s2_val[idx];
                                OP_SUB:  alu_pick_res = rob_s1_val[idx] - rob_s2_val[idx];
                                OP_XOR:  alu_pick_res = rob_s1_val[idx] ^ rob_s2_val[idx];
                                OP_ADDI: alu_pick_res = rob_s1_val[idx] + rob_imm[idx];
                                OP_BEQ, OP_BNE: begin
                                    logic taken;
                                    taken           = (op == OP_BEQ) ? (rob_s1_val[idx] == rob_s2_val[idx])
                                                                     : (rob_s1_val[idx] != rob_s2_val[idx]);
                                    alu_pick_is_br  = 1'b1;
                                    alu_pick_misp   = (taken != rob_pred[idx]);
                                    alu_pick_target = taken ? rob_imm[idx] : (rob_pc[idx] + 32'd4);
                                end
                                default: ;
                            endcase
                        end

                        // MUL launch
                        if (!mul_pick_v && !mul_busy && (op == OP_MUL) && rob_s1_rdy[idx] && rob_s2_rdy[idx]) begin
                            mul_pick_v   = 1'b1;
                            mul_pick_idx = idx;
                        end

                        // DIVU launch
                        if (!div_pick_v && !div_busy && (op == OP_DIVU) && rob_s1_rdy[idx] && rob_s2_rdy[idx]) begin
                            div_pick_v   = 1'b1;
                            div_pick_idx = idx;
                        end

                        // LD disambiguation + Store-to-Load Forwarding
                        if ((op == OP_LD) && rob_s1_rdy[idx]) begin
                            logic [31:0] la;
                            logic        blocked_unk;
                            logic        st_match;
                            logic [2:0]  st_idx;
                            la          = {rob_s1_val[idx][31:2] + rob_imm[idx][31:2], 2'b00};
                            // Full byte addition then word-align!
                            la          = (rob_s1_val[idx] + rob_imm[idx]) & 32'hFFFF_FFFC;
                            blocked_unk = 1'b0;
                            st_match    = 1'b0;
                            st_idx      = 3'd0;
                            for (int b = 0; b < a; b++) begin
                                logic [2:0] oidx;
                                oidx = rob_head[2:0] + b[2:0];
                                if (rob_valid[oidx] && (rob_op[oidx] == OP_ST)) begin
                                    if (!rob_st_av[oidx]) begin
                                        blocked_unk = 1'b1;
                                    end else if (rob_st_addr[oidx] == la) begin
                                        st_match = 1'b1;
                                        st_idx   = oidx; // keeps YOUNGEST older match!
                                    end
                                end
                            end
                            if (!blocked_unk) begin
                                if (st_match) begin
                                    // Full-word ready store -> immediate Store-to-Load Forward!
                                    // Partial-strobe or unready store -> wait for store to commit/ready
                                    if (!fwd_pick_v && (rob_strb[st_idx] == 4'hF) && rob_s2_rdy[st_idx]) begin
                                        fwd_pick_v   = 1'b1;
                                        fwd_pick_idx = idx;
                                        fwd_pick_val = rob_s2_val[st_idx];
                                    end
                                end else if (!memld_pick_v && !ld_busy) begin
                                    memld_pick_v    = 1'b1;
                                    memld_pick_idx  = idx;
                                    memld_pick_addr = la;
                                end
                            end
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // CDB Broadcast Selection (1 broadcast/cycle: MEM_RD > DIVU > MUL > FWD > ALU)
    // Note: Branches resolve cleanly without needing CDB data, OR use ALU slot!
    // -------------------------------------------------------------------------
    wire mem_rd_completing = ld_busy && !ld_squashed && (ld_done_buf || (ld_req_sent && mem_rd_rvalid));
    wire [31:0] mem_rd_val_now = ld_done_buf ? ld_data_buf : mem_rd_rdata;
    wire div_completing    = div_busy && (div_cnt == 3'd0);
    wire mul_completing    = mul_busy && (mul_cnt == 2'd0);

    logic        cdb_fire;
    logic [2:0]  cdb_tag;
    logic [31:0] cdb_val;
    logic [2:0]  cdb_src; // 1=MEM, 2=DIV, 3=MUL, 4=FWD, 5=ALU

    always_comb begin
        cdb_fire = 1'b0;
        cdb_tag  = 3'd0;
        cdb_val  = 32'd0;
        cdb_src  = 3'd0;
        if (rst_seen) begin
            if (mem_rd_completing) begin
                cdb_fire = 1'b1; cdb_tag = ld_tag; cdb_val = mem_rd_val_now; cdb_src = 3'd1;
            end else if (div_completing) begin
                cdb_fire = 1'b1; cdb_tag = div_tag; cdb_val = div_res; cdb_src = 3'd2;
            end else if (mul_completing) begin
                cdb_fire = 1'b1; cdb_tag = mul_tag; cdb_val = mul_res; cdb_src = 3'd3;
            end else if (fwd_pick_v) begin
                cdb_fire = 1'b1; cdb_tag = fwd_pick_idx; cdb_val = fwd_pick_val; cdb_src = 3'd4;
            end else if (alu_pick_v && !alu_pick_is_br) begin
                cdb_fire = 1'b1; cdb_tag = alu_pick_idx; cdb_val = alu_pick_res; cdb_src = 3'd5;
            end
        end
    end

    // Branch resolution happens independently in parallel with CDB (no CDB slot conflict!)
    wire br_resolve_fire   = rst_seen && alu_pick_v && alu_pick_is_br;
    wire br_squash_fire    = br_resolve_fire && alu_pick_misp;
    wire [2:0] br_idx_now  = alu_pick_idx;
    wire [2:0] br_age_now  = rob_age(br_idx_now, rob_head[2:0]);

    // External Memory Read & Write Ports
    assign mem_rd_valid = rst_seen && ld_busy && !ld_req_sent;
    assign mem_rd_addr  = ld_addr_q;

    wire [2:0] head_idx   = rob_head[2:0];
    wire       head_is_st = !rob_empty && rob_valid[head_idx] && (rob_op[head_idx] == OP_ST) && rob_ready[head_idx];
    assign mem_wr_valid   = rst_seen && head_is_st;
    assign mem_wr_addr    = rob_st_addr[head_idx];
    assign mem_wr_wdata   = rob_s2_val[head_idx];
    assign mem_wr_wstrb   = rob_strb[head_idx];

    wire head_retire_fire = rst_seen && !rob_empty && rob_valid[head_idx] && rob_ready[head_idx] &&
                            (!head_is_st || mem_wr_ready);

    // Pause dispatch on squash cycle and on registered br_mispredict redirect cycle (so stale wrong-path op is ignored)
    assign disp_ready = rst_seen && !rob_full && !br_squash_fire && !br_misp_q;
    wire   disp_hs    = disp_valid && disp_ready;

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen    <= 1'b0;
            rob_head    <= 4'd0;
            rob_tail    <= 4'd0;
            mul_busy    <= 1'b0;
            mul_cnt     <= 2'd0;
            mul_tag     <= 3'd0;
            mul_res     <= 32'd0;
            div_busy    <= 1'b0;
            div_cnt     <= 3'd0;
            div_tag     <= 3'd0;
            div_res     <= 32'd0;
            ld_busy     <= 1'b0;
            ld_req_sent <= 1'b0;
            ld_squashed <= 1'b0;
            ld_tag      <= 3'd0;
            ld_addr_q   <= 32'd0;
            ld_done_buf <= 1'b0;
            ld_data_buf <= 32'd0;
            commit_v_q  <= 1'b0;
            commit_pc_q <= 32'd0;
            commit_we_q <= 1'b0;
            commit_rd_q <= 4'd0;
            commit_wd_q <= 32'd0;
            br_misp_q   <= 1'b0;
            br_redir_q  <= 32'd0;
            cdb_v_q     <= 1'b0;
            cdb_pc_q    <= 32'd0;
            for (int r = 0; r < 16; r++) begin
                arf[r]       <= 32'd0;
                rat_valid[r] <= 1'b0;
                rat_tag[r]   <= 3'd0;
            end
            for (int i = 0; i < ROB_DEPTH; i++) begin
                rob_valid[i]   <= 1'b0;
                rob_issued[i]  <= 1'b0;
                rob_ready[i]   <= 1'b0;
                rob_op[i]      <= 4'd0;
                rob_pc[i]      <= 32'd0;
                rob_rd[i]      <= 4'd0;
                rob_imm[i]     <= 32'd0;
                rob_strb[i]    <= 4'd0;
                rob_pred[i]    <= 1'b0;
                rob_s1_rdy[i]  <= 1'b0;
                rob_s1_tag[i]  <= 3'd0;
                rob_s1_val[i]  <= 32'd0;
                rob_s2_rdy[i]  <= 1'b0;
                rob_s2_tag[i]  <= 3'd0;
                rob_s2_val[i]  <= 32'd0;
                rob_res[i]     <= 32'd0;
                rob_st_av[i]   <= 1'b0;
                rob_st_addr[i] <= 32'd0;
            end
        end else begin
            rst_seen  <= 1'b1;
            br_misp_q <= 1'b0;
            cdb_v_q   <= 1'b0;

            // --- 1. Store Address Generation & Store Readiness ---
            for (int i = 0; i < ROB_DEPTH; i++) begin
                if (rob_valid[i] && (rob_op[i] == OP_ST)) begin
                    if (!rob_st_av[i] && rob_s1_rdy[i]) begin
                        rob_st_addr[i] <= (rob_s1_val[i] + rob_imm[i]) & 32'hFFFF_FFFC;
                        rob_st_av[i]   <= 1'b1;
                    end
                    if (rob_st_av[i] && rob_s2_rdy[i] && !rob_ready[i]) begin
                        rob_ready[i] <= 1'b1;
                    end
                end
            end

            // --- 2. Multi-Cycle Functional Units Progress & Launch ---
            // MUL unit (3 cycles: launch sets cnt=2 -> 1 -> 0 -> CDB)
            if (mul_busy) begin
                if (mul_cnt > 2'd0) begin
                    mul_cnt <= mul_cnt - 2'd1;
                end else if (cdb_fire && (cdb_src == 3'd3)) begin
                    mul_busy <= 1'b0;
                end
            end else if (mul_pick_v && !(br_squash_fire && (rob_age(mul_pick_idx, head_idx) > br_age_now))) begin
                mul_busy                 <= 1'b1;
                mul_cnt                  <= 2'd2;
                mul_tag                  <= mul_pick_idx;
                mul_res                  <= rob_s1_val[mul_pick_idx] * rob_s2_val[mul_pick_idx];
                rob_issued[mul_pick_idx] <= 1'b1;
            end

            // DIVU unit (6 cycles: launch sets cnt=5 -> 0 -> CDB)
            if (div_busy) begin
                if (div_cnt > 3'd0) begin
                    div_cnt <= div_cnt - 3'd1;
                end else if (cdb_fire && (cdb_src == 3'd2)) begin
                    div_busy <= 1'b0;
                end
            end else if (div_pick_v && !(br_squash_fire && (rob_age(div_pick_idx, head_idx) > br_age_now))) begin
                div_busy                 <= 1'b1;
                div_cnt                  <= 3'd5;
                div_tag                  <= div_pick_idx;
                div_res                  <= (rob_s2_val[div_pick_idx] == 32'd0) ? 32'hFFFF_FFFF
                                                                                : (rob_s1_val[div_pick_idx] / rob_s2_val[div_pick_idx]);
                rob_issued[div_pick_idx] <= 1'b1;
            end

            // External MEM_RD unit
            if (ld_busy) begin
                if (ld_squashed) begin
                    if (mem_rd_rvalid) begin
                        ld_busy     <= 1'b0;
                        ld_req_sent <= 1'b0;
                        ld_squashed <= 1'b0;
                        ld_done_buf <= 1'b0;
                    end
                end else begin
                    if (!ld_req_sent && mem_rd_ready) begin
                        ld_req_sent <= 1'b1;
                    end
                    if (ld_req_sent && mem_rd_rvalid && !(cdb_fire && (cdb_src == 3'd1))) begin
                        ld_done_buf <= 1'b1;
                        ld_data_buf <= mem_rd_rdata;
                    end
                    if (cdb_fire && (cdb_src == 3'd1)) begin
                        ld_busy     <= 1'b0;
                        ld_req_sent <= 1'b0;
                        ld_done_buf <= 1'b0;
                    end
                end
            end else if (memld_pick_v && !(br_squash_fire && (rob_age(memld_pick_idx, head_idx) > br_age_now))) begin
                ld_busy                    <= 1'b1;
                ld_req_sent                <= 1'b0;
                ld_squashed                <= 1'b0;
                ld_done_buf                <= 1'b0;
                ld_tag                     <= memld_pick_idx;
                ld_addr_q                  <= memld_pick_addr;
                rob_issued[memld_pick_idx] <= 1'b1;
            end

            // --- 3. CDB Broadcast & Operand Wakeup ---
            if (cdb_fire && !(br_squash_fire && (rob_age(cdb_tag, head_idx) > br_age_now))) begin
                rob_issued[cdb_tag] <= 1'b1;
                rob_ready[cdb_tag]  <= 1'b1;
                rob_res[cdb_tag]    <= cdb_val;
                cdb_v_q             <= 1'b1;
                cdb_pc_q            <= rob_pc[cdb_tag];
                for (int i = 0; i < ROB_DEPTH; i++) begin
                    if (rob_valid[i]) begin
                        if (!rob_s1_rdy[i] && (rob_s1_tag[i] == cdb_tag)) begin
                            rob_s1_rdy[i] <= 1'b1;
                            rob_s1_val[i] <= cdb_val;
                        end
                        if (!rob_s2_rdy[i] && (rob_s2_tag[i] == cdb_tag)) begin
                            rob_s2_rdy[i] <= 1'b1;
                            rob_s2_val[i] <= cdb_val;
                        end
                    end
                end
            end

            // --- 4. Branch Resolution & Exact Misprediction Squash + RAT Rebuild ---
            if (br_resolve_fire) begin
                rob_issued[br_idx_now] <= 1'b1;
                rob_ready[br_idx_now]  <= 1'b1;
            end

            // --- 5. Strict In-Order Retirement at ROB Head ---
            commit_v_q <= 1'b0;
            if (head_retire_fire) begin
                logic we_now;
                logic [3:0] rd_now;
                we_now = op_writes_rd(rob_op[head_idx], rob_rd[head_idx]);
                rd_now = rob_rd[head_idx];
                commit_v_q  <= 1'b1;
                commit_pc_q <= rob_pc[head_idx];
                commit_we_q <= we_now;
                commit_rd_q <= we_now ? rd_now : 4'd0;
                commit_wd_q <= we_now ? rob_res[head_idx] : 32'd0;
                if (we_now) begin
                    arf[rd_now] <= rob_res[head_idx];
                    if (rat_valid[rd_now] && (rat_tag[rd_now] == head_idx)) begin
                        rat_valid[rd_now] <= 1'b0;
                    end
                end
                rob_valid[head_idx] <= 1'b0;
                rob_head            <= rob_head + 4'd1;
            end

            // --- 6. Branch Mispredict Squash Overrides Tail, FUs & Rebuilds Exact RAT! ---
            if (br_squash_fire) begin
                logic [3:0] new_head;
                logic [3:0] new_tail;
                br_misp_q  <= 1'b1;
                br_redir_q <= alu_pick_target;

                // Squash every ROB entry strictly younger than br_idx_now
                for (int i = 0; i < ROB_DEPTH; i++) begin
                    if (rob_valid[i] && (rob_age(i[2:0], head_idx) > br_age_now)) begin
                        rob_valid[i] <= 1'b0;
                    end
                end
                // Cancel any in-flight FU holding a squashed younger tag
                if (mul_busy && (rob_age(mul_tag, head_idx) > br_age_now)) mul_busy <= 1'b0;
                if (div_busy && (rob_age(div_tag, head_idx) > br_age_now)) div_busy <= 1'b0;
                if (ld_busy && !ld_squashed && (rob_age(ld_tag, head_idx) > br_age_now)) begin
                    if ((ld_req_sent || (!ld_req_sent && mem_rd_ready)) && !ld_done_buf && !mem_rd_rvalid) begin
                        ld_req_sent <= 1'b1;
                        ld_squashed <= 1'b1;
                    end else begin
                        ld_busy     <= 1'b0;
                        ld_req_sent <= 1'b0;
                        ld_squashed <= 1'b0;
                        ld_done_buf <= 1'b0;
                    end
                end

                new_head = head_retire_fire ? (rob_head + 4'd1) : rob_head;
                new_tail = rob_head + {1'b0, br_age_now} + 4'd1;
                rob_tail <= new_tail;

                // EXACT RAT REBUILD: clear all RAT entries, then replay surviving [new_head .. br_idx_now]
                for (int r = 0; r < 16; r++) begin
                    rat_valid[r] <= 1'b0;
                    rat_tag[r]   <= 3'd0;
                end
                for (int a = 0; a < ROB_DEPTH; a++) begin
                    if (a < int'(new_tail - new_head)) begin
                        logic [2:0] sidx;
                        sidx = new_head[2:0] + a[2:0];
                        if (op_writes_rd(rob_op[sidx], rob_rd[sidx])) begin
                            rat_valid[rob_rd[sidx]] <= 1'b1;
                            rat_tag[rob_rd[sidx]]   <= sidx;
                        end
                    end
                end
            end else if (disp_hs) begin
                // --- 7. Dispatch New Micro-Op into ROB[rob_tail[2:0]] with Same-Cycle CDB Bypass! ---
                logic [2:0] tidx;
                logic       s1r, s2r;
                logic [2:0] s1t, s2t;
                logic [31:0] s1v, s2v;

                tidx = rob_tail[2:0];

                // Resolve Source 1 (R0 / RAT / ROB-ready / Same-Cycle CDB / ARF)
                if (disp_rs1 == 4'd0) begin
                    s1r = 1'b1; s1t = 3'd0; s1v = 32'd0;
                end else if (rat_valid[disp_rs1]) begin
                    logic [2:0] rt;
                    rt = rat_tag[disp_rs1];
                    if (rob_ready[rt]) begin
                        s1r = 1'b1; s1t = rt; s1v = rob_res[rt];
                    end else if (cdb_fire && (cdb_tag == rt)) begin
                        s1r = 1'b1; s1t = rt; s1v = cdb_val;
                    end else begin
                        s1r = 1'b0; s1t = rt; s1v = 32'd0;
                    end
                end else begin
                    s1r = 1'b1; s1t = 3'd0; s1v = arf[disp_rs1];
                end

                // Resolve Source 2
                if (!op_uses_rs2(disp_op) || (disp_rs2 == 4'd0)) begin
                    s2r = 1'b1; s2t = 3'd0; s2v = 32'd0;
                end else if (rat_valid[disp_rs2]) begin
                    logic [2:0] rt;
                    rt = rat_tag[disp_rs2];
                    if (rob_ready[rt]) begin
                        s2r = 1'b1; s2t = rt; s2v = rob_res[rt];
                    end else if (cdb_fire && (cdb_tag == rt)) begin
                        s2r = 1'b1; s2t = rt; s2v = cdb_val;
                    end else begin
                        s2r = 1'b0; s2t = rt; s2v = 32'd0;
                    end
                end else begin
                    s2r = 1'b1; s2t = 3'd0; s2v = arf[disp_rs2];
                end

                rob_valid[tidx]   <= 1'b1;
                rob_issued[tidx]  <= 1'b0;
                rob_ready[tidx]   <= 1'b0;
                rob_op[tidx]      <= disp_op;
                rob_pc[tidx]      <= disp_pc;
                rob_rd[tidx]      <= disp_rd;
                rob_imm[tidx]     <= disp_imm;
                rob_strb[tidx]    <= disp_strb;
                rob_pred[tidx]    <= disp_pred_taken;
                rob_s1_rdy[tidx]  <= s1r;
                rob_s1_tag[tidx]  <= s1t;
                rob_s1_val[tidx]  <= s1v;
                rob_s2_rdy[tidx]  <= s2r;
                rob_s2_tag[tidx]  <= s2t;
                rob_s2_val[tidx]  <= s2v;
                rob_res[tidx]     <= 32'd0;
                rob_st_av[tidx]   <= 1'b0;
                rob_st_addr[tidx] <= 32'd0;

                // Update RAT for destination register (wins over same-cycle retirement clear!)
                if (op_writes_rd(disp_op, disp_rd)) begin
                    rat_valid[disp_rd] <= 1'b1;
                    rat_tag[disp_rd]   <= tidx;
                end

                rob_tail <= rob_tail + 4'd1;
            end
        end
    end

endmodule
