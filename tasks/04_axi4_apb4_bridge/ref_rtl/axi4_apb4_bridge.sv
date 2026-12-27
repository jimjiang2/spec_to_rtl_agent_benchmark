`timescale 1ns/1ps

module axi4_apb4_bridge #(
    parameter int ADDR_WIDTH         = 32,
    parameter int DATA_WIDTH         = 32,
    parameter int ID_WIDTH           = 4,
    parameter int NUM_SLAVES         = 4,
    parameter int APB_TIMEOUT_CYCLES = 64
) (
    input  logic                              clk,
    input  logic                              rst_n,
    // Full AXI4 Slave
    input  logic [ID_WIDTH-1:0]               s_axi_awid,
    input  logic [ADDR_WIDTH-1:0]             s_axi_awaddr,
    input  logic [7:0]                        s_axi_awlen,
    input  logic [2:0]                        s_axi_awsize,
    input  logic [1:0]                        s_axi_awburst,
    input  logic [2:0]                        s_axi_awprot,
    input  logic                              s_axi_awvalid,
    output logic                              s_axi_awready,
    input  logic [DATA_WIDTH-1:0]             s_axi_wdata,
    input  logic [DATA_WIDTH/8-1:0]           s_axi_wstrb,
    input  logic                              s_axi_wlast,
    input  logic                              s_axi_wvalid,
    output logic                              s_axi_wready,
    output logic [ID_WIDTH-1:0]               s_axi_bid,
    output logic [1:0]                        s_axi_bresp,
    output logic                              s_axi_bvalid,
    input  logic                              s_axi_bready,
    input  logic [ID_WIDTH-1:0]               s_axi_arid,
    input  logic [ADDR_WIDTH-1:0]             s_axi_araddr,
    input  logic [7:0]                        s_axi_arlen,
    input  logic [2:0]                        s_axi_arsize,
    input  logic [1:0]                        s_axi_arburst,
    input  logic [2:0]                        s_axi_arprot,
    input  logic                              s_axi_arvalid,
    output logic                              s_axi_arready,
    output logic [ID_WIDTH-1:0]               s_axi_rid,
    output logic [DATA_WIDTH-1:0]             s_axi_rdata,
    output logic [1:0]                        s_axi_rresp,
    output logic                              s_axi_rlast,
    output logic                              s_axi_rvalid,
    input  logic                              s_axi_rready,
    // 4-Slave APB4 Master
    output logic [ADDR_WIDTH-1:0]             m_apb_paddr,
    output logic [2:0]                        m_apb_pprot,
    output logic [NUM_SLAVES-1:0]             m_apb_psel,
    output logic                              m_apb_penable,
    output logic                              m_apb_pwrite,
    output logic [DATA_WIDTH-1:0]             m_apb_pwdata,
    output logic [DATA_WIDTH/8-1:0]           m_apb_pstrb,
    input  logic [NUM_SLAVES-1:0]             m_apb_pready,
    input  logic [NUM_SLAVES*DATA_WIDTH-1:0]  m_apb_prdata,
    input  logic [NUM_SLAVES-1:0]             m_apb_pslverr
);

    localparam int STRB_WIDTH = DATA_WIDTH / 8;

    localparam logic [1:0] RESP_OKAY   = 2'b00;
    localparam logic [1:0] RESP_SLVERR = 2'b10;
    localparam logic [1:0] RESP_DECERR = 2'b11;

    // -------------------------------------------------------------------------
    // Helpers: Address Decode, AXI4 Burst Next Address, Response Sticky Merge
    // -------------------------------------------------------------------------
    function automatic logic [NUM_SLAVES-1:0] decode_psel(input logic [ADDR_WIDTH-1:0] addr);
        decode_psel = '0;
        if (addr[ADDR_WIDTH-1:16] < NUM_SLAVES) begin
            decode_psel[addr[17:16]] = 1'b1;
        end
    endfunction

    function automatic logic [ADDR_WIDTH-1:0] next_burst_addr(
        input logic [ADDR_WIDTH-1:0] cur_addr,
        input logic [7:0]            len,
        input logic [2:0]            size,
        input logic [1:0]            burst
    );
        logic [2:0]            eff_size;
        logic [ADDR_WIDTH-1:0] num_bytes;
        logic [ADDR_WIDTH-1:0] align_mask;
        logic [ADDR_WIDTH-1:0] aligned_next;
        logic [ADDR_WIDTH-1:0] wrap_size;
        logic [ADDR_WIDTH-1:0] wrap_mask;
        eff_size     = (size > 3'd2) ? 3'd2 : size;
        num_bytes    = {{(ADDR_WIDTH-1){1'b0}}, 1'b1} << eff_size;
        align_mask   = ~(num_bytes - {{(ADDR_WIDTH-1){1'b0}}, 1'b1});
        aligned_next = (cur_addr & align_mask) + num_bytes;
        case (burst)
            2'b00: next_burst_addr = cur_addr;
            2'b01: next_burst_addr = aligned_next;
            2'b10: begin
                wrap_size       = ({{(ADDR_WIDTH-9){1'b0}}, {1'b0, len} + 9'd1}) << eff_size;
                wrap_mask       = wrap_size - {{(ADDR_WIDTH-1){1'b0}}, 1'b1};
                next_burst_addr = (cur_addr & ~wrap_mask) | (aligned_next & wrap_mask);
            end
            default: next_burst_addr = aligned_next;
        endcase
    endfunction

    function automatic logic [1:0] merge_bresp(input logic [1:0] acc, input logic [1:0] beat);
        if (acc == RESP_DECERR || beat == RESP_DECERR)      merge_bresp = RESP_DECERR;
        else if (acc == RESP_SLVERR || beat == RESP_SLVERR) merge_bresp = RESP_SLVERR;
        else                                                merge_bresp = RESP_OKAY;
    endfunction

    // -------------------------------------------------------------------------
    // Independent Registered Input Channel Buffers (AW, W, AR)
    // -------------------------------------------------------------------------
    logic                  rst_seen;

    logic                  aw_valid_q;
    logic [ID_WIDTH-1:0]   aw_id_q;
    logic [ADDR_WIDTH-1:0] aw_addr_q;
    logic [7:0]            aw_len_q;
    logic [2:0]            aw_size_q;
    logic [1:0]            aw_burst_q;
    logic [2:0]            aw_prot_q;

    logic                  w_valid_q;
    logic [DATA_WIDTH-1:0] w_data_q;
    logic [STRB_WIDTH-1:0] w_strb_q;
    logic                  w_last_q;

    logic                  ar_valid_q;
    logic [ID_WIDTH-1:0]   ar_id_q;
    logic [ADDR_WIDTH-1:0] ar_addr_q;
    logic [7:0]            ar_len_q;
    logic [2:0]            ar_size_q;
    logic [1:0]            ar_burst_q;
    logic [2:0]            ar_prot_q;

    // Purely registered ready signals (reset 0, zero comb valid->ready loops!)
    assign s_axi_awready = rst_seen && !aw_valid_q;
    assign s_axi_wready  = rst_seen && !w_valid_q;
    assign s_axi_arready = rst_seen && !ar_valid_q;

    wire aw_hs = s_axi_awvalid && s_axi_awready;
    wire w_hs  = s_axi_wvalid  && s_axi_wready;
    wire ar_hs = s_axi_arvalid && s_axi_arready;

    // Output Response Registers (B and R)
    logic                  b_valid_q;
    logic [ID_WIDTH-1:0]   b_id_q;
    logic [1:0]            b_resp_q;

    logic                  r_valid_q;
    logic [ID_WIDTH-1:0]   r_id_q;
    logic [DATA_WIDTH-1:0] r_data_q;
    logic [1:0]            r_resp_q;
    logic                  r_last_q;

    assign s_axi_bvalid = b_valid_q;
    assign s_axi_bid    = b_id_q;
    assign s_axi_bresp  = b_resp_q;

    assign s_axi_rvalid = r_valid_q;
    assign s_axi_rid    = r_id_q;
    assign s_axi_rdata  = r_data_q;
    assign s_axi_rresp  = r_resp_q;
    assign s_axi_rlast  = r_last_q;

    // -------------------------------------------------------------------------
    // Active Burst Engine + APB4 Master FSM
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        S_IDLE      = 3'd0,
        S_WR_SETUP  = 3'd1,
        S_WR_ACCESS = 3'd2,
        S_WR_WAIT_W = 3'd3,
        S_RD_SETUP  = 3'd4,
        S_RD_ACCESS = 3'd5,
        S_RD_WAIT_R = 3'd6
    } state_t;

    state_t                state;
    logic                  last_was_write;

    logic [ID_WIDTH-1:0]   act_id;
    logic [ADDR_WIDTH-1:0] act_addr;
    logic [7:0]            act_len;
    logic [2:0]            act_size;
    logic [1:0]            act_burst;
    logic [2:0]            act_prot;
    logic [7:0]            beats_rem;
    logic [1:0]            wr_bresp_acc;

    logic [ADDR_WIDTH-1:0] paddr_q;
    logic [2:0]            pprot_q;
    logic [NUM_SLAVES-1:0] psel_q;
    logic                  penable_q;
    logic                  pwrite_q;
    logic [DATA_WIDTH-1:0] pwdata_q;
    logic [STRB_WIDTH-1:0] pstrb_q;

    assign m_apb_paddr   = paddr_q;
    assign m_apb_pprot   = pprot_q;
    assign m_apb_psel    = psel_q;
    assign m_apb_penable = penable_q;
    assign m_apb_pwrite  = pwrite_q;
    assign m_apb_pwdata  = pwdata_q;
    assign m_apb_pstrb   = pstrb_q;

    logic [31:0]           to_cnt;

    // Selected APB slave mux
    logic                  sel_pready;
    logic [DATA_WIDTH-1:0] sel_prdata;
    logic                  sel_pslverr;

    always_comb begin
        sel_pready  = 1'b0;
        sel_prdata  = '0;
        sel_pslverr = 1'b0;
        for (int k = 0; k < NUM_SLAVES; k++) begin
            if (psel_q[k]) begin
                sel_pready  = m_apb_pready[k];
                sel_prdata  = m_apb_prdata[k*DATA_WIDTH +: DATA_WIDTH];
                sel_pslverr = m_apb_pslverr[k];
            end
        end
    end

    wire apb_timeout_hit = (APB_TIMEOUT_CYCLES > 0) && !sel_pready && (to_cnt >= (APB_TIMEOUT_CYCLES - 1));

    // Fair R/W burst launch arbitration in S_IDLE
    wire b_free     = !b_valid_q || s_axi_bready;
    wire r_free     = !r_valid_q || s_axi_rready;
    wire can_wr     = aw_valid_q && w_valid_q && b_free;
    wire can_rd     = ar_valid_q && r_free;
    wire launch_wr  = (state == S_IDLE) && can_wr && (!can_rd || !last_was_write);
    wire launch_rd  = (state == S_IDLE) && can_rd && (!can_wr ||  last_was_write);

    wire consume_aw = launch_wr;
    wire consume_ar = launch_rd;
    wire consume_w  = launch_wr || ((state == S_WR_WAIT_W) && w_valid_q);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen       <= 1'b0;
            aw_valid_q     <= 1'b0;
            aw_id_q        <= '0;
            aw_addr_q      <= '0;
            aw_len_q       <= 8'd0;
            aw_size_q      <= 3'd2;
            aw_burst_q     <= 2'd1;
            aw_prot_q      <= 3'd0;
            w_valid_q      <= 1'b0;
            w_data_q       <= '0;
            w_strb_q       <= '0;
            w_last_q       <= 1'b0;
            ar_valid_q     <= 1'b0;
            ar_id_q        <= '0;
            ar_addr_q      <= '0;
            ar_len_q       <= 8'd0;
            ar_size_q      <= 3'd2;
            ar_burst_q     <= 2'd1;
            ar_prot_q      <= 3'd0;
            b_valid_q      <= 1'b0;
            b_id_q         <= '0;
            b_resp_q       <= RESP_OKAY;
            r_valid_q      <= 1'b0;
            r_id_q         <= '0;
            r_data_q       <= '0;
            r_resp_q       <= RESP_OKAY;
            r_last_q       <= 1'b0;
            state          <= S_IDLE;
            last_was_write <= 1'b0;
            act_id         <= '0;
            act_addr       <= '0;
            act_len        <= 8'd0;
            act_size       <= 3'd2;
            act_burst      <= 2'd1;
            act_prot       <= 3'd0;
            beats_rem      <= 8'd0;
            wr_bresp_acc   <= RESP_OKAY;
            paddr_q        <= '0;
            pprot_q        <= 3'd0;
            psel_q         <= '0;
            penable_q      <= 1'b0;
            pwrite_q       <= 1'b0;
            pwdata_q       <= '0;
            pstrb_q        <= '0;
            to_cnt         <= 32'd0;
        end else begin
            rst_seen <= 1'b1;

            // Input channel latches (push & pop mutually exclusive!)
            if (aw_hs) begin
                aw_valid_q <= 1'b1;
                aw_id_q    <= s_axi_awid;
                aw_addr_q  <= s_axi_awaddr;
                aw_len_q   <= s_axi_awlen;
                aw_size_q  <= s_axi_awsize;
                aw_burst_q <= s_axi_awburst;
                aw_prot_q  <= s_axi_awprot;
            end else if (consume_aw) begin
                aw_valid_q <= 1'b0;
            end

            if (w_hs) begin
                w_valid_q <= 1'b1;
                w_data_q  <= s_axi_wdata;
                w_strb_q  <= s_axi_wstrb;
                w_last_q  <= s_axi_wlast;
            end else if (consume_w) begin
                w_valid_q <= 1'b0;
            end

            if (ar_hs) begin
                ar_valid_q <= 1'b1;
                ar_id_q    <= s_axi_arid;
                ar_addr_q  <= s_axi_araddr;
                ar_len_q   <= s_axi_arlen;
                ar_size_q  <= s_axi_arsize;
                ar_burst_q <= s_axi_arburst;
                ar_prot_q  <= s_axi_arprot;
            end else if (consume_ar) begin
                ar_valid_q <= 1'b0;
            end

            // Default handshake completion clears (FSM below may reload on same cycle)
            if (b_valid_q && s_axi_bready) b_valid_q <= 1'b0;
            if (r_valid_q && s_axi_rready) r_valid_q <= 1'b0;

            case (state)
                S_IDLE: begin
                    psel_q    <= '0;
                    penable_q <= 1'b0;
                    to_cnt    <= 32'd0;

                    if (launch_wr) begin
                        logic [NUM_SLAVES-1:0] ps;
                        logic [1:0]            err0;
                        last_was_write <= 1'b1;
                        act_id         <= aw_id_q;
                        act_addr       <= aw_addr_q;
                        act_len        <= aw_len_q;
                        act_size       <= aw_size_q;
                        act_burst      <= aw_burst_q;
                        act_prot       <= aw_prot_q;
                        beats_rem      <= aw_len_q;
                        ps              = decode_psel(aw_addr_q);

                        if (aw_burst_q == 2'b11 || ps == '0) begin
                            err0 = (aw_burst_q == 2'b11) ? RESP_SLVERR : RESP_DECERR;
                            if (aw_len_q == 8'd0 || w_last_q) begin
                                b_valid_q    <= 1'b1;
                                b_id_q       <= aw_id_q;
                                b_resp_q     <= err0;
                                wr_bresp_acc <= RESP_OKAY;
                                state        <= S_IDLE;
                            end else begin
                                wr_bresp_acc <= err0;
                                act_addr     <= next_burst_addr(aw_addr_q, aw_len_q, aw_size_q, aw_burst_q);
                                beats_rem    <= aw_len_q - 8'd1;
                                state        <= S_WR_WAIT_W;
                            end
                        end else begin
                            wr_bresp_acc <= RESP_OKAY;
                            psel_q       <= ps;
                            penable_q    <= 1'b0;
                            pwrite_q     <= 1'b1;
                            paddr_q      <= {aw_addr_q[ADDR_WIDTH-1:2], 2'b00};
                            pwdata_q     <= w_data_q;
                            pstrb_q      <= w_strb_q;
                            pprot_q      <= aw_prot_q;
                            state        <= S_WR_SETUP;
                        end
                    end else if (launch_rd) begin
                        logic [NUM_SLAVES-1:0] ps;
                        last_was_write <= 1'b0;
                        act_id         <= ar_id_q;
                        act_addr       <= ar_addr_q;
                        act_len        <= ar_len_q;
                        act_size       <= ar_size_q;
                        act_burst      <= ar_burst_q;
                        act_prot       <= ar_prot_q;
                        beats_rem      <= ar_len_q;
                        ps              = decode_psel(ar_addr_q);

                        if (ar_burst_q == 2'b11 || ps == '0) begin
                            r_valid_q <= 1'b1;
                            r_id_q    <= ar_id_q;
                            r_data_q  <= '0;
                            r_resp_q  <= (ar_burst_q == 2'b11) ? RESP_SLVERR : RESP_DECERR;
                            r_last_q  <= (ar_len_q == 8'd0);
                            state     <= S_RD_WAIT_R;
                        end else begin
                            psel_q    <= ps;
                            penable_q <= 1'b0;
                            pwrite_q  <= 1'b0;
                            paddr_q   <= {ar_addr_q[ADDR_WIDTH-1:2], 2'b00};
                            pwdata_q  <= '0;
                            pstrb_q   <= '0;
                            pprot_q   <= ar_prot_q;
                            state     <= S_RD_SETUP;
                        end
                    end
                end

                S_WR_SETUP: begin
                    penable_q <= 1'b1;
                    to_cnt    <= 32'd0;
                    state     <= S_WR_ACCESS;
                end

                S_WR_ACCESS: begin
                    if (sel_pready || apb_timeout_hit) begin
                        logic [1:0] berr;
                        logic [1:0] merged;
                        berr   = (sel_pready && !sel_pslverr) ? RESP_OKAY : RESP_SLVERR;
                        merged = merge_bresp(wr_bresp_acc, berr);
                        psel_q    <= '0;
                        penable_q <= 1'b0;
                        to_cnt    <= 32'd0;
                        if (beats_rem == 8'd0) begin
                            b_valid_q    <= 1'b1;
                            b_id_q       <= act_id;
                            b_resp_q     <= merged;
                            wr_bresp_acc <= RESP_OKAY;
                            state        <= S_IDLE;
                        end else begin
                            wr_bresp_acc <= merged;
                            act_addr     <= next_burst_addr(act_addr, act_len, act_size, act_burst);
                            beats_rem    <= beats_rem - 8'd1;
                            state        <= S_WR_WAIT_W;
                        end
                    end else begin
                        to_cnt <= to_cnt + 32'd1;
                    end
                end

                S_WR_WAIT_W: begin
                    if (w_valid_q) begin
                        logic [NUM_SLAVES-1:0] ps;
                        logic [1:0]            berr;
                        logic [1:0]            merged;
                        ps = decode_psel(act_addr);
                        if (act_burst == 2'b11 || ps == '0) begin
                            berr   = (act_burst == 2'b11) ? RESP_SLVERR : RESP_DECERR;
                            merged = merge_bresp(wr_bresp_acc, berr);
                            if (beats_rem == 8'd0 || w_last_q) begin
                                b_valid_q    <= 1'b1;
                                b_id_q       <= act_id;
                                b_resp_q     <= merged;
                                wr_bresp_acc <= RESP_OKAY;
                                state        <= S_IDLE;
                            end else begin
                                wr_bresp_acc <= merged;
                                act_addr     <= next_burst_addr(act_addr, act_len, act_size, act_burst);
                                beats_rem    <= beats_rem - 8'd1;
                                state        <= S_WR_WAIT_W;
                            end
                        end else begin
                            psel_q    <= ps;
                            penable_q <= 1'b0;
                            pwrite_q  <= 1'b1;
                            paddr_q   <= {act_addr[ADDR_WIDTH-1:2], 2'b00};
                            pwdata_q  <= w_data_q;
                            pstrb_q   <= w_strb_q;
                            pprot_q   <= act_prot;
                            state     <= S_WR_SETUP;
                        end
                    end
                end

                S_RD_SETUP: begin
                    penable_q <= 1'b1;
                    to_cnt    <= 32'd0;
                    state     <= S_RD_ACCESS;
                end

                S_RD_ACCESS: begin
                    if (sel_pready || apb_timeout_hit) begin
                        psel_q    <= '0;
                        penable_q <= 1'b0;
                        to_cnt    <= 32'd0;
                        r_valid_q <= 1'b1;
                        r_id_q    <= act_id;
                        r_data_q  <= sel_pready ? sel_prdata : '0;
                        r_resp_q  <= (sel_pready && !sel_pslverr) ? RESP_OKAY : RESP_SLVERR;
                        r_last_q  <= (beats_rem == 8'd0);
                        state     <= S_RD_WAIT_R;
                    end else begin
                        to_cnt <= to_cnt + 32'd1;
                    end
                end

                S_RD_WAIT_R: begin
                    if (!r_valid_q || s_axi_rready) begin
                        if (beats_rem == 8'd0) begin
                            state <= S_IDLE;
                        end else begin
                            logic [ADDR_WIDTH-1:0] na;
                            logic [NUM_SLAVES-1:0] ps;
                            na        = next_burst_addr(act_addr, act_len, act_size, act_burst);
                            ps        = decode_psel(na);
                            act_addr  <= na;
                            beats_rem <= beats_rem - 8'd1;
                            if (act_burst == 2'b11 || ps == '0) begin
                                r_valid_q <= 1'b1;
                                r_id_q    <= act_id;
                                r_data_q  <= '0;
                                r_resp_q  <= (act_burst == 2'b11) ? RESP_SLVERR : RESP_DECERR;
                                r_last_q  <= (beats_rem == 8'd1);
                                state     <= S_RD_WAIT_R;
                            end else begin
                                psel_q    <= ps;
                                penable_q <= 1'b0;
                                pwrite_q  <= 1'b0;
                                paddr_q   <= {na[ADDR_WIDTH-1:2], 2'b00};
                                pwdata_q  <= '0;
                                pstrb_q   <= '0;
                                pprot_q   <= act_prot;
                                state     <= S_RD_SETUP;
                            end
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
