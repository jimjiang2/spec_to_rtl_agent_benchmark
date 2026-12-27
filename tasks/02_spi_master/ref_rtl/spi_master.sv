`timescale 1ns/1ps

module spi_master (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        reg_valid,
    output logic        reg_ready,
    input  logic        reg_write,
    input  logic [7:0]  reg_addr,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,
    output logic        spi_sclk,
    output logic [3:0]  spi_cs_n,
    output logic [3:0]  spi_io_o,
    output logic [3:0]  spi_io_oe,
    input  logic [3:0]  spi_io_i,
    output logic        irq
);

    assign reg_ready = 1'b1;

    wire wr_en = reg_valid && reg_write;
    wire rd_en = reg_valid && !reg_write;

    // -------------------------------------------------------------------------
    // CSR Registers
    // -------------------------------------------------------------------------
    logic        ctrl_cpol;
    logic        ctrl_cpha;
    logic        ctrl_lsb_first;
    logic [1:0]  ctrl_cs_sel;

    logic [15:0] reg_div;
    logic [3:0]  reg_cs_setup;
    logic [3:0]  reg_cs_hold;

    logic [1:0]  cfg_cmd_mode;
    logic [1:0]  cfg_addr_mode;
    logic [2:0]  cfg_addr_bytes;
    logic [3:0]  cfg_dummy_cyc;
    logic [1:0]  cfg_data_mode;
    logic [1:0]  cfg_data_dir;

    logic [7:0]  reg_cmd;
    logic [31:0] reg_addr_val;
    logic [15:0] reg_data_len;

    logic [3:0]  reg_int_en;
    logic        stat_xfer_done;
    logic        stat_fifo_stall;

    wire cmd_start   = wr_en && (reg_addr == 8'h00) && reg_wdata[0];
    wire cmd_abort   = wr_en && (reg_addr == 8'h00) && reg_wdata[6];
    wire tx_fifo_clr = wr_en && (reg_addr == 8'h00) && reg_wdata[8];
    wire rx_fifo_clr = wr_en && (reg_addr == 8'h00) && reg_wdata[9];

    // -------------------------------------------------------------------------
    // 16-Byte TX and RX FIFOs
    // -------------------------------------------------------------------------
    logic [7:0] tx_mem [0:15];
    logic [3:0] tx_wr_ptr, tx_rd_ptr;
    logic [4:0] tx_count;

    logic [7:0] rx_mem [0:15];
    logic [3:0] rx_wr_ptr, rx_rd_ptr;
    logic [4:0] rx_count;

    wire tx_full  = (tx_count == 5'd16);
    wire tx_empty = (tx_count == 5'd0);
    wire rx_full  = (rx_count == 5'd16);
    wire rx_empty = (rx_count == 5'd0);

    logic       tx_pop_pulse;
    logic       rx_push_pulse;
    logic [7:0] rx_push_byte;

    wire tx_push = wr_en && (reg_addr == 8'h18) && !tx_fifo_clr && (!tx_full || tx_pop_pulse);
    wire rx_pop  = rd_en && (reg_addr == 8'h1C) && !rx_fifo_clr && !rx_empty;

    // -------------------------------------------------------------------------
    // 4-Phase QSPI Engine State & Latched Parameters
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_CS_SETUP = 3'd1,
        ST_LEAD     = 3'd2,
        ST_TRAIL    = 3'd3,
        ST_STALL    = 3'd4,
        ST_CS_HOLD  = 3'd5
    } state_t;

    typedef enum logic [2:0] {
        PH_CMD   = 3'd0,
        PH_ADDR  = 3'd1,
        PH_DUMMY = 3'd2,
        PH_DATA  = 3'd3,
        PH_DONE  = 3'd4
    } phase_t;

    state_t      state;
    phase_t      phase;

    logic        lat_cpol;
    logic        lat_cpha;
    logic        lat_lsb_first;
    logic [1:0]  lat_cs_sel;
    logic [15:0] lat_div;
    logic [3:0]  lat_cs_hold;
    logic [1:0]  lat_cmd_mode;
    logic [1:0]  lat_addr_mode;
    logic [2:0]  lat_addr_bytes;
    logic [3:0]  lat_dummy_cyc;
    logic [1:0]  lat_data_mode;
    logic [1:0]  lat_data_dir;   // 0=WR, 1=RD, 2=FD
    logic [7:0]  lat_cmd;
    logic [31:0] lat_addr;
    logic [15:0] lat_data_len;

    logic [20:0] wait_cnt;
    logic [15:0] clk_cnt;
    logic [15:0] byte_rem;       // remaining bytes in current phase (including current)
    logic [2:0]  addr_idx;       // remaining addr bytes (including current)
    logic [3:0]  dummy_rem;      // remaining dummy cycles
    logic [3:0]  sym_rem;        // remaining symbols in current byte (1..8)
    logic [7:0]  tx_shift;
    logic [7:0]  rx_shift;
    logic [1:0]  cur_mode;       // active phase bus width (1, 2, 3)
    logic        cur_tx_en;      // driving data out in active phase
    logic        cur_rx_en;      // capturing data in active phase

    logic        sclk_reg;
    logic [3:0]  cs_n_reg;
    logic [3:0]  io_o_reg;
    logic [3:0]  io_oe_reg;

    assign spi_sclk  = (state == ST_IDLE) ? ctrl_cpol : sclk_reg;
    assign spi_cs_n  = cs_n_reg;
    assign spi_io_o  = io_o_reg;
    assign spi_io_oe = io_oe_reg;

    wire busy    = (state != ST_IDLE);
    wire stalled = (state == ST_STALL);

    // Helper functions
    function automatic logic [3:0] syms_per_byte(input logic [1:0] mode);
        case (mode)
            2'd1:    syms_per_byte = 4'd8;
            2'd2:    syms_per_byte = 4'd4;
            2'd3:    syms_per_byte = 4'd2;
            default: syms_per_byte = 4'd8;
        endcase
    endfunction

    function automatic logic [3:0] oe_for_phase(input logic [1:0] mode, input logic tx_en);
        if (!tx_en) begin
            oe_for_phase = 4'b0000;
        end else begin
            case (mode)
                2'd1:    oe_for_phase = 4'b0001;
                2'd2:    oe_for_phase = 4'b0011;
                2'd3:    oe_for_phase = 4'b1111;
                default: oe_for_phase = 4'b0000;
            endcase
        end
    endfunction

    function automatic logic [3:0] sym_from_byte(input logic [7:0] b, input logic [1:0] mode, input logic lsb);
        case (mode)
            2'd1:    sym_from_byte = {3'b000, lsb ? b[0] : b[7]};
            2'd2:    sym_from_byte = {2'b00,  lsb ? b[1:0] : b[7:6]};
            2'd3:    sym_from_byte =          lsb ? b[3:0] : b[7:4];
            default: sym_from_byte = 4'b0000;
        endcase
    endfunction

    function automatic logic [7:0] shift_tx_byte(input logic [7:0] b, input logic [1:0] mode, input logic lsb);
        case (mode)
            2'd1:    shift_tx_byte = lsb ? {1'b0, b[7:1]} : {b[6:0], 1'b0};
            2'd2:    shift_tx_byte = lsb ? {2'b0, b[7:2]} : {b[5:0], 2'b0};
            2'd3:    shift_tx_byte = lsb ? {4'b0, b[7:4]} : {b[3:0], 4'b0};
            default: shift_tx_byte = b;
        endcase
    endfunction

    function automatic logic [7:0] shift_rx_byte(input logic [7:0] r, input logic [3:0] io_in, input logic [1:0] mode, input logic lsb);
        case (mode)
            2'd1:    shift_rx_byte = lsb ? {io_in[1], r[7:1]}     : {r[6:0], io_in[1]};
            2'd2:    shift_rx_byte = lsb ? {io_in[1:0], r[7:2]}   : {r[5:0], io_in[1:0]};
            2'd3:    shift_rx_byte = lsb ? {io_in[3:0], r[7:4]}   : {r[3:0], io_in[3:0]};
            default: shift_rx_byte = r;
        endcase
    endfunction

    function automatic logic [7:0] pick_addr_byte(input logic [31:0] a, input logic [2:0] rem);
        case (rem)
            3'd4:    pick_addr_byte = a[31:24];
            3'd3:    pick_addr_byte = a[23:16];
            3'd2:    pick_addr_byte = a[15:8];
            default: pick_addr_byte = a[7:0];
        endcase
    endfunction

    function automatic phase_t first_phase_after(
        input phase_t      from_ph,
        input logic [1:0]  m_cmd,
        input logic [1:0]  m_addr,
        input logic [2:0]  n_addr,
        input logic [3:0]  n_dummy,
        input logic [1:0]  m_data,
        input logic [15:0] n_data
    );
        phase_t p;
        p = PH_DONE;
        if (from_ph == PH_CMD) begin
            if (m_addr != 2'd0 && n_addr != 3'd0)      p = PH_ADDR;
            else if (n_dummy != 4'd0)                  p = PH_DUMMY;
            else if (m_data != 2'd0 && n_data != 16'd0) p = PH_DATA;
        end else if (from_ph == PH_ADDR) begin
            if (n_dummy != 4'd0)                       p = PH_DUMMY;
            else if (m_data != 2'd0 && n_data != 16'd0) p = PH_DATA;
        end else if (from_ph == PH_DUMMY) begin
            if (m_data != 2'd0 && n_data != 16'd0)     p = PH_DATA;
        end
        first_phase_after = p;
    endfunction

    function automatic phase_t initial_phase(
        input logic [1:0]  m_cmd,
        input logic [1:0]  m_addr,
        input logic [2:0]  n_addr,
        input logic [3:0]  n_dummy,
        input logic [1:0]  m_data,
        input logic [15:0] n_data
    );
        if (m_cmd != 2'd0)                         initial_phase = PH_CMD;
        else if (m_addr != 2'd0 && n_addr != 3'd0) initial_phase = PH_ADDR;
        else if (n_dummy != 4'd0)                  initial_phase = PH_DUMMY;
        else if (m_data != 2'd0 && n_data != 16'd0) initial_phase = PH_DATA;
        else                                       initial_phase = PH_DONE;
    endfunction

    // Effective data direction & stall detection
    wire [1:0] eff_lat_dir = (lat_data_dir == 2'd3) ? 2'd0 : lat_data_dir;
    wire data_needs_tx = (eff_lat_dir == 2'd0) || (eff_lat_dir == 2'd2);
    wire data_needs_rx = (eff_lat_dir == 2'd1) || (eff_lat_dir == 2'd2);

    // Account for an in-flight RX push on the same cycle we check stall for next DATA byte
    wire [4:0] next_rx_count = rx_count + (rx_push_pulse ? 5'd1 : 5'd0) - (rx_pop ? 5'd1 : 5'd0);
    wire       next_rx_full  = (next_rx_count >= 5'd16);
    wire       data_stall_now  = (data_needs_tx && tx_empty) || (data_needs_rx && rx_full);
    wire       data_stall_next = (data_needs_tx && tx_empty) || (data_needs_rx && next_rx_full);

    // Combinational next-cycle pulses for FIFO & sticky flags
    logic set_xfer_done;
    logic set_fifo_stall;

    wire [2:0] sat_addr_bytes = (cfg_addr_bytes > 3'd4) ? 3'd4 : cfg_addr_bytes;
    wire [1:0] eff_cfg_dir    = (cfg_data_dir == 2'd3) ? 2'd0 : cfg_data_dir;

    always_comb begin
        tx_pop_pulse   = 1'b0;
        rx_push_pulse  = 1'b0;
        rx_push_byte   = 8'h00;
        set_xfer_done  = 1'b0;
        set_fifo_stall = 1'b0;

        if (!cmd_abort) begin
            case (state)
                ST_IDLE: begin
                    if (cmd_start) begin
                        phase_t p0;
                        p0 = initial_phase(cfg_cmd_mode, cfg_addr_mode, sat_addr_bytes, cfg_dummy_cyc, cfg_data_mode, reg_data_len);
                        if (p0 == PH_DATA) begin
                            logic need_t, need_r;
                            need_t = (eff_cfg_dir == 2'd0) || (eff_cfg_dir == 2'd2);
                            need_r = (eff_cfg_dir == 2'd1) || (eff_cfg_dir == 2'd2);
                            if (!((need_t && tx_empty) || (need_r && rx_full))) begin
                                if (need_t) tx_pop_pulse = 1'b1;
                            end
                        end
                    end
                end

                ST_CS_SETUP: begin
                    if (wait_cnt == 21'd0) begin
                        if (phase == PH_DATA && sym_rem == 4'd0) begin
                            if (data_stall_now) begin
                                set_fifo_stall = 1'b1;
                            end else if (data_needs_tx) begin
                                tx_pop_pulse = 1'b1;
                            end
                        end
                    end
                end

                ST_LEAD: begin
                    if (clk_cnt == 16'd0) begin
                        if (phase == PH_DATA && sym_rem == 4'd1 && cur_rx_en) begin
                            rx_push_pulse = 1'b1;
                            rx_push_byte  = shift_rx_byte(rx_shift, spi_io_i, cur_mode, lat_lsb_first);
                        end
                        // Check if transitioning immediately to next DATA byte
                        if (phase == PH_CMD && sym_rem == 4'd1) begin
                            phase_t pn;
                            pn = first_phase_after(PH_CMD, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                            if (pn == PH_DATA) begin
                                if (data_stall_now) set_fifo_stall = 1'b1;
                                else if (data_needs_tx) tx_pop_pulse = 1'b1;
                            end
                        end else if (phase == PH_ADDR && sym_rem == 4'd1 && addr_idx == 3'd1) begin
                            phase_t pn;
                            pn = first_phase_after(PH_ADDR, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                            if (pn == PH_DATA) begin
                                if (data_stall_now) set_fifo_stall = 1'b1;
                                else if (data_needs_tx) tx_pop_pulse = 1'b1;
                            end
                        end else if (phase == PH_DUMMY && dummy_rem == 4'd1) begin
                            phase_t pn;
                            pn = first_phase_after(PH_DUMMY, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                            if (pn == PH_DATA) begin
                                if (data_stall_now) set_fifo_stall = 1'b1;
                                else if (data_needs_tx) tx_pop_pulse = 1'b1;
                            end
                        end else if (phase == PH_DATA && sym_rem == 4'd1 && byte_rem > 16'd1) begin
                            if (data_stall_next) set_fifo_stall = 1'b1;
                            else if (data_needs_tx) tx_pop_pulse = 1'b1;
                        end
                    end
                end

                ST_STALL: begin
                    if (!data_stall_now) begin
                        if (data_needs_tx) tx_pop_pulse = 1'b1;
                    end
                end

                ST_CS_HOLD: begin
                    if (wait_cnt == 21'd0) set_xfer_done = 1'b1;
                end

                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // CSR & Interrupt Flags Sequential Logic
    // -------------------------------------------------------------------------
    wire [3:0] int_stat_vec = {stat_fifo_stall, stat_xfer_done, !rx_empty, tx_empty};
    assign irq = |(int_stat_vec & reg_int_en);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_cpol       <= 1'b0;
            ctrl_cpha       <= 1'b0;
            ctrl_lsb_first  <= 1'b0;
            ctrl_cs_sel     <= 2'd0;
            reg_div         <= 16'd3;
            reg_cs_setup    <= 4'd0;
            reg_cs_hold     <= 4'd0;
            cfg_cmd_mode    <= 2'd0;
            cfg_addr_mode   <= 2'd0;
            cfg_addr_bytes  <= 3'd0;
            cfg_dummy_cyc   <= 4'd0;
            cfg_data_mode   <= 2'd0;
            cfg_data_dir    <= 2'd0;
            reg_cmd         <= 8'h00;
            reg_addr_val    <= 32'h0;
            reg_data_len    <= 16'd0;
            reg_int_en      <= 4'd0;
            stat_xfer_done  <= 1'b0;
            stat_fifo_stall <= 1'b0;
        end else begin
            if (wr_en) begin
                case (reg_addr)
                    8'h00: begin
                        ctrl_cpol      <= reg_wdata[1];
                        ctrl_cpha      <= reg_wdata[2];
                        ctrl_lsb_first <= reg_wdata[3];
                        ctrl_cs_sel    <= reg_wdata[5:4];
                    end
                    8'h04: begin
                        reg_div      <= reg_wdata[15:0];
                        reg_cs_setup <= reg_wdata[19:16];
                        reg_cs_hold  <= reg_wdata[23:20];
                    end
                    8'h08: begin
                        cfg_cmd_mode   <= reg_wdata[1:0];
                        cfg_addr_mode  <= reg_wdata[3:2];
                        cfg_addr_bytes <= reg_wdata[6:4];
                        cfg_dummy_cyc  <= reg_wdata[11:8];
                        cfg_data_mode  <= reg_wdata[13:12];
                        cfg_data_dir   <= reg_wdata[15:14];
                    end
                    8'h0C: reg_cmd      <= reg_wdata[7:0];
                    8'h10: reg_addr_val <= reg_wdata;
                    8'h14: reg_data_len <= reg_wdata[15:0];
                    8'h28: reg_int_en   <= reg_wdata[3:0];
                    8'h2C: begin
                        if (reg_wdata[2]) stat_xfer_done  <= 1'b0;
                        if (reg_wdata[3]) stat_fifo_stall <= 1'b0;
                    end
                    default: ;
                endcase
            end

            if (set_xfer_done)  stat_xfer_done  <= 1'b1;
            if (set_fifo_stall) stat_fifo_stall <= 1'b1;
        end
    end

    // TX FIFO
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_wr_ptr <= 4'd0;
            tx_rd_ptr <= 4'd0;
            tx_count  <= 5'd0;
        end else if (tx_fifo_clr) begin
            tx_wr_ptr <= 4'd0;
            tx_rd_ptr <= 4'd0;
            tx_count  <= 5'd0;
        end else begin
            if (tx_push) begin
                tx_mem[tx_wr_ptr] <= reg_wdata[7:0];
                tx_wr_ptr         <= tx_wr_ptr + 4'd1;
            end
            if (tx_pop_pulse) tx_rd_ptr <= tx_rd_ptr + 4'd1;
            case ({tx_push, tx_pop_pulse})
                2'b10:   tx_count <= tx_count + 5'd1;
                2'b01:   tx_count <= tx_count - 5'd1;
                default: tx_count <= tx_count;
            endcase
        end
    end

    // RX FIFO
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_wr_ptr <= 4'd0;
            rx_rd_ptr <= 4'd0;
            rx_count  <= 5'd0;
        end else if (rx_fifo_clr) begin
            rx_wr_ptr <= 4'd0;
            rx_rd_ptr <= 4'd0;
            rx_count  <= 5'd0;
        end else begin
            if (rx_push_pulse) begin
                rx_mem[rx_wr_ptr] <= rx_push_byte;
                rx_wr_ptr         <= rx_wr_ptr + 4'd1;
            end
            if (rx_pop) rx_rd_ptr <= rx_rd_ptr + 4'd1;
            case ({rx_push_pulse, rx_pop})
                2'b10:   rx_count <= rx_count + 5'd1;
                2'b01:   rx_count <= rx_count - 5'd1;
                default: rx_count <= rx_count;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // QSPI 4-Phase FSM Sequential Logic
    // -------------------------------------------------------------------------
    wire [20:0] setup_cycles_init = ({17'd0, reg_cs_setup} + 21'd1) * ({5'd0, reg_div} + 21'd1) - 21'd1;
    wire [20:0] hold_cycles_lat   = ({17'd0, lat_cs_hold}  + 21'd1) * ({5'd0, lat_div} + 21'd1) - 21'd1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            phase          <= PH_DONE;
            lat_cpol       <= 1'b0;
            lat_cpha       <= 1'b0;
            lat_lsb_first  <= 1'b0;
            lat_cs_sel     <= 2'd0;
            lat_div        <= 16'd3;
            lat_cs_hold    <= 4'd0;
            lat_cmd_mode   <= 2'd0;
            lat_addr_mode  <= 2'd0;
            lat_addr_bytes <= 3'd0;
            lat_dummy_cyc  <= 4'd0;
            lat_data_mode  <= 2'd0;
            lat_data_dir   <= 2'd0;
            lat_cmd        <= 8'h00;
            lat_addr       <= 32'h0;
            lat_data_len   <= 16'd0;
            wait_cnt       <= 21'd0;
            clk_cnt        <= 16'd0;
            byte_rem       <= 16'd0;
            addr_idx       <= 3'd0;
            dummy_rem      <= 4'd0;
            sym_rem        <= 4'd0;
            tx_shift       <= 8'h00;
            rx_shift       <= 8'h00;
            cur_mode       <= 2'd1;
            cur_tx_en      <= 1'b0;
            cur_rx_en      <= 1'b0;
            sclk_reg       <= 1'b0;
            cs_n_reg       <= 4'hF;
            io_o_reg       <= 4'h0;
            io_oe_reg      <= 4'h0;
        end else if (cmd_abort) begin
            state     <= ST_IDLE;
            phase     <= PH_DONE;
            sclk_reg  <= ctrl_cpol;
            cs_n_reg  <= 4'hF;
            io_o_reg  <= 4'h0;
            io_oe_reg <= 4'h0;
        end else begin
            case (state)
                ST_IDLE: begin
                    sclk_reg  <= ctrl_cpol;
                    cs_n_reg  <= 4'hF;
                    io_oe_reg <= 4'h0;
                    if (cmd_start) begin
                        phase_t p0;
                        logic   cpol_v, cpha_v, lsb_v;
                        logic [1:0] cs_v;
                        // Allow same-cycle CTRL write fields to take effect with START
                        cpol_v = reg_wdata[1];
                        cpha_v = reg_wdata[2];
                        lsb_v  = reg_wdata[3];
                        cs_v   = reg_wdata[5:4];

                        lat_cpol       <= cpol_v;
                        lat_cpha       <= cpha_v;
                        lat_lsb_first  <= lsb_v;
                        lat_cs_sel     <= cs_v;
                        lat_div        <= reg_div;
                        lat_cs_hold    <= reg_cs_hold;
                        lat_cmd_mode   <= cfg_cmd_mode;
                        lat_addr_mode  <= cfg_addr_mode;
                        lat_addr_bytes <= sat_addr_bytes;
                        lat_dummy_cyc  <= cfg_dummy_cyc;
                        lat_data_mode  <= cfg_data_mode;
                        lat_data_dir   <= eff_cfg_dir;
                        lat_cmd        <= reg_cmd;
                        lat_addr       <= reg_addr_val;
                        lat_data_len   <= reg_data_len;

                        sclk_reg <= cpol_v;
                        cs_n_reg <= ~(4'b0001 << cs_v);
                        wait_cnt <= setup_cycles_init;

                        p0 = initial_phase(cfg_cmd_mode, cfg_addr_mode, sat_addr_bytes, cfg_dummy_cyc, cfg_data_mode, reg_data_len);
                        phase <= p0;
                        state <= ST_CS_SETUP;

                        case (p0)
                            PH_CMD: begin
                                cur_mode  <= cfg_cmd_mode;
                                cur_tx_en <= 1'b1;
                                cur_rx_en <= 1'b0;
                                tx_shift  <= reg_cmd;
                                sym_rem   <= syms_per_byte(cfg_cmd_mode);
                                if (!cpha_v) begin
                                    io_o_reg  <= sym_from_byte(reg_cmd, cfg_cmd_mode, lsb_v);
                                    io_oe_reg <= oe_for_phase(cfg_cmd_mode, 1'b1);
                                end else begin
                                    io_oe_reg <= 4'h0;
                                end
                            end
                            PH_ADDR: begin
                                logic [7:0] ab;
                                ab = pick_addr_byte(reg_addr_val, sat_addr_bytes);
                                cur_mode  <= cfg_addr_mode;
                                cur_tx_en <= 1'b1;
                                cur_rx_en <= 1'b0;
                                addr_idx  <= sat_addr_bytes;
                                tx_shift  <= ab;
                                sym_rem   <= syms_per_byte(cfg_addr_mode);
                                if (!cpha_v) begin
                                    io_o_reg  <= sym_from_byte(ab, cfg_addr_mode, lsb_v);
                                    io_oe_reg <= oe_for_phase(cfg_addr_mode, 1'b1);
                                end else begin
                                    io_oe_reg <= 4'h0;
                                end
                            end
                            PH_DUMMY: begin
                                cur_mode  <= 2'd1;
                                cur_tx_en <= 1'b0;
                                cur_rx_en <= 1'b0;
                                dummy_rem <= cfg_dummy_cyc;
                                io_oe_reg <= 4'h0;
                            end
                            PH_DATA: begin
                                logic need_t, need_r;
                                need_t = (eff_cfg_dir == 2'd0) || (eff_cfg_dir == 2'd2);
                                need_r = (eff_cfg_dir == 2'd1) || (eff_cfg_dir == 2'd2);
                                cur_mode  <= cfg_data_mode;
                                cur_tx_en <= need_t;
                                cur_rx_en <= need_r;
                                byte_rem  <= reg_data_len;
                                rx_shift  <= 8'h00;
                                if ((need_t && tx_empty) || (need_r && rx_full)) begin
                                    // Will stall at end of CS_SETUP
                                    sym_rem   <= 4'd0;
                                    io_oe_reg <= 4'h0;
                                end else begin
                                    tx_shift <= need_t ? tx_mem[tx_rd_ptr] : 8'h00;
                                    sym_rem  <= syms_per_byte(cfg_data_mode);
                                    if (!cpha_v) begin
                                        io_o_reg  <= need_t ? sym_from_byte(tx_mem[tx_rd_ptr], cfg_data_mode, lsb_v) : 4'h0;
                                        io_oe_reg <= oe_for_phase(cfg_data_mode, need_t);
                                    end else begin
                                        io_oe_reg <= 4'h0;
                                    end
                                end
                            end
                            default: begin
                                io_oe_reg <= 4'h0;
                            end
                        endcase
                    end
                end

                ST_CS_SETUP: begin
                    if (wait_cnt == 21'd0) begin
                        if (phase == PH_DONE) begin
                            state     <= ST_CS_HOLD;
                            wait_cnt  <= hold_cycles_lat;
                            io_oe_reg <= 4'h0;
                        end else if (phase == PH_DATA && sym_rem == 4'd0) begin
                            if (data_stall_now) begin
                                state     <= ST_STALL;
                                sclk_reg  <= lat_cpol;
                                io_oe_reg <= 4'h0;
                            end else begin
                                logic [7:0] tb;
                                tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                                tx_shift <= tb;
                                sym_rem  <= syms_per_byte(lat_data_mode);
                                if (!lat_cpha) begin
                                    // Give 1 half-period setup via ST_TRAIL before first leading edge
                                    io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                    io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                    sclk_reg  <= lat_cpol;
                                    clk_cnt   <= lat_div;
                                    state     <= ST_TRAIL;
                                end else begin
                                    io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                    io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                    sclk_reg  <= ~lat_cpol;
                                    clk_cnt   <= lat_div;
                                    state     <= ST_LEAD;
                                end
                            end
                        end else begin
                            // Launch first leading edge
                            sclk_reg <= ~lat_cpol;
                            clk_cnt  <= lat_div;
                            state    <= ST_LEAD;
                            if (lat_cpha) begin
                                io_o_reg  <= cur_tx_en ? sym_from_byte(tx_shift, cur_mode, lat_lsb_first) : 4'h0;
                                io_oe_reg <= oe_for_phase(cur_mode, cur_tx_en);
                            end
                        end
                    end else begin
                        wait_cnt <= wait_cnt - 21'd1;
                    end
                end

                ST_LEAD: begin
                    if (clk_cnt == 16'd0) begin
                        // Trailing edge: return sclk to CPOL, sample RX, advance symbol/byte/phase
                        sclk_reg <= lat_cpol;
                        clk_cnt  <= lat_div;

                        if (phase == PH_DUMMY) begin
                            if (dummy_rem == 4'd1) begin
                                phase_t pn;
                                pn = first_phase_after(PH_DUMMY, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                                phase <= pn;
                                if (pn == PH_DATA) begin
                                    cur_mode  <= lat_data_mode;
                                    cur_tx_en <= data_needs_tx;
                                    cur_rx_en <= data_needs_rx;
                                    byte_rem  <= lat_data_len;
                                    rx_shift  <= 8'h00;
                                    if (data_stall_now) begin
                                        sym_rem   <= 4'd0;
                                        io_oe_reg <= 4'h0;
                                        state     <= ST_STALL;
                                    end else begin
                                        logic [7:0] tb;
                                        tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                                        tx_shift <= tb;
                                        sym_rem  <= syms_per_byte(lat_data_mode);
                                        if (!lat_cpha) begin
                                            io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                            io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                        end else begin
                                            io_oe_reg <= 4'h0;
                                        end
                                        state <= ST_TRAIL;
                                    end
                                end else begin
                                    io_oe_reg <= 4'h0;
                                    wait_cnt  <= hold_cycles_lat;
                                    state     <= ST_CS_HOLD;
                                end
                            end else begin
                                dummy_rem <= dummy_rem - 4'd1;
                                io_oe_reg <= 4'h0;
                                state     <= ST_TRAIL;
                            end
                        end else begin
                            // CMD, ADDR, or DATA phase
                            logic [7:0] next_rx;
                            next_rx = cur_rx_en ? shift_rx_byte(rx_shift, spi_io_i, cur_mode, lat_lsb_first) : rx_shift;
                            rx_shift <= next_rx;

                            if (sym_rem > 4'd1) begin
                                logic [7:0] next_tx;
                                next_tx  = shift_tx_byte(tx_shift, cur_mode, lat_lsb_first);
                                tx_shift <= next_tx;
                                sym_rem  <= sym_rem - 4'd1;
                                if (!lat_cpha) begin
                                    io_o_reg  <= cur_tx_en ? sym_from_byte(next_tx, cur_mode, lat_lsb_first) : 4'h0;
                                    io_oe_reg <= oe_for_phase(cur_mode, cur_tx_en);
                                end
                                state <= ST_TRAIL;
                            end else begin
                                // Finished last symbol of current byte
                                if (phase == PH_CMD) begin
                                    phase_t pn;
                                    pn = first_phase_after(PH_CMD, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                                    phase <= pn;
                                    if (pn == PH_ADDR) begin
                                        logic [7:0] ab;
                                        ab = pick_addr_byte(lat_addr, lat_addr_bytes);
                                        cur_mode  <= lat_addr_mode;
                                        cur_tx_en <= 1'b1;
                                        cur_rx_en <= 1'b0;
                                        addr_idx  <= lat_addr_bytes;
                                        tx_shift  <= ab;
                                        sym_rem   <= syms_per_byte(lat_addr_mode);
                                        if (!lat_cpha) begin
                                            io_o_reg  <= sym_from_byte(ab, lat_addr_mode, lat_lsb_first);
                                            io_oe_reg <= oe_for_phase(lat_addr_mode, 1'b1);
                                        end
                                        state <= ST_TRAIL;
                                    end else if (pn == PH_DUMMY) begin
                                        cur_mode  <= 2'd1;
                                        cur_tx_en <= 1'b0;
                                        cur_rx_en <= 1'b0;
                                        dummy_rem <= lat_dummy_cyc;
                                        io_oe_reg <= 4'h0;
                                        state     <= ST_TRAIL;
                                    end else if (pn == PH_DATA) begin
                                        cur_mode  <= lat_data_mode;
                                        cur_tx_en <= data_needs_tx;
                                        cur_rx_en <= data_needs_rx;
                                        byte_rem  <= lat_data_len;
                                        rx_shift  <= 8'h00;
                                        if (data_stall_now) begin
                                            sym_rem   <= 4'd0;
                                            io_oe_reg <= 4'h0;
                                            state     <= ST_STALL;
                                        end else begin
                                            logic [7:0] tb;
                                            tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                                            tx_shift <= tb;
                                            sym_rem  <= syms_per_byte(lat_data_mode);
                                            if (!lat_cpha) begin
                                                io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                                io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                            end
                                            state <= ST_TRAIL;
                                        end
                                    end else begin
                                        io_oe_reg <= 4'h0;
                                        wait_cnt  <= hold_cycles_lat;
                                        state     <= ST_CS_HOLD;
                                    end
                                end else if (phase == PH_ADDR) begin
                                    if (addr_idx > 3'd1) begin
                                        logic [7:0] ab;
                                        ab = pick_addr_byte(lat_addr, addr_idx - 3'd1);
                                        addr_idx <= addr_idx - 3'd1;
                                        tx_shift <= ab;
                                        sym_rem  <= syms_per_byte(lat_addr_mode);
                                        if (!lat_cpha) begin
                                            io_o_reg  <= sym_from_byte(ab, lat_addr_mode, lat_lsb_first);
                                            io_oe_reg <= oe_for_phase(lat_addr_mode, 1'b1);
                                        end
                                        state <= ST_TRAIL;
                                    end else begin
                                        phase_t pn;
                                        pn = first_phase_after(PH_ADDR, lat_cmd_mode, lat_addr_mode, lat_addr_bytes, lat_dummy_cyc, lat_data_mode, lat_data_len);
                                        phase <= pn;
                                        if (pn == PH_DUMMY) begin
                                            cur_mode  <= 2'd1;
                                            cur_tx_en <= 1'b0;
                                            cur_rx_en <= 1'b0;
                                            dummy_rem <= lat_dummy_cyc;
                                            io_oe_reg <= 4'h0;
                                            state     <= ST_TRAIL;
                                        end else if (pn == PH_DATA) begin
                                            cur_mode  <= lat_data_mode;
                                            cur_tx_en <= data_needs_tx;
                                            cur_rx_en <= data_needs_rx;
                                            byte_rem  <= lat_data_len;
                                            rx_shift  <= 8'h00;
                                            if (data_stall_now) begin
                                                sym_rem   <= 4'd0;
                                                io_oe_reg <= 4'h0;
                                                state     <= ST_STALL;
                                            end else begin
                                                logic [7:0] tb;
                                                tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                                                tx_shift <= tb;
                                                sym_rem  <= syms_per_byte(lat_data_mode);
                                                if (!lat_cpha) begin
                                                    io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                                    io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                                end
                                                state <= ST_TRAIL;
                                            end
                                        end else begin
                                            io_oe_reg <= 4'h0;
                                            wait_cnt  <= hold_cycles_lat;
                                            state     <= ST_CS_HOLD;
                                        end
                                    end
                                end else if (phase == PH_DATA) begin
                                    if (byte_rem > 16'd1) begin
                                        byte_rem <= byte_rem - 16'd1;
                                        rx_shift <= 8'h00;
                                        if (data_stall_next) begin
                                            sym_rem   <= 4'd0;
                                            io_oe_reg <= 4'h0;
                                            state     <= ST_STALL;
                                        end else begin
                                            logic [7:0] tb;
                                            tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                                            tx_shift <= tb;
                                            sym_rem  <= syms_per_byte(lat_data_mode);
                                            if (!lat_cpha) begin
                                                io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                                                io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                                            end
                                            state <= ST_TRAIL;
                                        end
                                    end else begin
                                        phase     <= PH_DONE;
                                        io_oe_reg <= 4'h0;
                                        wait_cnt  <= hold_cycles_lat;
                                        state     <= ST_CS_HOLD;
                                    end
                                end
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt - 16'd1;
                    end
                end

                ST_TRAIL: begin
                    if (clk_cnt == 16'd0) begin
                        sclk_reg <= ~lat_cpol;
                        clk_cnt  <= lat_div;
                        state    <= ST_LEAD;
                        if (lat_cpha) begin
                            if (phase == PH_DUMMY) begin
                                io_oe_reg <= 4'h0;
                            end else begin
                                io_o_reg  <= cur_tx_en ? sym_from_byte(tx_shift, cur_mode, lat_lsb_first) : 4'h0;
                                io_oe_reg <= oe_for_phase(cur_mode, cur_tx_en);
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt - 16'd1;
                    end
                end

                ST_STALL: begin
                    sclk_reg  <= lat_cpol;
                    io_oe_reg <= 4'h0;
                    if (!data_stall_now) begin
                        logic [7:0] tb;
                        tb = data_needs_tx ? tx_mem[tx_rd_ptr] : 8'h00;
                        tx_shift <= tb;
                        sym_rem  <= syms_per_byte(lat_data_mode);
                        if (!lat_cpha) begin
                            io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                            io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                            clk_cnt   <= lat_div;
                            state     <= ST_TRAIL;
                        end else begin
                            io_o_reg  <= data_needs_tx ? sym_from_byte(tb, lat_data_mode, lat_lsb_first) : 4'h0;
                            io_oe_reg <= oe_for_phase(lat_data_mode, data_needs_tx);
                            sclk_reg  <= ~lat_cpol;
                            clk_cnt   <= lat_div;
                            state     <= ST_LEAD;
                        end
                    end
                end

                ST_CS_HOLD: begin
                    sclk_reg  <= lat_cpol;
                    io_oe_reg <= 4'h0;
                    if (wait_cnt == 21'd0) begin
                        cs_n_reg <= 4'hF;
                        state    <= ST_IDLE;
                    end else begin
                        wait_cnt <= wait_cnt - 21'd1;
                    end
                end

                default: begin
                    state    <= ST_IDLE;
                    cs_n_reg <= 4'hF;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Register Read Mux
    // -------------------------------------------------------------------------
    always_comb begin
        reg_rdata = 32'h0;
        case (reg_addr)
            8'h00: reg_rdata = {26'd0, ctrl_cs_sel, ctrl_lsb_first, ctrl_cpha, ctrl_cpol, 1'b0};
            8'h04: reg_rdata = {8'd0, reg_cs_hold, reg_cs_setup, reg_div};
            8'h08: reg_rdata = {16'd0, cfg_data_dir, cfg_data_mode, cfg_dummy_cyc, 1'b0, cfg_addr_bytes, cfg_addr_mode, cfg_cmd_mode};
            8'h0C: reg_rdata = {24'd0, reg_cmd};
            8'h10: reg_rdata = reg_addr_val;
            8'h14: reg_rdata = {16'd0, reg_data_len};
            8'h18: reg_rdata = 32'h0;
            8'h1C: reg_rdata = rx_empty ? 32'h0 : {24'd0, rx_mem[rx_rd_ptr]};
            8'h20: reg_rdata = {26'd0, stalled, busy, rx_empty, rx_full, tx_empty, tx_full};
            8'h24: reg_rdata = {19'd0, rx_count, 3'd0, tx_count};
            8'h28: reg_rdata = {28'd0, reg_int_en};
            8'h2C: reg_rdata = {28'd0, int_stat_vec};
            default: reg_rdata = 32'h0;
        endcase
    end

endmodule
