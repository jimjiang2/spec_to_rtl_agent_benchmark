`timescale 1ns/1ps

module uart_ctrl (
    input  logic        clk,
    input  logic        rst_n,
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
    input  logic        rxd,
    output logic        txd,
    input  logic        cts_n,
    output logic        rts_n,
    output logic        irq
);

    wire _unused_pprot = &{1'b0, pprot};
    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    wire apb_write = psel && penable && pwrite;
    wire apb_read  = psel && penable && !pwrite;

    // -------------------------------------------------------------------------
    // CSR Registers
    // -------------------------------------------------------------------------
    logic        ctrl_tx_en;
    logic        ctrl_rx_en;
    logic [1:0]  ctrl_data_bits;   // 0=8b, 1=7b, 2=6b, 3=5b
    logic [2:0]  ctrl_parity_mode; // 0=None, 1=Even, 2=Odd, 3=Mark, 4=Space
    logic        ctrl_stop_2bit;
    logic        ctrl_loopback;
    logic        ctrl_auto_cts;
    logic        ctrl_auto_rts;
    logic        ctrl_rts_force;
    logic        ctrl_send_break;

    logic [11:0] reg_baud_int;     // >= 1
    logic [3:0]  reg_baud_frac;    // 0..15
    logic [4:0]  reg_tx_wm;
    logic [4:0]  reg_rx_wm;
    logic [4:0]  reg_rts_thresh;
    logic [7:0]  reg_int_en;
    logic [7:0]  reg_rx_to_bits;

    // Sticky W1C interrupt flags [7:2]
    logic        err_rx_overrun;
    logic        err_frame;
    logic        err_parity;
    logic        err_noise;
    logic        err_break;
    logic        err_rx_timeout;

    // -------------------------------------------------------------------------
    // 16-entry TX and RX FIFOs
    // -------------------------------------------------------------------------
    logic [7:0] tx_fifo_mem [0:15];
    logic [3:0] tx_wr_ptr, tx_rd_ptr;
    logic [4:0] tx_count;

    logic [7:0] rx_fifo_mem [0:15];
    logic [3:0] rx_wr_ptr, rx_rd_ptr;
    logic [4:0] rx_count;

    wire tx_full  = (tx_count == 5'd16);
    wire tx_empty = (tx_count == 5'd0);
    wire rx_full  = (rx_count == 5'd16);
    wire rx_empty = (rx_count == 5'd0);

    wire tx_fifo_clr = apb_write && (paddr == 8'h00) && pstrb[1] && pwdata[13];
    wire rx_fifo_clr = apb_write && (paddr == 8'h00) && pstrb[1] && pwdata[14];

    // Hardware RTS output
    assign rts_n = ctrl_auto_rts ? !(ctrl_rx_en && (rx_count < reg_rts_thresh)) : !ctrl_rts_force;

    // Helpers for data width & parity
    function automatic logic [3:0] width_from_code(input logic [1:0] code);
        case (code)
            2'b00: width_from_code = 4'd8;
            2'b01: width_from_code = 4'd7;
            2'b10: width_from_code = 4'd6;
            default: width_from_code = 4'd5;
        endcase
    endfunction

    function automatic logic [7:0] mask_data(input logic [7:0] d, input logic [1:0] code);
        case (code)
            2'b00: mask_data = d;
            2'b01: mask_data = {1'b0, d[6:0]};
            2'b10: mask_data = {2'b0, d[5:0]};
            default: mask_data = {3'b0, d[4:0]};
        endcase
    endfunction

    function automatic logic calc_parity_bit(input logic [7:0] d, input logic [1:0] wcode, input logic [2:0] pmode);
        logic [7:0] md;
        md = mask_data(d, wcode);
        case (pmode)
            3'd1: calc_parity_bit = ^md;       // Even
            3'd2: calc_parity_bit = ~(^md);    // Odd
            3'd3: calc_parity_bit = 1'b1;      // Mark
            3'd4: calc_parity_bit = 1'b0;      // Space
            default: calc_parity_bit = 1'b0;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Fractional 16x Oversampling Tick Generator (exact 16*INT + FRAC cycles/bit)
    // -------------------------------------------------------------------------
    wire [11:0] eff_baud_int = (reg_baud_int == 12'd0) ? 12'd1 : reg_baud_int;
    logic [12:0] tick_cnt;
    logic [3:0]  frac_acc;
    logic        tick_16x;

    // Separate synchronized 16x tick for RX (re-synced on start falling edge!)
    logic [12:0] rx_tick_cnt;
    logic [3:0]  rx_frac_acc;
    logic        rx_tick_16x;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt <= 13'd0;
            frac_acc <= 4'd0;
            tick_16x <= 1'b0;
        end else begin
            if (tick_cnt == 13'd0) begin
                logic [4:0] sum_f;
                sum_f     = {1'b0, frac_acc} + {1'b0, reg_baud_frac};
                frac_acc <= sum_f[3:0];
                tick_cnt <= {1'b0, eff_baud_int} + (sum_f[4] ? 13'd1 : 13'd0) - 13'd1;
                tick_16x <= 1'b1;
            end else begin
                tick_cnt <= tick_cnt - 13'd1;
                tick_16x <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // TX FSM (uses 16x fractional ticks so each bit is exact 16*INT+FRAC cycles)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        TX_IDLE   = 3'd0,
        TX_START  = 3'd1,
        TX_DATA   = 3'd2,
        TX_PARITY = 3'd3,
        TX_STOP1  = 3'd4,
        TX_STOP2  = 3'd5
    } tx_state_t;

    tx_state_t   tx_state;
    logic [3:0]  tx_os_cnt;       // 0..15 oversampling ticks per bit
    logic [2:0]  tx_bit_idx;
    logic [2:0]  tx_last_bit_idx;
    logic [7:0]  tx_shift_reg;
    logic        tx_parity_bit;
    logic        tx_lat_parity_en;
    logic        tx_lat_stop_2bit;
    logic        txd_reg;

    wire tx_busy = (tx_state != TX_IDLE);
    assign txd   = (tx_state == TX_IDLE && ctrl_send_break) ? 1'b0 : txd_reg;

    wire cts_ok          = !ctrl_auto_cts || !cts_n;
    wire tx_bit_done     = tick_16x && (tx_os_cnt == 4'd15);
    wire tx_frame_ending = ((tx_state == TX_STOP1 && !tx_lat_stop_2bit) || (tx_state == TX_STOP2)) && tx_bit_done;
    wire tx_can_start    = ((tx_state == TX_IDLE) || tx_frame_ending) && !ctrl_send_break && cts_ok;
    wire tx_fifo_pop     = ctrl_tx_en && !tx_empty && !tx_fifo_clr && tx_can_start;

    wire tx_fifo_push_req = apb_write && (paddr == 8'h08) && pstrb[0] && !tx_fifo_clr;
    wire tx_fifo_push     = tx_fifo_push_req && (!tx_full || tx_fifo_pop);

    // -------------------------------------------------------------------------
    // RX FSM (16x oversampling + 3-sample majority vote at ticks 7, 8, 9 + Break + Timeout)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        RX_IDLE       = 3'd0,
        RX_START      = 3'd1,
        RX_DATA       = 3'd2,
        RX_PARITY     = 3'd3,
        RX_STOP1      = 3'd4,
        RX_STOP2      = 3'd5,
        RX_WAIT_MARK  = 3'd6
    } rx_state_t;

    rx_state_t   rx_state;
    logic [3:0]  rx_os_cnt;
    logic        rx_s7, rx_s8;
    logic [2:0]  rx_bit_idx;
    logic [2:0]  rx_last_bit_idx;
    logic [7:0]  rx_shift_reg;
    logic [1:0]  rx_lat_wcode;
    logic [2:0]  rx_lat_pmode;
    logic        rx_lat_stop_2bit;
    logic        rx_parity_rx_bit;
    logic        rx_parity_err_lat;
    logic        rx_stop1_val;
    logic        rx_noise_lat;
    logic        rx_line_d;
    logic [11:0] rx_idle_ticks; // Counts 16x ticks while RX_LEVEL > 0 and RX idle

    wire rx_line = ctrl_loopback ? txd : rxd;
    wire rx_busy = (rx_state != RX_IDLE) && (rx_state != RX_WAIT_MARK);

    // Combinational majority vote at tick 9
    wire rx_mv    = (rx_s7 & rx_s8) | (rx_s8 & rx_line) | (rx_s7 & rx_line);
    wire rx_noise = !(rx_s7 == rx_s8 && rx_s8 == rx_line);

    // RX completion signals (asserted on rx_tick_16x && rx_os_cnt == 9 of final stop bit)
    logic       rx_done_pulse;
    logic       rx_is_break;
    logic [7:0] rx_done_byte;
    logic       rx_set_frame_err;
    logic       rx_set_parity_err;
    logic       rx_set_noise_err;
    logic       rx_set_break_err;
    logic       rx_set_overrun;
    logic       rx_set_timeout;

    wire rx_fifo_pop_req = apb_read && (paddr == 8'h0C) && !rx_fifo_clr;
    wire rx_fifo_pop     = rx_fifo_pop_req && !rx_empty;
    wire rx_fifo_push    = rx_done_pulse && !rx_is_break && !rx_fifo_clr && (!rx_full || rx_fifo_pop);

    always_comb begin
        rx_done_pulse     = 1'b0;
        rx_is_break       = 1'b0;
        rx_done_byte      = mask_data(rx_shift_reg, rx_lat_wcode);
        rx_set_frame_err  = 1'b0;
        rx_set_parity_err = 1'b0;
        rx_set_noise_err  = 1'b0;
        rx_set_break_err  = 1'b0;
        rx_set_overrun    = 1'b0;

        if (rx_tick_16x && rx_os_cnt == 4'd9) begin
            if (rx_state == RX_STOP1 && !rx_lat_stop_2bit) begin
                rx_done_pulse = 1'b1;
                rx_is_break   = (rx_done_byte == 8'h00) &&
                                ((rx_lat_pmode == 3'd0) || (rx_parity_rx_bit == 1'b0)) &&
                                (rx_mv == 1'b0);
                rx_set_break_err  = rx_is_break;
                rx_set_frame_err  = !rx_is_break && (rx_mv == 1'b0);
                rx_set_parity_err = !rx_is_break && rx_parity_err_lat;
                rx_set_noise_err  = rx_noise_lat || rx_noise;
                rx_set_overrun    = !rx_is_break && !rx_fifo_clr && rx_full && !rx_fifo_pop;
            end else if (rx_state == RX_STOP2) begin
                rx_done_pulse = 1'b1;
                rx_is_break   = (rx_done_byte == 8'h00) &&
                                ((rx_lat_pmode == 3'd0) || (rx_parity_rx_bit == 1'b0)) &&
                                (rx_stop1_val == 1'b0) && (rx_mv == 1'b0);
                rx_set_break_err  = rx_is_break;
                rx_set_frame_err  = !rx_is_break && ((rx_stop1_val == 1'b0) || (rx_mv == 1'b0));
                rx_set_parity_err = !rx_is_break && rx_parity_err_lat;
                rx_set_noise_err  = rx_noise_lat || rx_noise;
                rx_set_overrun    = !rx_is_break && !rx_fifo_clr && rx_full && !rx_fifo_pop;
            end
        end
    end

    // Live watermarks & IRQ
    wire tx_wm_stat = (tx_count <= reg_tx_wm);
    wire rx_wm_stat = (reg_rx_wm != 5'd0) && (rx_count >= reg_rx_wm);
    wire [7:0] int_stat_vec = {err_rx_timeout, err_break, err_noise, err_parity, err_frame, err_rx_overrun, rx_wm_stat, tx_wm_stat};
    assign irq = |(int_stat_vec & reg_int_en);

    // -------------------------------------------------------------------------
    // CSR & Error Flag Sequential Logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_tx_en       <= 1'b0;
            ctrl_rx_en       <= 1'b0;
            ctrl_data_bits   <= 2'd0;
            ctrl_parity_mode <= 3'd0;
            ctrl_stop_2bit   <= 1'b0;
            ctrl_loopback    <= 1'b0;
            ctrl_auto_cts    <= 1'b0;
            ctrl_auto_rts    <= 1'b0;
            ctrl_rts_force   <= 1'b0;
            ctrl_send_break  <= 1'b0;
            reg_baud_int     <= 12'd1;
            reg_baud_frac    <= 4'd0;
            reg_tx_wm        <= 5'd4;
            reg_rx_wm        <= 5'd1;
            reg_rts_thresh   <= 5'd12;
            reg_int_en       <= 8'd0;
            reg_rx_to_bits   <= 8'd4;
            err_rx_overrun   <= 1'b0;
            err_frame        <= 1'b0;
            err_parity       <= 1'b0;
            err_noise        <= 1'b0;
            err_break        <= 1'b0;
            err_rx_timeout   <= 1'b0;
        end else begin
            if (apb_write) begin
                case (paddr)
                    8'h00: begin
                        if (pstrb[0]) begin
                            ctrl_tx_en       <= pwdata[0];
                            ctrl_rx_en       <= pwdata[1];
                            ctrl_data_bits   <= pwdata[3:2];
                            ctrl_parity_mode <= pwdata[6:4];
                            ctrl_stop_2bit   <= pwdata[7];
                        end
                        if (pstrb[1]) begin
                            ctrl_loopback    <= pwdata[8];
                            ctrl_auto_cts    <= pwdata[9];
                            ctrl_auto_rts    <= pwdata[10];
                            ctrl_rts_force   <= pwdata[11];
                            ctrl_send_break  <= pwdata[12];
                        end
                    end
                    8'h04: begin
                        if (pstrb[0]) begin
                            reg_baud_frac     <= pwdata[3:0];
                            reg_baud_int[3:0] <= pwdata[7:4];
                        end
                        if (pstrb[1]) reg_baud_int[11:4] <= pwdata[15:8];
                    end
                    8'h18: begin
                        if (pstrb[0]) reg_tx_wm      <= pwdata[4:0];
                        if (pstrb[1]) reg_rx_wm      <= pwdata[12:8];
                        if (pstrb[2]) reg_rts_thresh <= pwdata[20:16];
                    end
                    8'h1C: if (pstrb[0]) reg_int_en     <= pwdata[7:0];
                    8'h20: if (pstrb[0]) begin
                        if (pwdata[2]) err_rx_overrun <= 1'b0;
                        if (pwdata[3]) err_frame      <= 1'b0;
                        if (pwdata[4]) err_parity     <= 1'b0;
                        if (pwdata[5]) err_noise      <= 1'b0;
                        if (pwdata[6]) err_break      <= 1'b0;
                        if (pwdata[7]) err_rx_timeout <= 1'b0;
                    end
                    8'h24: if (pstrb[0]) reg_rx_to_bits <= pwdata[7:0];
                    default: ;
                endcase
            end

            // Hardware sets win same-cycle W1C races
            if (rx_set_overrun)    err_rx_overrun <= 1'b1;
            if (rx_set_frame_err)  err_frame      <= 1'b1;
            if (rx_set_parity_err) err_parity     <= 1'b1;
            if (rx_set_noise_err)  err_noise      <= 1'b1;
            if (rx_set_break_err)  err_break      <= 1'b1;
            if (rx_set_timeout)    err_rx_timeout <= 1'b1;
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
            if (tx_fifo_push) begin
                tx_fifo_mem[tx_wr_ptr] <= pwdata[7:0];
                tx_wr_ptr              <= tx_wr_ptr + 4'd1;
            end
            if (tx_fifo_pop) tx_rd_ptr <= tx_rd_ptr + 4'd1;
            case ({tx_fifo_push, tx_fifo_pop})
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
            if (rx_fifo_push) begin
                rx_fifo_mem[rx_wr_ptr] <= rx_done_byte;
                rx_wr_ptr              <= rx_wr_ptr + 4'd1;
            end
            if (rx_fifo_pop) rx_rd_ptr <= rx_rd_ptr + 4'd1;
            case ({rx_fifo_push, rx_fifo_pop})
                2'b10:   rx_count <= rx_count + 5'd1;
                2'b01:   rx_count <= rx_count - 5'd1;
                default: rx_count <= rx_count;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // TX FSM Sequential
    // -------------------------------------------------------------------------
    wire [7:0] tx_next_byte = tx_fifo_mem[tx_rd_ptr];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state         <= TX_IDLE;
            tx_os_cnt        <= 4'd0;
            tx_bit_idx       <= 3'd0;
            tx_last_bit_idx  <= 3'd7;
            tx_shift_reg     <= 8'd0;
            tx_parity_bit    <= 1'b0;
            tx_lat_parity_en <= 1'b0;
            tx_lat_stop_2bit <= 1'b0;
            txd_reg          <= 1'b1;
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    txd_reg <= 1'b1;
                    if (tx_fifo_pop) begin
                        tx_shift_reg     <= mask_data(tx_next_byte, ctrl_data_bits);
                        tx_last_bit_idx  <= width_from_code(ctrl_data_bits) - 4'd1;
                        tx_parity_bit    <= calc_parity_bit(tx_next_byte, ctrl_data_bits, ctrl_parity_mode);
                        tx_lat_parity_en <= (ctrl_parity_mode != 3'd0);
                        tx_lat_stop_2bit <= ctrl_stop_2bit;
                        tx_os_cnt        <= 4'd0;
                        tx_bit_idx       <= 3'd0;
                        txd_reg          <= 1'b0;
                        tx_state         <= TX_START;
                    end
                end

                TX_START: begin
                    if (tick_16x) begin
                        if (tx_os_cnt == 4'd15) begin
                            tx_os_cnt  <= 4'd0;
                            tx_bit_idx <= 3'd0;
                            txd_reg    <= tx_shift_reg[0];
                            tx_state   <= TX_DATA;
                        end else begin
                            tx_os_cnt <= tx_os_cnt + 4'd1;
                        end
                    end
                end

                TX_DATA: begin
                    if (tick_16x) begin
                        if (tx_os_cnt == 4'd15) begin
                            tx_os_cnt <= 4'd0;
                            if (tx_bit_idx == tx_last_bit_idx) begin
                                if (tx_lat_parity_en) begin
                                    txd_reg  <= tx_parity_bit;
                                    tx_state <= TX_PARITY;
                                end else begin
                                    txd_reg  <= 1'b1;
                                    tx_state <= TX_STOP1;
                                end
                            end else begin
                                tx_bit_idx <= tx_bit_idx + 3'd1;
                                txd_reg    <= tx_shift_reg[tx_bit_idx + 3'd1];
                            end
                        end else begin
                            tx_os_cnt <= tx_os_cnt + 4'd1;
                        end
                    end
                end

                TX_PARITY: begin
                    if (tick_16x) begin
                        if (tx_os_cnt == 4'd15) begin
                            tx_os_cnt <= 4'd0;
                            txd_reg   <= 1'b1;
                            tx_state  <= TX_STOP1;
                        end else begin
                            tx_os_cnt <= tx_os_cnt + 4'd1;
                        end
                    end
                end

                TX_STOP1: begin
                    if (tick_16x) begin
                        if (tx_os_cnt == 4'd15) begin
                            tx_os_cnt <= 4'd0;
                            if (tx_lat_stop_2bit) begin
                                txd_reg  <= 1'b1;
                                tx_state <= TX_STOP2;
                            end else if (tx_fifo_pop) begin
                                tx_shift_reg     <= mask_data(tx_next_byte, ctrl_data_bits);
                                tx_last_bit_idx  <= width_from_code(ctrl_data_bits) - 4'd1;
                                tx_parity_bit    <= calc_parity_bit(tx_next_byte, ctrl_data_bits, ctrl_parity_mode);
                                tx_lat_parity_en <= (ctrl_parity_mode != 3'd0);
                                tx_lat_stop_2bit <= ctrl_stop_2bit;
                                tx_bit_idx       <= 3'd0;
                                txd_reg          <= 1'b0;
                                tx_state         <= TX_START;
                            end else begin
                                txd_reg  <= 1'b1;
                                tx_state <= TX_IDLE;
                            end
                        end else begin
                            tx_os_cnt <= tx_os_cnt + 4'd1;
                        end
                    end
                end

                TX_STOP2: begin
                    if (tick_16x) begin
                        if (tx_os_cnt == 4'd15) begin
                            tx_os_cnt <= 4'd0;
                            if (tx_fifo_pop) begin
                                tx_shift_reg     <= mask_data(tx_next_byte, ctrl_data_bits);
                                tx_last_bit_idx  <= width_from_code(ctrl_data_bits) - 4'd1;
                                tx_parity_bit    <= calc_parity_bit(tx_next_byte, ctrl_data_bits, ctrl_parity_mode);
                                tx_lat_parity_en <= (ctrl_parity_mode != 3'd0);
                                tx_lat_stop_2bit <= ctrl_stop_2bit;
                                tx_bit_idx       <= 3'd0;
                                txd_reg          <= 1'b0;
                                tx_state         <= TX_START;
                            end else begin
                                txd_reg  <= 1'b1;
                                tx_state <= TX_IDLE;
                            end
                        end else begin
                            tx_os_cnt <= tx_os_cnt + 4'd1;
                        end
                    end
                end

                default: begin
                    tx_state <= TX_IDLE;
                    txd_reg  <= 1'b1;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // RX Independent Re-Synced Fractional 16x Tick + Majority-Vote FSM + Idle Timeout
    // -------------------------------------------------------------------------
    wire rx_start_edge = ctrl_rx_en && (rx_state == RX_IDLE) && (rx_line == 1'b0) && (rx_line_d == 1'b1);
    assign rx_tick_16x = (rx_tick_cnt == 13'd0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_tick_cnt <= 13'd0;
            rx_frac_acc <= 4'd0;
        end else if (rx_start_edge) begin
            // Sync fractional generator cleanly to the start bit falling edge
            rx_frac_acc <= 4'd0;
            rx_tick_cnt <= {1'b0, eff_baud_int} - 13'd1;
        end else begin
            if (rx_tick_cnt == 13'd0) begin
                logic [4:0] sum_f;
                sum_f        = {1'b0, rx_frac_acc} + {1'b0, reg_baud_frac};
                rx_frac_acc <= sum_f[3:0];
                rx_tick_cnt <= {1'b0, eff_baud_int} + (sum_f[4] ? 13'd1 : 13'd0) - 13'd1;
            end else begin
                rx_tick_cnt <= rx_tick_cnt - 13'd1;
            end
        end
    end

    wire [11:0] rx_to_limit = {reg_rx_to_bits, 4'b0000}; // TO_BITS * 16 ticks
    assign rx_set_timeout = ctrl_rx_en && (reg_rx_to_bits != 8'd0) && !rx_empty &&
                            (rx_state == RX_IDLE) && !rx_fifo_pop && !rx_fifo_clr &&
                            tick_16x && (rx_idle_ticks >= (rx_to_limit - 12'd1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_state          <= RX_IDLE;
            rx_os_cnt         <= 4'd0;
            rx_s7             <= 1'b1;
            rx_s8             <= 1'b1;
            rx_bit_idx        <= 3'd0;
            rx_last_bit_idx   <= 3'd7;
            rx_shift_reg      <= 8'd0;
            rx_lat_wcode      <= 2'd0;
            rx_lat_pmode      <= 3'd0;
            rx_lat_stop_2bit  <= 1'b0;
            rx_parity_rx_bit  <= 1'b0;
            rx_parity_err_lat <= 1'b0;
            rx_stop1_val      <= 1'b1;
            rx_noise_lat      <= 1'b0;
            rx_line_d         <= 1'b1;
            rx_idle_ticks     <= 12'd0;
        end else begin
            rx_line_d <= rx_line;

            // RX Idle Timeout counter
            if (!ctrl_rx_en || rx_empty || rx_fifo_pop || rx_fifo_clr || rx_done_pulse || (rx_state != RX_IDLE) || (reg_rx_to_bits == 8'd0)) begin
                rx_idle_ticks <= 12'd0;
            end else if (tick_16x) begin
                if (rx_idle_ticks >= (rx_to_limit - 12'd1)) rx_idle_ticks <= 12'd0;
                else                                        rx_idle_ticks <= rx_idle_ticks + 12'd1;
            end

            case (rx_state)
                RX_IDLE: begin
                    if (rx_start_edge) begin
                        rx_lat_wcode      <= ctrl_data_bits;
                        rx_last_bit_idx   <= width_from_code(ctrl_data_bits) - 4'd1;
                        rx_lat_pmode      <= ctrl_parity_mode;
                        rx_lat_stop_2bit  <= ctrl_stop_2bit;
                        rx_os_cnt         <= 4'd1;
                        rx_bit_idx        <= 3'd0;
                        rx_shift_reg      <= 8'd0;
                        rx_parity_rx_bit  <= 1'b0;
                        rx_parity_err_lat <= 1'b0;
                        rx_stop1_val      <= 1'b1;
                        rx_noise_lat      <= 1'b0;
                        rx_state          <= RX_START;
                    end
                end

                RX_START: begin
                    if (rx_tick_16x) begin
                        if (rx_os_cnt == 4'd7) rx_s7 <= rx_line;
                        if (rx_os_cnt == 4'd8) rx_s8 <= rx_line;
                        if (rx_os_cnt == 4'd9) begin
                            if (rx_mv == 1'b1) begin
                                rx_state <= RX_IDLE; // False start glitch
                            end else if (rx_noise) begin
                                rx_noise_lat <= 1'b1;
                            end
                        end
                        if (rx_os_cnt == 4'd15) begin
                            rx_os_cnt  <= 4'd0;
                            rx_bit_idx <= 3'd0;
                            rx_state   <= RX_DATA;
                        end else begin
                            rx_os_cnt <= rx_os_cnt + 4'd1;
                        end
                    end
                end

                RX_DATA: begin
                    if (rx_tick_16x) begin
                        if (rx_os_cnt == 4'd7) rx_s7 <= rx_line;
                        if (rx_os_cnt == 4'd8) rx_s8 <= rx_line;
                        if (rx_os_cnt == 4'd9) begin
                            rx_shift_reg[rx_bit_idx] <= rx_mv;
                            if (rx_noise) rx_noise_lat <= 1'b1;
                        end
                        if (rx_os_cnt == 4'd15) begin
                            rx_os_cnt <= 4'd0;
                            if (rx_bit_idx == rx_last_bit_idx) begin
                                if (rx_lat_pmode != 3'd0) rx_state <= RX_PARITY;
                                else                      rx_state <= RX_STOP1;
                            end else begin
                                rx_bit_idx <= rx_bit_idx + 3'd1;
                            end
                        end else begin
                            rx_os_cnt <= rx_os_cnt + 4'd1;
                        end
                    end
                end

                RX_PARITY: begin
                    if (rx_tick_16x) begin
                        if (rx_os_cnt == 4'd7) rx_s7 <= rx_line;
                        if (rx_os_cnt == 4'd8) rx_s8 <= rx_line;
                        if (rx_os_cnt == 4'd9) begin
                            rx_parity_rx_bit  <= rx_mv;
                            rx_parity_err_lat <= (rx_mv != calc_parity_bit(rx_shift_reg, rx_lat_wcode, rx_lat_pmode));
                            if (rx_noise) rx_noise_lat <= 1'b1;
                        end
                        if (rx_os_cnt == 4'd15) begin
                            rx_os_cnt <= 4'd0;
                            rx_state  <= RX_STOP1;
                        end else begin
                            rx_os_cnt <= rx_os_cnt + 4'd1;
                        end
                    end
                end

                RX_STOP1: begin
                    if (rx_tick_16x) begin
                        if (rx_os_cnt == 4'd7) rx_s7 <= rx_line;
                        if (rx_os_cnt == 4'd8) rx_s8 <= rx_line;
                        if (rx_os_cnt == 4'd9) begin
                            rx_stop1_val <= rx_mv;
                            if (!rx_lat_stop_2bit) begin
                                // Frame completes at tick 9 (before stop bit finishes -> ready for next start!)
                                if (rx_is_break) rx_state <= RX_WAIT_MARK;
                                else             rx_state <= RX_IDLE;
                            end else if (rx_noise) begin
                                rx_noise_lat <= 1'b1;
                            end
                        end
                        if (rx_os_cnt == 4'd15 && rx_lat_stop_2bit) begin
                            rx_os_cnt <= 4'd0;
                            rx_state  <= RX_STOP2;
                        end else if (rx_lat_stop_2bit || rx_os_cnt < 4'd9) begin
                            rx_os_cnt <= rx_os_cnt + 4'd1;
                        end
                    end
                end

                RX_STOP2: begin
                    if (rx_tick_16x) begin
                        if (rx_os_cnt == 4'd7) rx_s7 <= rx_line;
                        if (rx_os_cnt == 4'd8) rx_s8 <= rx_line;
                        if (rx_os_cnt == 4'd9) begin
                            if (rx_is_break) rx_state <= RX_WAIT_MARK;
                            else             rx_state <= RX_IDLE;
                        end else begin
                            rx_os_cnt <= rx_os_cnt + 4'd1;
                        end
                    end
                end

                RX_WAIT_MARK: begin
                    if (rx_line == 1'b1) rx_state <= RX_IDLE;
                end

                default: rx_state <= RX_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // APB4 Read Mux
    // -------------------------------------------------------------------------
    always_comb begin
        prdata = 32'h0;
        case (paddr)
            8'h00: prdata = {19'd0, ctrl_send_break, ctrl_rts_force, ctrl_auto_rts, ctrl_auto_cts,
                             ctrl_loopback, ctrl_stop_2bit, ctrl_parity_mode, ctrl_data_bits,
                             ctrl_rx_en, ctrl_tx_en};
            8'h04: prdata = {16'd0, reg_baud_int, reg_baud_frac};
            8'h08: prdata = 32'h0;
            8'h0C: prdata = rx_empty ? 32'h0 : {24'd0, rx_fifo_mem[rx_rd_ptr]};
            8'h10: prdata = {25'd0, cts_n, rx_busy, tx_busy, rx_empty, rx_full, tx_empty, tx_full};
            8'h14: prdata = {19'd0, rx_count, 3'd0, tx_count};
            8'h18: prdata = {11'd0, reg_rts_thresh, 3'd0, reg_rx_wm, 3'd0, reg_tx_wm};
            8'h1C: prdata = {24'd0, reg_int_en};
            8'h20: prdata = {24'd0, int_stat_vec};
            8'h24: prdata = {24'd0, reg_rx_to_bits};
            default: prdata = 32'h0;
        endcase
    end

endmodule
