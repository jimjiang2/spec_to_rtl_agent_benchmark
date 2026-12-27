`timescale 1ns/1ps

module can20b_ctrl (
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
    input  logic        can_rx,
    output logic        can_tx,
    output logic        irq
);

    wire _unused_pprot = &{1'b0, pprot};
    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    wire apb_wr = psel && penable && pwrite;

    // -------------------------------------------------------------------------
    // Helper: CAN 2.0B CRC-15 Step (poly 0x4599)
    // -------------------------------------------------------------------------
    function automatic logic [14:0] crc15_step(input logic [14:0] crc, input logic bit_in);
        logic nxt;
        nxt = bit_in ^ crc[14];
        crc15_step = {crc[13:0], 1'b0} ^ (nxt ? 15'h4599 : 15'h0000);
    endfunction

    // -------------------------------------------------------------------------
    // CSR Registers
    // -------------------------------------------------------------------------
    logic        ctrl_enable;
    logic        ctrl_loopback;
    logic        ctrl_listen_only;
    logic        ctrl_one_shot;
    logic [15:0] reg_bit_div;
    logic [4:0]  reg_int_en;
    logic [4:0]  reg_int_stat; // [0]TX_DONE [1]RX_EVT [2]ARB_LOST [3]ERR [4]BUS_OFF
    logic [2:0]  reg_last_err; // 0=None 1=Stuff 2=CRC 3=ACK 4=Form 5=Bit

    logic [28:0] reg_filter_id;
    logic [28:0] reg_filter_mask;

    // TX Buffer CSRs
    logic [28:0] tx_id;
    logic        tx_rtr;
    logic        tx_ide;
    logic [3:0]  tx_dlc;
    logic [31:0] tx_data0;
    logic [31:0] tx_data1;

    // RX Buffer CSRs
    logic        rx_avail;
    logic [28:0] rx_id_buf;
    logic        rx_rtr_buf;
    logic        rx_ide_buf;
    logic [3:0]  rx_dlc_buf;
    logic [31:0] rx_data0_buf;
    logic [31:0] rx_data1_buf;

    // Error Confinement Counters (TEC 0..256, REC 0..255)
    logic [8:0]  tec;
    logic [8:0]  rec;
    logic        bus_off;
    logic [7:0]  bus_off_rec_cnt;

    wire [1:0] err_state = bus_off ? 2'b10 : ((tec >= 9'd128 || rec >= 9'd128) ? 2'b01 : 2'b00);
    assign irq = |(reg_int_stat & reg_int_en);

    // -------------------------------------------------------------------------
    // TX Bitstream Pre-Builder (unstuffed bits from SOF through last DATA bit)
    // -------------------------------------------------------------------------
    logic [103:0] tx_frame_bits;
    logic [6:0]   tx_frame_len;

    wire [3:0]  tx_nbytes   = tx_rtr ? 4'd0 : ((tx_dlc > 4'd8) ? 4'd8 : tx_dlc);
    wire [63:0] tx_data_all = {tx_data1, tx_data0};

    always_comb begin
        int idx;
        tx_frame_bits = '0;
        idx = 0;
        tx_frame_bits[idx] = 1'b0; idx++; // SOF
        if (!tx_ide) begin
            for (int i = 10; i >= 0; i--) begin tx_frame_bits[idx] = tx_id[i]; idx++; end
            tx_frame_bits[idx] = tx_rtr; idx++;
            tx_frame_bits[idx] = 1'b0;   idx++; // IDE=0
            tx_frame_bits[idx] = 1'b0;   idx++; // r0=0
        end else begin
            for (int i = 28; i >= 18; i--) begin tx_frame_bits[idx] = tx_id[i]; idx++; end
            tx_frame_bits[idx] = 1'b1;     idx++; // SRR=1
            tx_frame_bits[idx] = 1'b1;     idx++; // IDE=1
            for (int i = 17; i >= 0; i--)  begin tx_frame_bits[idx] = tx_id[i]; idx++; end
            tx_frame_bits[idx] = tx_rtr;   idx++;
            tx_frame_bits[idx] = 1'b0;     idx++; // r1=0
            tx_frame_bits[idx] = 1'b0;     idx++; // r0=0
        end
        for (int i = 3; i >= 0; i--) begin tx_frame_bits[idx] = tx_dlc[i]; idx++; end
        for (int b = 0; b < 8; b++) begin
            if (b < tx_nbytes) begin
                for (int bit_i = 7; bit_i >= 0; bit_i--) begin
                    tx_frame_bits[idx] = tx_data_all[b*8 + bit_i];
                    idx++;
                end
            end
        end
        tx_frame_len = idx[6:0];
    end

    // -------------------------------------------------------------------------
    // Unified CAN 2.0B Bit Engine + RX/TX Protocol FSM
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        F_IDLE      = 4'd0,
        F_SOF       = 4'd1,
        F_ID_A      = 4'd2,
        F_RTR_SRR   = 4'd3,
        F_IDE       = 4'd4,
        F_ID_B      = 4'd5,
        F_EXT_RTR   = 4'd6,
        F_CTRL      = 4'd7,
        F_DATA      = 4'd8,
        F_CRC       = 4'd9,
        F_CRC_STUFF = 4'd10, // Optional trailing stuff bit if last 5 CRC bits are identical
        F_CRC_DELIM = 4'd11,
        F_ACK_SLOT  = 4'd12,
        F_ACK_DELIM = 4'd13,
        F_EOF       = 4'd14,
        F_ERR_IFS   = 4'd15  // Error Flag / Delimiter / IFS
    } fstate_t;

    fstate_t     fstate;
    logic [1:0]  err_sub;      // 0=IFS(3b), 1=ERR_FLAG(6b), 2=ERR_DELIM(8b)
    logic [15:0] bit_cnt;
    logic        can_tx_r;
    logic        rx_in_d;

    logic        tx_pending;
    logic        tx_active;
    logic [6:0]  tx_pos;
    logic        tx_in_crc;
    logic [3:0]  tx_crc_idx;
    logic [14:0] tx_crc_calc;
    logic [2:0]  tx_stuff_cnt;
    logic        tx_last_bit;
    logic        tx_cur_is_stuff;
    logic        tx_cur_bit;

    // Live RX decoder state
    logic [2:0]  rx_stuff_cnt;
    logic        rx_last_bit;
    logic        rx_was_stuff_bit;
    logic [14:0] rx_crc_calc;
    logic [14:0] rx_crc_rx;
    logic [10:0] rx_id_a;
    logic [17:0] rx_id_b;
    logic        rx_rtr_cur;
    logic        rx_ide_cur;
    logic [3:0]  rx_dlc_cur;
    logic [63:0] rx_data_cur;
    logic [6:0]  field_cnt;
    logic        rx_crc_ok;
    logic        rx_crc_err_pend; // Deferred CRC error -> Error Flag emitted after ACK_DELIM per CAN 2.0B!

    assign can_tx = can_tx_r;
    wire rx_in    = ctrl_loopback ? can_tx_r : can_rx;
    wire bus_busy = (fstate != F_IDLE);

    wire [15:0] bit_period = reg_bit_div + 16'd1;
    wire [15:0] sample_pt  = (bit_period * 16'd3) >> 2;
    wire at_sample = (bit_cnt == sample_pt);
    wire at_end    = (bit_cnt == reg_bit_div);

    wire in_stuffed_region = (fstate == F_SOF) || (fstate == F_ID_A) || (fstate == F_RTR_SRR) ||
                             (fstate == F_IDE) || (fstate == F_ID_B) || (fstate == F_EXT_RTR) ||
                             (fstate == F_CTRL) || (fstate == F_DATA) || (fstate == F_CRC) ||
                             (fstate == F_CRC_STUFF);

    wire in_arb_region = (fstate == F_ID_A) || (fstate == F_RTR_SRR) || (fstate == F_IDE) ||
                         (fstate == F_ID_B) || (fstate == F_EXT_RTR);

    wire [3:0]  rx_nbytes_cur = rx_rtr_cur ? 4'd0 : ((rx_dlc_cur > 4'd8) ? 4'd8 : rx_dlc_cur);
    wire [6:0]  rx_data_bits  = {rx_nbytes_cur, 3'b000};
    wire [28:0] rx_full_id    = rx_ide_cur ? {rx_id_a, rx_id_b} : {18'd0, rx_id_a};

    // Effective enable including same-cycle APB write to CTRL
    wire eff_ctrl_en = (apb_wr && paddr == 8'h00 && pstrb[0]) ? pwdata[0] : ctrl_enable;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_enable      <= 1'b0;
            ctrl_loopback    <= 1'b0;
            ctrl_listen_only <= 1'b0;
            ctrl_one_shot    <= 1'b0;
            reg_bit_div      <= 16'd7;
            reg_int_en       <= 5'd0;
            reg_int_stat     <= 5'd0;
            reg_last_err     <= 3'd0;
            reg_filter_id    <= 29'd0;
            reg_filter_mask  <= 29'd0;
            tx_id            <= 29'd0;
            tx_rtr           <= 1'b0;
            tx_ide           <= 1'b0;
            tx_dlc           <= 4'd0;
            tx_data0         <= 32'd0;
            tx_data1         <= 32'd0;
            rx_avail         <= 1'b0;
            rx_id_buf        <= 29'd0;
            rx_rtr_buf       <= 1'b0;
            rx_ide_buf       <= 1'b0;
            rx_dlc_buf       <= 4'd0;
            rx_data0_buf     <= 32'd0;
            rx_data1_buf     <= 32'd0;
            tec              <= 9'd0;
            rec              <= 9'd0;
            bus_off          <= 1'b0;
            bus_off_rec_cnt  <= 8'd0;

            fstate           <= F_IDLE;
            err_sub          <= 2'd0;
            bit_cnt          <= 16'd0;
            can_tx_r         <= 1'b1;
            rx_in_d          <= 1'b1;
            tx_pending       <= 1'b0;
            tx_active        <= 1'b0;
            tx_pos           <= 7'd0;
            tx_in_crc        <= 1'b0;
            tx_crc_idx       <= 4'd14;
            tx_crc_calc      <= 15'd0;
            tx_stuff_cnt     <= 3'd0;
            tx_last_bit      <= 1'b1;
            tx_cur_is_stuff  <= 1'b0;
            tx_cur_bit       <= 1'b1;
            rx_stuff_cnt     <= 3'd0;
            rx_last_bit      <= 1'b1;
            rx_was_stuff_bit <= 1'b0;
            rx_crc_calc      <= 15'd0;
            rx_crc_rx        <= 15'd0;
            rx_id_a          <= 11'd0;
            rx_id_b          <= 18'd0;
            rx_rtr_cur       <= 1'b0;
            rx_ide_cur       <= 1'b0;
            rx_dlc_cur       <= 4'd0;
            rx_data_cur      <= 64'd0;
            field_cnt        <= 7'd0;
            rx_crc_ok        <= 1'b0;
            rx_crc_err_pend  <= 1'b0;
        end else begin
            rx_in_d <= rx_in;

            // 1. APB4 CSR Writes
            if (apb_wr) begin
                case (paddr)
                    8'h00: if (pstrb[0]) begin
                        ctrl_enable      <= pwdata[0];
                        ctrl_loopback    <= pwdata[1];
                        ctrl_listen_only <= pwdata[2];
                        ctrl_one_shot    <= pwdata[3];
                        if (pwdata[4] && pwdata[0] && !pwdata[2] && !bus_off) tx_pending <= 1'b1;
                        if (pwdata[5]) rx_avail <= 1'b0;
                    end
                    8'h04: begin
                        if (pstrb[0]) reg_bit_div[7:0]  <= pwdata[7:0];
                        if (pstrb[1]) reg_bit_div[15:8] <= pwdata[15:8];
                    end
                    8'h10: if (pstrb[0]) reg_int_en   <= pwdata[4:0];
                    8'h14: if (pstrb[0]) reg_int_stat <= reg_int_stat & ~pwdata[4:0];
                    8'h18: begin
                        if (pstrb[0]) reg_filter_id[7:0]   <= pwdata[7:0];
                        if (pstrb[1]) reg_filter_id[15:8]  <= pwdata[15:8];
                        if (pstrb[2]) reg_filter_id[23:16] <= pwdata[23:16];
                        if (pstrb[3]) reg_filter_id[28:24] <= pwdata[28:24];
                    end
                    8'h1C: begin
                        if (pstrb[0]) reg_filter_mask[7:0]   <= pwdata[7:0];
                        if (pstrb[1]) reg_filter_mask[15:8]  <= pwdata[15:8];
                        if (pstrb[2]) reg_filter_mask[23:16] <= pwdata[23:16];
                        if (pstrb[3]) reg_filter_mask[28:24] <= pwdata[28:24];
                    end
                    8'h20: begin
                        if (pstrb[0]) tx_id[7:0]   <= pwdata[7:0];
                        if (pstrb[1]) tx_id[15:8]  <= pwdata[15:8];
                        if (pstrb[2]) tx_id[23:16] <= pwdata[23:16];
                        if (pstrb[3]) begin
                            tx_id[28:24] <= pwdata[28:24];
                            tx_rtr       <= pwdata[29];
                            tx_ide       <= pwdata[30];
                        end
                    end
                    8'h24: if (pstrb[0]) tx_dlc <= pwdata[3:0];
                    8'h28: begin
                        if (pstrb[0]) tx_data0[7:0]   <= pwdata[7:0];
                        if (pstrb[1]) tx_data0[15:8]  <= pwdata[15:8];
                        if (pstrb[2]) tx_data0[23:16] <= pwdata[23:16];
                        if (pstrb[3]) tx_data0[31:24] <= pwdata[31:24];
                    end
                    8'h2C: begin
                        if (pstrb[0]) tx_data1[7:0]   <= pwdata[7:0];
                        if (pstrb[1]) tx_data1[15:8]  <= pwdata[15:8];
                        if (pstrb[2]) tx_data1[23:16] <= pwdata[23:16];
                        if (pstrb[3]) tx_data1[31:24] <= pwdata[31:24];
                    end
                    default: ;
                endcase
            end

            // 2. CAN Protocol Engine
            if (!eff_ctrl_en) begin
                fstate          <= F_IDLE;
                err_sub         <= 2'd0;
                bit_cnt         <= 16'd0;
                can_tx_r        <= 1'b1;
                tx_active       <= 1'b0;
                tx_pending      <= 1'b0;
                bus_off_rec_cnt <= 8'd0;
            end else if (bus_off) begin
                can_tx_r   <= 1'b1;
                tx_active  <= 1'b0;
                tx_pending <= 1'b0;
                fstate     <= F_IDLE;
                if (at_end) bit_cnt <= 16'd0;
                else        bit_cnt <= bit_cnt + 16'd1;
                if (at_sample) begin
                    if (rx_in == 1'b1) begin
                        if (bus_off_rec_cnt == 8'd127) begin
                            bus_off         <= 1'b0;
                            tec             <= 9'd0;
                            rec             <= 9'd0;
                            bus_off_rec_cnt <= 8'd0;
                        end else begin
                            bus_off_rec_cnt <= bus_off_rec_cnt + 8'd1;
                        end
                    end else begin
                        bus_off_rec_cnt <= 8'd0;
                    end
                end
            end else begin
                case (fstate)
                    F_IDLE: begin
                        can_tx_r        <= 1'b1;
                        err_sub         <= 2'd0;
                        rx_crc_err_pend <= 1'b0;
                        if (rx_in == 1'b0 && rx_in_d == 1'b1) begin
                            fstate           <= F_SOF;
                            bit_cnt          <= 16'd1;
                            tx_active        <= 1'b0;
                            rx_stuff_cnt     <= 3'd0;
                            rx_last_bit      <= 1'b1;
                            rx_was_stuff_bit <= 1'b0;
                            rx_crc_calc      <= 15'd0;
                            rx_crc_rx        <= 15'd0;
                            rx_data_cur      <= 64'd0;
                            field_cnt        <= 7'd0;
                            rx_crc_ok        <= 1'b0;
                        end else if (tx_pending && !ctrl_listen_only && rx_in == 1'b1) begin
                            fstate           <= F_SOF;
                            bit_cnt          <= 16'd0;
                            can_tx_r         <= 1'b0; // SOF
                            tx_active        <= 1'b1;
                            tx_pos           <= 7'd0;
                            tx_in_crc        <= 1'b0;
                            tx_crc_idx       <= 4'd14;
                            tx_crc_calc      <= 15'd0;
                            tx_stuff_cnt     <= 3'd1;
                            tx_last_bit      <= 1'b0;
                            tx_cur_is_stuff  <= 1'b0;
                            tx_cur_bit       <= 1'b0;
                            rx_stuff_cnt     <= 3'd0;
                            rx_last_bit      <= 1'b1;
                            rx_was_stuff_bit <= 1'b0;
                            rx_crc_calc      <= 15'd0;
                            rx_crc_rx        <= 15'd0;
                            rx_data_cur      <= 64'd0;
                            field_cnt        <= 7'd0;
                            rx_crc_ok        <= 1'b0;
                        end else begin
                            bit_cnt <= 16'd0;
                        end
                    end

                    // ---- Error Flag (err_sub=1, 6b), Error Delim (err_sub=2, 8b), IFS (err_sub=0, 3b) ----
                    F_ERR_IFS: begin
                        if (bit_cnt == 16'd0) begin
                            if (err_sub == 2'd1 && (err_state == 2'b00) && !ctrl_listen_only) begin
                                can_tx_r <= 1'b0;
                            end else begin
                                can_tx_r <= 1'b1;
                            end
                        end
                        if (at_end) begin
                            bit_cnt <= 16'd0;
                            if (err_sub == 2'd1) begin
                                if (field_cnt == 7'd5) begin
                                    err_sub   <= 2'd2;
                                    field_cnt <= 7'd0;
                                    can_tx_r  <= 1'b1;
                                end else begin
                                    field_cnt <= field_cnt + 7'd1;
                                end
                            end else if (err_sub == 2'd2) begin
                                if (field_cnt == 7'd7) begin
                                    err_sub   <= 2'd0;
                                    field_cnt <= 7'd0;
                                    can_tx_r  <= 1'b1;
                                end else begin
                                    field_cnt <= field_cnt + 7'd1;
                                end
                            end else begin
                                // IFS: 3 recessive bits
                                if (field_cnt == 7'd2) begin
                                    field_cnt <= 7'd0;
                                    fstate    <= F_IDLE;
                                end else begin
                                    field_cnt <= field_cnt + 7'd1;
                                end
                            end
                        end else begin
                            bit_cnt <= bit_cnt + 16'd1;
                        end
                    end

                    // ---- Active CAN 2.0B Frame States (SOF .. EOF) ----
                    default: begin
                        logic       trigger_err;
                        logic [2:0] err_code;
                        trigger_err = 1'b0;
                        err_code    = 3'd0;

                        // A. Sample Point
                        if (at_sample) begin
                            if (in_stuffed_region) begin
                                if (rx_stuff_cnt == 3'd5) begin
                                    if (rx_in == rx_last_bit) begin
                                        trigger_err = 1'b1;
                                        err_code    = 3'd1; // Stuff Error
                                    end else begin
                                        rx_last_bit      <= rx_in;
                                        rx_stuff_cnt     <= 3'd1;
                                        rx_was_stuff_bit <= 1'b1;
                                        if (tx_active && (tx_cur_bit != rx_in)) begin
                                            if (in_arb_region && tx_cur_bit == 1'b1 && rx_in == 1'b0) begin
                                                tx_active       <= 1'b0;
                                                can_tx_r        <= 1'b1;
                                                reg_int_stat[2] <= 1'b1;
                                                if (ctrl_one_shot) tx_pending <= 1'b0;
                                            end else begin
                                                trigger_err = 1'b1;
                                                err_code    = 3'd5;
                                            end
                                        end
                                    end
                                end else begin
                                    rx_was_stuff_bit <= 1'b0;
                                    if (rx_stuff_cnt == 3'd0 || rx_in != rx_last_bit) begin
                                        rx_last_bit  <= rx_in;
                                        rx_stuff_cnt <= 3'd1;
                                    end else begin
                                        rx_stuff_cnt <= rx_stuff_cnt + 3'd1;
                                    end

                                    if (tx_active && (tx_cur_bit != rx_in)) begin
                                        if (in_arb_region && tx_cur_bit == 1'b1 && rx_in == 1'b0) begin
                                            tx_active       <= 1'b0;
                                            can_tx_r        <= 1'b1;
                                            reg_int_stat[2] <= 1'b1;
                                            if (ctrl_one_shot) tx_pending <= 1'b0;
                                        end else begin
                                            trigger_err = 1'b1;
                                            err_code    = 3'd5;
                                        end
                                    end

                                    if (!trigger_err && fstate != F_CRC_STUFF) begin
                                        if (fstate != F_CRC) begin
                                            rx_crc_calc <= crc15_step(rx_crc_calc, rx_in);
                                        end
                                        case (fstate)
                                            F_ID_A:    rx_id_a <= {rx_id_a[9:0], rx_in};
                                            F_RTR_SRR: rx_rtr_cur <= rx_in;
                                            F_IDE:     rx_ide_cur <= rx_in;
                                            F_ID_B:    rx_id_b <= {rx_id_b[16:0], rx_in};
                                            F_EXT_RTR: rx_rtr_cur <= rx_in;
                                            F_CTRL: begin
                                                if ((!rx_ide_cur && field_cnt >= 7'd1) ||
                                                    ( rx_ide_cur && field_cnt >= 7'd2)) begin
                                                    rx_dlc_cur <= {rx_dlc_cur[2:0], rx_in};
                                                end
                                            end
                                            F_DATA: begin
                                                logic [2:0] byte_i, bit_in_b;
                                                byte_i   = field_cnt[5:3];
                                                bit_in_b = 3'd7 - field_cnt[2:0];
                                                rx_data_cur[byte_i*8 + bit_in_b] <= rx_in;
                                            end
                                            F_CRC: rx_crc_rx <= {rx_crc_rx[13:0], rx_in};
                                            default: ;
                                        endcase
                                    end
                                end
                            end else begin
                                rx_was_stuff_bit <= 1'b0;
                                case (fstate)
                                    F_CRC_DELIM: begin
                                        if (rx_in != 1'b1) begin
                                            trigger_err = 1'b1;
                                            err_code    = 3'd4;
                                        end else if (rx_crc_rx != rx_crc_calc) begin
                                            // Defer CRC Error Flag until after ACK_DELIM (so ACK_SLOT stays recessive!)
                                            rx_crc_ok       <= 1'b0;
                                            rx_crc_err_pend <= 1'b1;
                                        end else begin
                                            rx_crc_ok       <= 1'b1;
                                            rx_crc_err_pend <= 1'b0;
                                        end
                                    end
                                    F_ACK_SLOT: begin
                                        if (tx_active && !ctrl_loopback && rx_in != 1'b0) begin
                                            trigger_err = 1'b1;
                                            err_code    = 3'd3; // ACK Error
                                        end
                                    end
                                    F_ACK_DELIM: begin
                                        if (rx_in != 1'b1) begin
                                            trigger_err = 1'b1;
                                            err_code    = 3'd4;
                                        end else if (rx_crc_err_pend) begin
                                            // Emit CRC Error Flag right after ACK_DELIM!
                                            trigger_err     = 1'b1;
                                            err_code        = 3'd2;
                                            rx_crc_err_pend <= 1'b0;
                                        end
                                    end
                                    F_EOF: begin
                                        if (field_cnt < 7'd6 && rx_in != 1'b1) begin
                                            trigger_err = 1'b1;
                                            err_code    = 3'd4;
                                        end
                                    end
                                    default: ;
                                endcase
                            end

                            if (trigger_err) begin
                                reg_last_err    <= err_code;
                                reg_int_stat[3] <= 1'b1;
                                if (tx_active) begin
                                    tx_active <= 1'b0;
                                    if (ctrl_one_shot) tx_pending <= 1'b0;
                                    if (tec + 9'd8 >= 9'd256) begin
                                        tec             <= 9'd256;
                                        bus_off         <= 1'b1;
                                        bus_off_rec_cnt <= 8'd0;
                                        tx_pending      <= 1'b0;
                                        can_tx_r        <= 1'b1;
                                        reg_int_stat[4] <= 1'b1;
                                        fstate          <= F_IDLE;
                                    end else begin
                                        tec       <= tec + 9'd8;
                                        fstate    <= F_ERR_IFS;
                                        err_sub   <= 2'd1;
                                        field_cnt <= 7'd0;
                                        bit_cnt   <= 16'd0;
                                        can_tx_r  <= ((tec + 9'd8 < 9'd128 && rec < 9'd128) && !ctrl_listen_only) ? 1'b0 : 1'b1;
                                    end
                                end else begin
                                    if (rec + 9'd8 > 9'd255) rec <= 9'd255;
                                    else                     rec <= rec + 9'd8;
                                    fstate    <= F_ERR_IFS;
                                    err_sub   <= 2'd1;
                                    field_cnt <= 7'd0;
                                    bit_cnt   <= 16'd0;
                                    can_tx_r  <= ((tec < 9'd128 && (rec + 9'd8) < 9'd128) && !ctrl_listen_only) ? 1'b0 : 1'b1;
                                end
                            end
                        end

                        // B. End-of-Bit Transition & Next-Bit Drive
                        if (!trigger_err) begin
                            if (at_end) begin
                                fstate_t    nxt_fstate;
                                logic [6:0] nxt_fcnt;
                                bit_cnt    <= 16'd0;
                                nxt_fstate  = fstate;
                                nxt_fcnt    = field_cnt;

                                if (fstate == F_CRC_STUFF) begin
                                    // Trailing CRC stuff bit just finished -> move to CRC_DELIM
                                    nxt_fstate = F_CRC_DELIM;
                                    nxt_fcnt   = 7'd0;
                                end else if (in_stuffed_region && rx_was_stuff_bit) begin
                                    // Stay on current field & index after stripping a normal stuff bit
                                    nxt_fstate = fstate;
                                    nxt_fcnt   = field_cnt;
                                end else begin
                                    case (fstate)
                                        F_SOF: begin nxt_fstate = F_ID_A; nxt_fcnt = 7'd0; end
                                        F_ID_A: begin
                                            if (field_cnt == 7'd10) begin nxt_fstate = F_RTR_SRR; nxt_fcnt = 7'd0; end
                                            else                    nxt_fcnt = field_cnt + 7'd1;
                                        end
                                        F_RTR_SRR: begin nxt_fstate = F_IDE; nxt_fcnt = 7'd0; end
                                        F_IDE: begin
                                            if (rx_ide_cur) begin nxt_fstate = F_ID_B; nxt_fcnt = 7'd0; end
                                            else            begin nxt_fstate = F_CTRL; nxt_fcnt = 7'd0; end
                                        end
                                        F_ID_B: begin
                                            if (field_cnt == 7'd17) begin nxt_fstate = F_EXT_RTR; nxt_fcnt = 7'd0; end
                                            else                    nxt_fcnt = field_cnt + 7'd1;
                                        end
                                        F_EXT_RTR: begin nxt_fstate = F_CTRL; nxt_fcnt = 7'd0; end
                                        F_CTRL: begin
                                            if ((!rx_ide_cur && field_cnt == 7'd4) || (rx_ide_cur && field_cnt == 7'd5)) begin
                                                if (rx_data_bits == 7'd0) begin nxt_fstate = F_CRC;  nxt_fcnt = 7'd0; end
                                                else                      begin nxt_fstate = F_DATA; nxt_fcnt = 7'd0; end
                                            end else begin
                                                nxt_fcnt = field_cnt + 7'd1;
                                            end
                                        end
                                        F_DATA: begin
                                            if (field_cnt + 7'd1 == rx_data_bits) begin nxt_fstate = F_CRC; nxt_fcnt = 7'd0; end
                                            else                                  nxt_fcnt = field_cnt + 7'd1;
                                        end
                                        F_CRC: begin
                                            if (field_cnt == 7'd14) begin
                                                // If last 5 CRC bits were identical, consume trailing stuff bit first!
                                                if (rx_stuff_cnt == 3'd5) begin nxt_fstate = F_CRC_STUFF; nxt_fcnt = 7'd0; end
                                                else                      begin nxt_fstate = F_CRC_DELIM; nxt_fcnt = 7'd0; end
                                            end else begin
                                                nxt_fcnt = field_cnt + 7'd1;
                                            end
                                        end
                                        F_CRC_DELIM: begin nxt_fstate = F_ACK_SLOT;  nxt_fcnt = 7'd0; end
                                        F_ACK_SLOT:  begin nxt_fstate = F_ACK_DELIM; nxt_fcnt = 7'd0; end
                                        F_ACK_DELIM: begin nxt_fstate = F_EOF;       nxt_fcnt = 7'd0; end
                                        F_EOF: begin
                                            if (field_cnt == 7'd6) begin
                                                nxt_fstate = F_ERR_IFS;
                                                err_sub   <= 2'd0; // IFS (3 bits)
                                                nxt_fcnt   = 7'd0;
                                                if (tx_active) begin
                                                    tx_active       <= 1'b0;
                                                    tx_pending      <= 1'b0;
                                                    reg_int_stat[0] <= 1'b1;
                                                    if (tec > 9'd0) tec <= tec - 9'd1;
                                                end else begin
                                                    if (rec > 9'd127)    rec <= 9'd127;
                                                    else if (rec > 9'd0) rec <= rec - 9'd1;
                                                end
                                                if ((!tx_active || ctrl_loopback) &&
                                                    ((rx_full_id & reg_filter_mask) == (reg_filter_id & reg_filter_mask))) begin
                                                    rx_avail        <= 1'b1;
                                                    rx_id_buf       <= rx_full_id;
                                                    rx_rtr_buf      <= rx_rtr_cur;
                                                    rx_ide_buf      <= rx_ide_cur;
                                                    rx_dlc_buf      <= rx_dlc_cur;
                                                    rx_data0_buf    <= rx_data_cur[31:0];
                                                    rx_data1_buf    <= rx_data_cur[63:32];
                                                    reg_int_stat[1] <= 1'b1;
                                                end
                                            end else begin
                                                nxt_fcnt = field_cnt + 7'd1;
                                            end
                                        end
                                        default: begin nxt_fstate = F_IDLE; nxt_fcnt = 7'd0; end
                                    endcase
                                end

                                fstate           <= nxt_fstate;
                                field_cnt        <= nxt_fcnt;
                                rx_was_stuff_bit <= 1'b0;

                                // Drive next bit onto can_tx_r
                                if (nxt_fstate == F_ACK_SLOT) begin
                                    can_tx_r        <= (!tx_active && rx_crc_ok && !ctrl_listen_only) ? 1'b0 : 1'b1;
                                    tx_cur_bit      <= 1'b1;
                                    tx_cur_is_stuff <= 1'b0;
                                end else if (tx_active &&
                                             (nxt_fstate == F_ID_A || nxt_fstate == F_RTR_SRR || nxt_fstate == F_IDE ||
                                              nxt_fstate == F_ID_B || nxt_fstate == F_EXT_RTR || nxt_fstate == F_CTRL ||
                                              nxt_fstate == F_DATA || nxt_fstate == F_CRC || nxt_fstate == F_CRC_STUFF)) begin
                                    if (tx_stuff_cnt == 3'd5) begin
                                        logic sbit;
                                        sbit            = ~tx_last_bit;
                                        can_tx_r        <= sbit;
                                        tx_cur_bit      <= sbit;
                                        tx_cur_is_stuff <= 1'b1;
                                        tx_last_bit     <= sbit;
                                        tx_stuff_cnt    <= 3'd1;
                                    end else begin
                                        logic nbit;
                                        logic [14:0] nxt_crc;
                                        if (!tx_in_crc) begin
                                            logic [6:0] next_pos;
                                            next_pos = tx_pos + 7'd1;
                                            nxt_crc  = crc15_step(tx_crc_calc, tx_frame_bits[tx_pos]);
                                            tx_crc_calc <= nxt_crc;
                                            if (next_pos == tx_frame_len) begin
                                                tx_in_crc  <= 1'b1;
                                                tx_crc_idx <= 4'd14;
                                                nbit        = nxt_crc[14];
                                            end else begin
                                                tx_pos <= next_pos;
                                                nbit    = tx_frame_bits[next_pos];
                                            end
                                        end else begin
                                            logic [3:0] nci;
                                            nci        = tx_crc_idx - 4'd1;
                                            tx_crc_idx <= nci;
                                            nbit        = tx_crc_calc[nci];
                                        end
                                        can_tx_r        <= nbit;
                                        tx_cur_bit      <= nbit;
                                        tx_cur_is_stuff <= 1'b0;
                                        if (nbit == tx_last_bit) tx_stuff_cnt <= tx_stuff_cnt + 3'd1;
                                        else begin
                                            tx_last_bit  <= nbit;
                                            tx_stuff_cnt <= 3'd1;
                                        end
                                    end
                                end else begin
                                    can_tx_r        <= 1'b1;
                                    tx_cur_bit      <= 1'b1;
                                    tx_cur_is_stuff <= 1'b0;
                                end
                            end else begin
                                bit_cnt <= bit_cnt + 16'd1;
                            end
                        end
                    end
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB4 Read Mux
    // -------------------------------------------------------------------------
    always_comb begin
        prdata = 32'h0;
        case (paddr)
            8'h00: prdata = {28'd0, ctrl_one_shot, ctrl_listen_only, ctrl_loopback, ctrl_enable};
            8'h04: prdata = {16'd0, reg_bit_div};
            8'h08: prdata = {27'd0, err_state, bus_busy, rx_avail, tx_pending};
            8'h0C: prdata = {7'd0, rec, 7'd0, tec};
            8'h10: prdata = {27'd0, reg_int_en};
            8'h14: prdata = {24'd0, reg_last_err, reg_int_stat};
            8'h18: prdata = {3'd0, reg_filter_id};
            8'h1C: prdata = {3'd0, reg_filter_mask};
            8'h20: prdata = {1'b0, tx_ide, tx_rtr, tx_id};
            8'h24: prdata = {28'd0, tx_dlc};
            8'h28: prdata = tx_data0;
            8'h2C: prdata = tx_data1;
            8'h30: prdata = {1'b0, rx_ide_buf, rx_rtr_buf, rx_id_buf};
            8'h34: prdata = {28'd0, rx_dlc_buf};
            8'h38: prdata = rx_data0_buf;
            8'h3C: prdata = rx_data1_buf;
            default: prdata = 32'h0;
        endcase
    end

endmodule
