`timescale 1ns/1ps

module i2c_slave_scl #(
    parameter logic [6:0] SLAVE_ADDR = 7'h50
) (
    input  logic rst_n,
    input  logic scl,
    input  logic sda_i,
    output logic sda_oen
);

    // -------------------------------------------------------------------------
    // Async START / Repeated START and STOP Detectors (pure SCL/SDA, no sys clk)
    // -------------------------------------------------------------------------
    logic start_det;
    logic start_clr;
    logic stop_det;

    wire start_rst_n = rst_n && !start_clr;
    always_ff @(negedge sda_i or negedge start_rst_n) begin
        if (!start_rst_n) start_det <= 1'b0;
        else              start_det <= scl;
    end

    wire stop_rst_n = rst_n && !start_det;
    always_ff @(posedge sda_i or negedge stop_rst_n) begin
        if (!stop_rst_n) stop_det <= 1'b0;
        else             stop_det <= scl;
    end

    // Clear start_clr asynchronously on STOP so rapid START->STOP->START works
    wire clr_rst_n = rst_n && !stop_det;

    // -------------------------------------------------------------------------
    // Internal 256 x 8-bit Register Bank & FSM State
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_ADDR     = 3'd1,
        ST_ADDR_ACK = 3'd2,
        ST_REG_ADDR = 3'd3,
        ST_REG_ACK  = 3'd4,
        ST_WR_DATA  = 3'd5,
        ST_WR_ACK   = 3'd6,
        ST_RD_DATA  = 3'd7
    } state_t;

    // Separate flag for ST_RD_ACK to keep 3-bit enum clean
    logic        in_rd_ack;
    state_t      state;
    logic [2:0]  bit_cnt;
    logic [7:0]  rx_shift;
    logic [7:0]  reg_ptr;
    logic [7:0]  rd_byte;
    logic        is_read_txn;
    logic        sda_oen_r;

    logic [7:0]  reg_mem [0:255];

    assign sda_oen = (stop_det || start_det) ? 1'b1 : sda_oen_r;

    wire [7:0] next_rx = {rx_shift[6:0], sda_i};

    // -------------------------------------------------------------------------
    // start_clr handshake (re-arms start_det right after bit 0 posedge scl)
    // -------------------------------------------------------------------------
    always_ff @(posedge scl or negedge clr_rst_n) begin
        if (!clr_rst_n) begin
            start_clr <= 1'b0;
        end else if (start_det) begin
            start_clr <= 1'b1;
        end else begin
            start_clr <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // Main Sampling & Register Update Logic (posedge scl)
    // -------------------------------------------------------------------------
    always_ff @(posedge scl or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            in_rd_ack   <= 1'b0;
            bit_cnt     <= 3'd0;
            rx_shift    <= 8'd0;
            reg_ptr     <= 8'd0;
            rd_byte     <= 8'd0;
            is_read_txn <= 1'b0;
            for (int i = 0; i < 256; i++) begin
                reg_mem[i] <= 8'h00;
            end
        end else if (start_det) begin
            // First posedge scl after START / Repeated START: capture address MSB
            rx_shift    <= {7'd0, sda_i};
            bit_cnt     <= 3'd1;
            state       <= ST_ADDR;
            in_rd_ack   <= 1'b0;
            is_read_txn <= 1'b0;
        end else if (stop_det) begin
            state     <= ST_IDLE;
            in_rd_ack <= 1'b0;
            bit_cnt   <= 3'd0;
        end else if (in_rd_ack) begin
            // 9th clock after read byte: sample master's ACK (0) or NACK (1)
            in_rd_ack <= 1'b0;
            if (sda_i == 1'b0) begin
                // Master ACKed -> prepare next auto-incremented read byte
                rd_byte <= reg_mem[reg_ptr];
                bit_cnt <= 3'd0;
                state   <= ST_RD_DATA;
            end else begin
                // Master NACKed -> finish read
                state   <= ST_IDLE;
                bit_cnt <= 3'd0;
            end
        end else begin
            case (state)
                ST_IDLE: begin
                    bit_cnt <= 3'd0;
                end

                ST_ADDR: begin
                    rx_shift <= next_rx;
                    if (bit_cnt == 3'd7) begin
                        bit_cnt <= 3'd0;
                        if (next_rx[7:1] == SLAVE_ADDR) begin
                            is_read_txn <= next_rx[0];
                            state       <= ST_ADDR_ACK;
                        end else begin
                            state       <= ST_IDLE;
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 3'd1;
                    end
                end

                ST_ADDR_ACK: begin
                    // Master just sampled our address ACK on this posedge scl
                    bit_cnt <= 3'd0;
                    if (is_read_txn) begin
                        rd_byte <= reg_mem[reg_ptr];
                        state   <= ST_RD_DATA;
                    end else begin
                        state   <= ST_REG_ADDR;
                    end
                end

                ST_REG_ADDR: begin
                    rx_shift <= next_rx;
                    if (bit_cnt == 3'd7) begin
                        reg_ptr <= next_rx;
                        bit_cnt <= 3'd0;
                        state   <= ST_REG_ACK;
                    end else begin
                        bit_cnt <= bit_cnt + 3'd1;
                    end
                end

                ST_REG_ACK: begin
                    bit_cnt <= 3'd0;
                    state   <= ST_WR_DATA;
                end

                ST_WR_DATA: begin
                    rx_shift <= next_rx;
                    if (bit_cnt == 3'd7) begin
                        reg_mem[reg_ptr] <= next_rx;
                        reg_ptr          <= reg_ptr + 8'd1;
                        bit_cnt          <= 3'd0;
                        state            <= ST_WR_ACK;
                    end else begin
                        bit_cnt <= bit_cnt + 3'd1;
                    end
                end

                ST_WR_ACK: begin
                    bit_cnt <= 3'd0;
                    state   <= ST_WR_DATA;
                end

                ST_RD_DATA: begin
                    // Master just sampled rd_byte[7 - bit_cnt] on this posedge scl
                    if (bit_cnt == 3'd7) begin
                        reg_ptr   <= reg_ptr + 8'd1;
                        bit_cnt   <= 3'd0;
                        in_rd_ack <= 1'b1;
                    end else begin
                        bit_cnt <= bit_cnt + 3'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // SDA Open-Drain Output Driver (negedge scl, async release on rst_n/STOP)
    // -------------------------------------------------------------------------
    wire sda_drv_rst_n = rst_n && !stop_det;

    always_ff @(negedge scl or negedge sda_drv_rst_n) begin
        if (!sda_drv_rst_n) begin
            sda_oen_r <= 1'b1;
        end else if (start_det) begin
            sda_oen_r <= 1'b1;
        end else if (in_rd_ack) begin
            // Release SDA so master can drive ACK/NACK
            sda_oen_r <= 1'b1;
        end else begin
            case (state)
                ST_ADDR_ACK, ST_REG_ACK, ST_WR_ACK: begin
                    // Drive ACK (pull SDA low)
                    sda_oen_r <= 1'b0;
                end
                ST_RD_DATA: begin
                    // Drive current read data bit (0=pull low, 1=release)
                    sda_oen_r <= rd_byte[3'd7 - bit_cnt];
                end
                default: begin
                    sda_oen_r <= 1'b1;
                end
            endcase
        end
    end

endmodule
