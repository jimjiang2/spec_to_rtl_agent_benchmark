`timescale 1ns/1ps

module i2c_slave_sync #(
    parameter logic [6:0] SLAVE_ADDR = 7'h50
) (
    input  logic clk,
    input  logic rst_n,
    input  logic scl_i,
    input  logic sda_i,
    output logic sda_oen
);

    // -------------------------------------------------------------------------
    // 2-FF Input Synchronizers + 1-FF Edge Detectors (36MHz clk, <=3MHz SCL)
    // Latency: 2-3 clk cycles (~70ns), leaving ~95ns setup margin at 3MHz SCL!
    // -------------------------------------------------------------------------
    logic scl_s1, scl_s2, scl_s3;
    logic sda_s1, sda_s2, sda_s3;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_s1 <= 1'b1;
            scl_s2 <= 1'b1;
            scl_s3 <= 1'b1;
            sda_s1 <= 1'b1;
            sda_s2 <= 1'b1;
            sda_s3 <= 1'b1;
        end else begin
            scl_s1 <= scl_i;
            scl_s2 <= scl_s1;
            scl_s3 <= scl_s2;
            sda_s1 <= sda_i;
            sda_s2 <= sda_s1;
            sda_s3 <= sda_s2;
        end
    end

    wire scl_rise   =  scl_s2 && !scl_s3;
    wire scl_fall   = !scl_s2 &&  scl_s3;
    wire sda_rise   =  sda_s2 && !sda_s3;
    wire sda_fall   = !sda_s2 &&  sda_s3;

    // START / Repeated START: SDA falls while synchronized SCL is stably HIGH
    // STOP:                   SDA rises while synchronized SCL is stably HIGH
    wire start_cond = scl_s2 && scl_s3 && sda_fall;
    wire stop_cond  = scl_s2 && scl_s3 && sda_rise;

    // -------------------------------------------------------------------------
    // Synchronous I2C Slave FSM & 256 x 8-bit Register Bank
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE          = 4'd0,
        ST_ADDR          = 4'd1,
        ST_ADDR_ACK_PREP = 4'd2,
        ST_ADDR_ACK      = 4'd3,
        ST_REG_ADDR      = 4'd4,
        ST_REG_ACK_PREP  = 4'd5,
        ST_REG_ACK       = 4'd6,
        ST_WR_DATA       = 4'd7,
        ST_WR_ACK_PREP   = 4'd8,
        ST_WR_ACK        = 4'd9,
        ST_RD_DATA       = 4'd10,
        ST_RD_ACK        = 4'd11
    } state_t;

    state_t      state;
    logic [2:0]  bit_cnt;
    logic [7:0]  rx_shift;
    logic [7:0]  reg_ptr;
    logic [7:0]  rd_byte;
    logic        is_read_txn;
    logic        master_acked;
    logic        sda_oen_r;

    logic [7:0]  reg_mem [0:255];

    assign sda_oen = sda_oen_r;

    wire [7:0] next_rx = {rx_shift[6:0], sda_s2};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            bit_cnt      <= 3'd0;
            rx_shift     <= 8'd0;
            reg_ptr      <= 8'd0;
            rd_byte      <= 8'd0;
            is_read_txn  <= 1'b0;
            master_acked <= 1'b0;
            sda_oen_r    <= 1'b1;
            for (int i = 0; i < 256; i++) begin
                reg_mem[i] <= 8'h00;
            end
        end else if (start_cond) begin
            // START or Repeated START immediately restarts address reception
            state        <= ST_ADDR;
            bit_cnt      <= 3'd0;
            rx_shift     <= 8'd0;
            is_read_txn  <= 1'b0;
            master_acked <= 1'b0;
            sda_oen_r    <= 1'b1;
        end else if (stop_cond) begin
            state        <= ST_IDLE;
            bit_cnt      <= 3'd0;
            sda_oen_r    <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    sda_oen_r <= 1'b1;
                end

                ST_ADDR: begin
                    sda_oen_r <= 1'b1;
                    if (scl_rise) begin
                        rx_shift <= next_rx;
                        if (bit_cnt == 3'd7) begin
                            bit_cnt <= 3'd0;
                            if (next_rx[7:1] == SLAVE_ADDR) begin
                                is_read_txn <= next_rx[0];
                                state       <= ST_ADDR_ACK_PREP;
                            end else begin
                                state       <= ST_IDLE;
                            end
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end
                end

                ST_ADDR_ACK_PREP: begin
                    if (scl_fall) begin
                        sda_oen_r <= 1'b0; // Drive ACK low for 9th clock
                        state     <= ST_ADDR_ACK;
                    end
                end

                ST_ADDR_ACK: begin
                    if (scl_fall) begin
                        bit_cnt <= 3'd0;
                        if (is_read_txn) begin
                            rd_byte   <= reg_mem[reg_ptr];
                            sda_oen_r <= reg_mem[reg_ptr][7]; // Drive first read MSB
                            state     <= ST_RD_DATA;
                        end else begin
                            sda_oen_r <= 1'b1;
                            state     <= ST_REG_ADDR;
                        end
                    end
                end

                ST_REG_ADDR: begin
                    sda_oen_r <= 1'b1;
                    if (scl_rise) begin
                        rx_shift <= next_rx;
                        if (bit_cnt == 3'd7) begin
                            reg_ptr <= next_rx;
                            bit_cnt <= 3'd0;
                            state   <= ST_REG_ACK_PREP;
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end
                end

                ST_REG_ACK_PREP: begin
                    if (scl_fall) begin
                        sda_oen_r <= 1'b0; // ACK reg_addr
                        state     <= ST_REG_ACK;
                    end
                end

                ST_REG_ACK: begin
                    if (scl_fall) begin
                        sda_oen_r <= 1'b1;
                        bit_cnt   <= 3'd0;
                        state     <= ST_WR_DATA;
                    end
                end

                ST_WR_DATA: begin
                    sda_oen_r <= 1'b1;
                    if (scl_rise) begin
                        rx_shift <= next_rx;
                        if (bit_cnt == 3'd7) begin
                            reg_mem[reg_ptr] <= next_rx;
                            reg_ptr          <= reg_ptr + 8'd1;
                            bit_cnt          <= 3'd0;
                            state            <= ST_WR_ACK_PREP;
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end
                end

                ST_WR_ACK_PREP: begin
                    if (scl_fall) begin
                        sda_oen_r <= 1'b0; // ACK write data byte
                        state     <= ST_WR_ACK;
                    end
                end

                ST_WR_ACK: begin
                    if (scl_fall) begin
                        sda_oen_r <= 1'b1;
                        bit_cnt   <= 3'd0;
                        state     <= ST_WR_DATA;
                    end
                end

                ST_RD_DATA: begin
                    if (scl_rise) begin
                        if (bit_cnt == 3'd7) begin
                            reg_ptr <= reg_ptr + 8'd1;
                        end
                    end else if (scl_fall) begin
                        if (bit_cnt == 3'd7) begin
                            sda_oen_r    <= 1'b1; // Release SDA for master ACK/NACK
                            bit_cnt      <= 3'd0;
                            master_acked <= 1'b0;
                            state        <= ST_RD_ACK;
                        end else begin
                            bit_cnt   <= bit_cnt + 3'd1;
                            sda_oen_r <= rd_byte[3'd6 - bit_cnt];
                        end
                    end
                end

                ST_RD_ACK: begin
                    sda_oen_r <= 1'b1;
                    if (scl_rise) begin
                        master_acked <= (sda_s2 == 1'b0);
                    end else if (scl_fall) begin
                        if (master_acked) begin
                            rd_byte   <= reg_mem[reg_ptr];
                            sda_oen_r <= reg_mem[reg_ptr][7];
                            bit_cnt   <= 3'd0;
                            state     <= ST_RD_DATA;
                        end else begin
                            sda_oen_r <= 1'b1;
                            state     <= ST_IDLE;
                        end
                    end
                end

                default: begin
                    state     <= ST_IDLE;
                    sda_oen_r <= 1'b1;
                end
            endcase
        end
    end

endmodule
