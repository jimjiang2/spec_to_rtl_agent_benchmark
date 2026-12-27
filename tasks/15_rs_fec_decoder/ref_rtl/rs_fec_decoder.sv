`timescale 1ns/1ps

module rs_fec_decoder (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       in_valid,
    output logic       in_ready,
    input  logic [7:0] in_data,
    input  logic       in_last,
    output logic       out_valid,
    input  logic       out_ready,
    output logic [7:0] out_data,
    output logic       out_last,
    output logic [3:0] out_err_cnt,
    output logic       out_uncorr
);

    // -------------------------------------------------------------------------
    // GF(2^8) Arithmetic (Primitive Polynomial x^8 + x^4 + x^3 + x^2 + 1 = 0x11D)
    // -------------------------------------------------------------------------
    function automatic logic [7:0] gf_mul(input logic [7:0] a, input logic [7:0] b);
        logic [7:0] p, aa, bb;
        p  = 8'h00;
        aa = a;
        bb = b;
        for (int i = 0; i < 8; i++) begin
            if (bb[0]) p = p ^ aa;
            aa = aa[7] ? ({aa[6:0], 1'b0} ^ 8'h1D) : {aa[6:0], 1'b0};
            bb = {1'b0, bb[7:1]};
        end
        gf_mul = p;
    endfunction

    // Exact GF(2^8) inverse: a^-1 = a^254 = a^(2+4+8+16+32+64+128), 0 -> 0
    function automatic logic [7:0] gf_inv(input logic [7:0] a);
        logic [7:0] sq, acc;
        sq  = gf_mul(a, a);
        acc = sq;
        for (int i = 0; i < 6; i++) begin
            sq  = gf_mul(sq, sq);
            acc = gf_mul(acc, sq);
        end
        gf_inv = acc;
    endfunction

    // Precomputed alpha^0 .. alpha^15 in GF(2^8) with poly 0x11D
    function automatic logic [7:0] alpha_pow(input int idx);
        case (idx)
            0:  alpha_pow = 8'h01;
            1:  alpha_pow = 8'h02;
            2:  alpha_pow = 8'h04;
            3:  alpha_pow = 8'h08;
            4:  alpha_pow = 8'h10;
            5:  alpha_pow = 8'h20;
            6:  alpha_pow = 8'h40;
            7:  alpha_pow = 8'h80;
            8:  alpha_pow = 8'h1D;
            9:  alpha_pow = 8'h3A;
            10: alpha_pow = 8'h74;
            11: alpha_pow = 8'hE8;
            12: alpha_pow = 8'hCD;
            13: alpha_pow = 8'h87;
            14: alpha_pow = 8'h13;
            15: alpha_pow = 8'h26;
            default: alpha_pow = 8'h01;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Decoder FSM & Buffers
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_RX       = 3'd0,
        ST_BM       = 3'd1,
        ST_OMEGA    = 3'd2,
        ST_CHIEN    = 3'd3,
        ST_FINALIZE = 3'd4,
        ST_TX       = 3'd5
    } state_t;

    state_t     state;
    logic       rst_seen;

    logic [7:0] rx_buf   [0:254];
    logic [7:0] corr_buf [0:254];
    logic [7:0] byte_idx;

    // 16 Syndromes S[0..15] evaluated at alpha^0 .. alpha^15
    logic [7:0] syn [0:15];

    // Berlekamp-Massey State (16 iterations)
    logic [7:0] bm_c [0:8];   // Error locator Lambda(z)
    logic [7:0] bm_b [0:8];   // Previous locator B(z)
    logic [4:0] bm_L;         // Current LFSR length
    logic [4:0] bm_m;         // Shift count since last L update
    logic [7:0] bm_bdisc;     // Previous discrepancy b
    logic [3:0] bm_step;      // Iteration 0..15

    // Error Evaluator Omega(z) (degree <= 7) & Chien Registers
    logic [7:0] lam_c [0:8];
    logic [7:0] omg_c [0:7];
    logic [7:0] re_syn [0:15];
    logic [4:0] roots_found;
    logic       chien_bad;

    // Output Status
    logic [3:0] final_err_cnt;
    logic       final_uncorr;

    wire _unused_in_last = in_last;

    assign in_ready    = rst_seen && (state == ST_RX);
    assign out_valid   = rst_seen && (state == ST_TX);
    assign out_data    = final_uncorr ? rx_buf[byte_idx] : corr_buf[byte_idx];
    assign out_last    = (byte_idx == 8'd254);
    assign out_err_cnt = final_err_cnt;
    assign out_uncorr  = final_uncorr;

    // Combinational check for all-zero syndromes
    logic syn_nonzero;
    always_comb begin
        syn_nonzero = 1'b0;
        for (int j = 0; j < 16; j++) begin
            if (syn[j] != 8'h00) syn_nonzero = 1'b1;
        end
    end

    logic resyn_nonzero;
    always_comb begin
        resyn_nonzero = 1'b0;
        for (int j = 0; j < 16; j++) begin
            if (re_syn[j] != 8'h00) resyn_nonzero = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Main Sequential FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen      <= 1'b0;
            state         <= ST_RX;
            byte_idx      <= 8'd0;
            bm_L          <= 5'd0;
            bm_m          <= 5'd1;
            bm_bdisc      <= 8'h01;
            bm_step       <= 4'd0;
            roots_found   <= 5'd0;
            chien_bad     <= 1'b0;
            final_err_cnt <= 4'd0;
            final_uncorr  <= 1'b0;
            for (int j = 0; j < 16; j++) begin
                syn[j]    <= 8'h00;
                re_syn[j] <= 8'h00;
            end
            for (int i = 0; i < 9; i++) begin
                bm_c[i]  <= 8'h00;
                bm_b[i]  <= 8'h00;
                lam_c[i] <= 8'h00;
            end
            for (int i = 0; i < 8; i++) begin
                omg_c[i] <= 8'h00;
            end
        end else begin
            rst_seen <= 1'b1;

            case (state)
                ST_RX: begin
                    if (in_valid && in_ready) begin
                        logic [7:0] next_syn [0:15];
                        logic       any_nz;
                        rx_buf[byte_idx]   <= in_data;
                        corr_buf[byte_idx] <= in_data;
                        any_nz = 1'b0;
                        for (int j = 0; j < 16; j++) begin
                            next_syn[j] = (byte_idx == 8'd0) ? in_data : (gf_mul(syn[j], alpha_pow(j)) ^ in_data);
                            syn[j]     <= next_syn[j];
                            if (next_syn[j] != 8'h00) any_nz = 1'b1;
                        end

                        if (byte_idx == 8'd254) begin
                            byte_idx <= 8'd0;
                            if (!any_nz) begin
                                // Zero-error codeword fast path!
                                final_err_cnt <= 4'd0;
                                final_uncorr  <= 1'b0;
                                state         <= ST_TX;
                            end else begin
                                // Initialize Berlekamp-Massey
                                for (int i = 0; i < 9; i++) begin
                                    bm_c[i] <= (i == 0) ? 8'h01 : 8'h00;
                                    bm_b[i] <= (i == 0) ? 8'h01 : 8'h00;
                                end
                                bm_L     <= 5'd0;
                                bm_m     <= 5'd1;
                                bm_bdisc <= 8'h01;
                                bm_step  <= 4'd0;
                                state    <= ST_BM;
                            end
                        end else begin
                            byte_idx <= byte_idx + 8'd1;
                        end
                    end
                end

                ST_BM: begin
                    logic [7:0] d, coef;
                    logic [7:0] c_new [0:8];
                    // Compute discrepancy d = S[n] ^ sum_{i=1..L} C[i]*S[n-i]
                    d = syn[bm_step];
                    for (int i = 1; i <= 8; i++) begin
                        if ((i <= int'(bm_L)) && (i <= int'(bm_step))) begin
                            d = d ^ gf_mul(bm_c[i], syn[int'(bm_step) - i]);
                        end
                    end

                    if (d == 8'h00) begin
                        bm_m <= bm_m + 5'd1;
                    end else begin
                        coef = gf_mul(d, gf_inv(bm_bdisc));
                        for (int i = 0; i <= 8; i++) begin
                            if (i >= int'(bm_m) && ((i - int'(bm_m)) <= 8)) begin
                                c_new[i] = bm_c[i] ^ gf_mul(coef, bm_b[i - int'(bm_m)]);
                            end else begin
                                c_new[i] = bm_c[i];
                            end
                            bm_c[i] <= c_new[i];
                        end
                        if ({bm_L, 1'b0} <= {2'b0, bm_step}) begin
                            bm_L     <= {1'b0, bm_step} + 5'd1 - bm_L;
                            for (int i = 0; i <= 8; i++) bm_b[i] <= bm_c[i];
                            bm_bdisc <= d;
                            bm_m     <= 5'd1;
                        end else begin
                            bm_m <= bm_m + 5'd1;
                        end
                    end

                    if (bm_step == 4'd15) begin
                        state <= ST_OMEGA;
                    end else begin
                        bm_step <= bm_step + 4'd1;
                    end
                end

                ST_OMEGA: begin
                    if ((bm_L > 5'd8) || (bm_L == 5'd0)) begin
                        final_err_cnt <= 4'd0;
                        final_uncorr  <= 1'b1;
                        byte_idx      <= 8'd0;
                        state         <= ST_TX;
                    end else begin
                        // Compute Omega(z) = S(z)*Lambda(z) mod z^8 and init Chien at z = alpha^1 (for byte 0 = r_254)
                        logic [7:0] omg [0:7];
                        for (int k = 0; k < 8; k++) begin
                            omg[k] = 8'h00;
                            for (int j = 0; j <= k; j++) begin
                                omg[k] = omg[k] ^ gf_mul(bm_c[j], syn[k - j]);
                            end
                            omg_c[k] <= gf_mul(omg[k], alpha_pow(k));
                        end
                        for (int i = 0; i <= 8; i++) begin
                            lam_c[i] <= gf_mul(bm_c[i], alpha_pow(i));
                        end
                        for (int j = 0; j < 16; j++) begin
                            re_syn[j] <= 8'h00;
                        end
                        roots_found <= 5'd0;
                        chien_bad   <= 1'b0;
                        byte_idx    <= 8'd0;
                        state       <= ST_CHIEN;
                    end
                end

                ST_CHIEN: begin
                    logic [7:0] lam_even, lam_odd, lam_sum, omg_sum, err_mag, cbyte;
                    lam_even = lam_c[0] ^ lam_c[2] ^ lam_c[4] ^ lam_c[6] ^ lam_c[8];
                    lam_odd  = lam_c[1] ^ lam_c[3] ^ lam_c[5] ^ lam_c[7];
                    lam_sum  = lam_even ^ lam_odd;
                    omg_sum  = omg_c[0] ^ omg_c[1] ^ omg_c[2] ^ omg_c[3] ^
                               omg_c[4] ^ omg_c[5] ^ omg_c[6] ^ omg_c[7];

                    if (lam_sum == 8'h00) begin
                        roots_found <= roots_found + 5'd1;
                        if (lam_odd == 8'h00) begin
                            chien_bad <= 1'b1;
                            err_mag    = 8'h00;
                        end else begin
                            err_mag = gf_mul(omg_sum, gf_inv(lam_odd));
                            if (err_mag == 8'h00) chien_bad <= 1'b1;
                        end
                        cbyte = rx_buf[byte_idx] ^ err_mag;
                    end else begin
                        cbyte = rx_buf[byte_idx];
                    end

                    corr_buf[byte_idx] <= cbyte;

                    // Update post-correction re-syndrome in parallel (zero extra latency!)
                    for (int j = 0; j < 16; j++) begin
                        re_syn[j] <= (byte_idx == 8'd0) ? cbyte : (gf_mul(re_syn[j], alpha_pow(j)) ^ cbyte);
                    end

                    // Step Chien & Forney evaluators to next z = z * alpha
                    for (int i = 0; i <= 8; i++) lam_c[i] <= gf_mul(lam_c[i], alpha_pow(i));
                    for (int k = 0; k < 8; k++)  omg_c[k] <= gf_mul(omg_c[k], alpha_pow(k));

                    if (byte_idx == 8'd254) begin
                        byte_idx <= 8'd0;
                        state    <= ST_FINALIZE;
                    end else begin
                        byte_idx <= byte_idx + 8'd1;
                    end
                end

                ST_FINALIZE: begin
                    if (chien_bad || (roots_found != bm_L) || resyn_nonzero) begin
                        final_err_cnt <= 4'd0;
                        final_uncorr  <= 1'b1;
                    end else begin
                        final_err_cnt <= bm_L[3:0];
                        final_uncorr  <= 1'b0;
                    end
                    byte_idx <= 8'd0;
                    state    <= ST_TX;
                end

                ST_TX: begin
                    if (out_valid && out_ready) begin
                        if (byte_idx == 8'd254) begin
                            byte_idx <= 8'd0;
                            for (int j = 0; j < 16; j++) syn[j] <= 8'h00;
                            state <= ST_RX;
                        end else begin
                            byte_idx <= byte_idx + 8'd1;
                        end
                    end
                end

                default: state <= ST_RX;
            endcase
        end
    end

endmodule
