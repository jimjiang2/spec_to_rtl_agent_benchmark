`timescale 1ns/1ps

module fp32_fma_unit (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [31:0] in_a,
    input  logic [31:0] in_b,
    input  logic [31:0] in_c,
    input  logic [2:0]  in_rm,
    input  logic [7:0]  in_tag,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [31:0] out_res,
    output logic [4:0]  out_fflags,
    output logic [7:0]  out_tag
);

    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;

    localparam logic [31:0] QNAN = 32'h7FC0_0000;

    // -------------------------------------------------------------------------
    // Helper Functions
    // -------------------------------------------------------------------------
    function automatic logic [4:0] clz24(input logic [23:0] x);
        logic [4:0] c;
        logic       f;
        c = 5'd24;
        f = 1'b0;
        for (int i = 23; i >= 0; i--) begin
            if (!f && x[i]) begin
                c = 5'(23 - i);
                f = 1'b1;
            end
        end
        clz24 = c;
    endfunction

    function automatic logic [6:0] clz108(input logic [107:0] x);
        logic [6:0] c;
        logic       f;
        c = 7'd108;
        f = 1'b0;
        for (int i = 107; i >= 0; i--) begin
            if (!f && x[i]) begin
                c = 7'(107 - i);
                f = 1'b1;
            end
        end
        clz108 = c;
    endfunction

    // -------------------------------------------------------------------------
    // 3-Stage Pipelined Architecture with Global Backpressure Stall
    // Stage 1: Unpack, Special-Value Classify, Normalize A/B/C, 24x24 Multiply
    // Stage 2: Exact 108-bit Alignment, Sticky Collapse, Signed Add/Sub
    // Stage 3: CLZ Normalize, Subnormal Shift, 5-Mode Round, Flags & Pack
    // -------------------------------------------------------------------------
    logic rst_seen;

    // Stage 1 Registers
    logic               s1_valid;
    logic [7:0]         s1_tag;
    logic [2:0]         s1_rm;
    logic               s1_special;
    logic [31:0]        s1_spec_res;
    logic [4:0]         s1_spec_fflags;
    logic               s1_sign_p;
    logic               s1_sign_c;
    logic               s1_c_zero;
    logic signed [10:0] s1_ep;
    logic [47:0]        s1_p48;
    logic signed [10:0] s1_ec;
    logic [47:0]        s1_c48;

    // Stage 2 Registers
    logic               s2_valid;
    logic [7:0]         s2_tag;
    logic [2:0]         s2_rm;
    logic               s2_special;
    logic [31:0]        s2_spec_res;
    logic [4:0]         s2_spec_fflags;
    logic               s2_res_sign;
    logic signed [10:0] s2_ebig;
    logic [107:0]       s2_mag_w;
    logic               s2_mag_sticky;

    // Stage 3 Output Registers
    logic               s3_valid;
    logic [7:0]         s3_tag;
    logic [31:0]        s3_res;
    logic [4:0]         s3_fflags;

    wire pipe_en = !s3_valid || out_ready;
    assign in_ready   = rst_seen && pipe_en;
    assign out_valid  = s3_valid;
    assign out_res    = s3_res;
    assign out_fflags = s3_fflags;
    assign out_tag    = s3_tag;

    // -------------------------------------------------------------------------
    // Stage 1 Combinational: Unpack, Special Classify, Normalize & Multiply
    // -------------------------------------------------------------------------
    logic               c1_special;
    logic [31:0]        c1_spec_res;
    logic [4:0]         c1_spec_fflags;
    logic               c1_sign_p, c1_sign_c, c1_c_zero;
    logic signed [10:0] c1_ep, c1_ec;
    logic [47:0]        c1_p48, c1_c48;

    always_comb begin
        logic        sa, sb, sc;
        logic [7:0]  ea_raw, eb_raw, ec_raw;
        logic [22:0] fa, fb, fc;
        logic        a_zero, b_zero, c_zero;
        logic        a_inf, b_inf, c_inf;
        logic        a_nan, b_nan, c_nan;
        logic        a_snan, b_snan, c_snan;
        logic        p_zero, p_inf, zero_x_inf;
        logic [23:0] sig_a, sig_b, sig_c;
        logic [4:0]  lza, lzb, lzc;
        logic [23:0] na, nb, nc;
        logic signed [10:0] ea, eb, ec;
        logic [47:0] prod;

        sa     = in_a[31]; ea_raw = in_a[30:23]; fa = in_a[22:0];
        sb     = in_b[31]; eb_raw = in_b[30:23]; fb = in_b[22:0];
        sc     = in_c[31]; ec_raw = in_c[30:23]; fc = in_c[22:0];

        a_zero = (ea_raw == 8'h00) && (fa == 23'h0);
        b_zero = (eb_raw == 8'h00) && (fb == 23'h0);
        c_zero = (ec_raw == 8'h00) && (fc == 23'h0);

        a_inf  = (ea_raw == 8'hFF) && (fa == 23'h0);
        b_inf  = (eb_raw == 8'hFF) && (fb == 23'h0);
        c_inf  = (ec_raw == 8'hFF) && (fc == 23'h0);

        a_nan  = (ea_raw == 8'hFF) && (fa != 23'h0);
        b_nan  = (eb_raw == 8'hFF) && (fb != 23'h0);
        c_nan  = (ec_raw == 8'hFF) && (fc != 23'h0);

        a_snan = a_nan && !fa[22];
        b_snan = b_nan && !fb[22];
        c_snan = c_nan && !fc[22];

        c1_sign_p  = sa ^ sb;
        c1_sign_c  = sc;
        c1_c_zero  = c_zero;
        zero_x_inf = (a_zero && b_inf) || (a_inf && b_zero);
        p_zero     = (a_zero || b_zero) && !a_inf && !b_inf && !a_nan && !b_nan;
        p_inf      = (a_inf || b_inf) && !a_zero && !b_zero && !a_nan && !b_nan;

        c1_special     = 1'b0;
        c1_spec_res    = 32'h0;
        c1_spec_fflags = 5'b0;

        if (a_snan || b_snan || c_snan || zero_x_inf) begin
            c1_special     = 1'b1;
            c1_spec_res    = QNAN;
            c1_spec_fflags = 5'b10000; // NV
        end else if (a_nan || b_nan || c_nan) begin
            c1_special     = 1'b1;
            c1_spec_res    = QNAN;
            c1_spec_fflags = 5'b00000;
        end else if (p_inf && c_inf && (c1_sign_p != c1_sign_c)) begin
            c1_special     = 1'b1;
            c1_spec_res    = QNAN;
            c1_spec_fflags = 5'b10000; // NV: Inf - Inf
        end else if (p_inf) begin
            c1_special     = 1'b1;
            c1_spec_res    = {c1_sign_p, 8'hFF, 23'h0};
            c1_spec_fflags = 5'b00000;
        end else if (c_inf) begin
            c1_special     = 1'b1;
            c1_spec_res    = {c1_sign_c, 8'hFF, 23'h0};
            c1_spec_fflags = 5'b00000;
        end else if (p_zero && c_zero) begin
            logic zsign;
            zsign = (c1_sign_p == c1_sign_c) ? c1_sign_p : (in_rm == RM_RDN);
            c1_special     = 1'b1;
            c1_spec_res    = {zsign, 31'h0};
            c1_spec_fflags = 5'b00000;
        end else if (p_zero) begin
            c1_special     = 1'b1;
            c1_spec_res    = in_c;
            c1_spec_fflags = 5'b00000;
        end

        // Normalize A, B, C (handles both normal and subnormal operands cleanly)
        sig_a = (ea_raw == 8'h00) ? {1'b0, fa} : {1'b1, fa};
        sig_b = (eb_raw == 8'h00) ? {1'b0, fb} : {1'b1, fb};
        sig_c = (ec_raw == 8'h00) ? {1'b0, fc} : {1'b1, fc};

        lza = clz24(sig_a);
        lzb = clz24(sig_b);
        lzc = clz24(sig_c);

        na = sig_a << lza;
        nb = sig_b << lzb;
        nc = sig_c << lzc;

        ea = ((ea_raw == 8'h00) ? -11'sd126 : (11'(signed'({3'b0, ea_raw})) - 11'sd127)) - 11'(signed'({6'b0, lza}));
        eb = ((eb_raw == 8'h00) ? -11'sd126 : (11'(signed'({3'b0, eb_raw})) - 11'sd127)) - 11'(signed'({6'b0, lzb}));
        ec = ((ec_raw == 8'h00) ? -11'sd126 : (11'(signed'({3'b0, ec_raw})) - 11'sd127)) - 11'(signed'({6'b0, lzc}));

        prod = na * nb; // 48-bit exact product; MSB is at bit 47 or 46
        if (prod[47]) begin
            c1_p48 = prod;
            c1_ep  = ea + eb + 11'sd1;
        end else begin
            c1_p48 = {prod[46:0], 1'b0};
            c1_ep  = ea + eb;
        end
        c1_c48 = {nc, 24'b0};
        c1_ec  = ec;
    end

    // -------------------------------------------------------------------------
    // Stage 2 Combinational: 108-bit Exact Alignment, Sticky & Signed Add/Sub
    // -------------------------------------------------------------------------
    logic               c2_res_sign;
    logic signed [10:0] c2_ebig;
    logic [107:0]       c2_mag_w;
    logic               c2_mag_sticky;

    always_comb begin
        logic               p_ge_c;
        logic               eff_sub;
        logic [47:0]        big_48, sml_48;
        logic signed [10:0] e_big, e_sml, diff;
        logic [107:0]       big_w, sml_raw, sml_w;
        logic               sml_sticky;
        logic [6:0]         sh;

        if (s1_c_zero) begin
            c2_res_sign   = s1_sign_p;
            c2_ebig       = s1_ep;
            c2_mag_w      = {2'b00, s1_p48, 58'b0};
            c2_mag_sticky = 1'b0;
        end else begin
            p_ge_c  = (s1_ep > s1_ec) || ((s1_ep == s1_ec) && (s1_p48 >= s1_c48));
            eff_sub = s1_sign_p ^ s1_sign_c;

            if (p_ge_c) begin
                c2_res_sign = s1_sign_p;
                e_big       = s1_ep;
                big_48      = s1_p48;
                e_sml       = s1_ec;
                sml_48      = s1_c48;
            end else begin
                c2_res_sign = s1_sign_c;
                e_big       = s1_ec;
                big_48      = s1_c48;
                e_sml       = s1_ep;
                sml_48      = s1_p48;
            end

            c2_ebig = e_big;
            diff    = e_big - e_sml; // >= 0
            big_w   = {2'b00, big_48, 58'b0};
            sml_raw = {2'b00, sml_48, 58'b0};

            if (diff >= 11'sd107) begin
                sml_w      = 108'd0;
                sml_sticky = |sml_48;
            end else begin
                logic [107:0] lost_mask;
                sh         = diff[6:0];
                sml_w      = sml_raw >> sh;
                lost_mask  = (sh == 7'd0) ? 108'd0 : ((108'd1 << sh) - 108'd1);
                sml_sticky = |(sml_raw & lost_mask);
            end

            if (!eff_sub) begin
                c2_mag_w      = big_w + sml_w;
                c2_mag_sticky = sml_sticky;
            end else begin
                if (sml_sticky) begin
                    c2_mag_w      = big_w - sml_w - 108'd1;
                    c2_mag_sticky = 1'b1;
                end else begin
                    c2_mag_w      = big_w - sml_w;
                    c2_mag_sticky = 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3 Combinational: Normalize, Subnormal Shift, 5-Mode Round & Pack
    // -------------------------------------------------------------------------
    logic [31:0] c3_res;
    logic [4:0]  c3_fflags;

    always_comb begin
        if (s2_special) begin
            c3_res    = s2_spec_res;
            c3_fflags = s2_spec_fflags;
        end else if ((s2_mag_w == 108'd0) && !s2_mag_sticky) begin
            // Exact cancellation to zero
            c3_res    = {(s2_rm == RM_RDN), 31'h0};
            c3_fflags = 5'b00000;
        end else begin
            logic [6:0]         lz;
            logic [107:0]       norm_w, aligned_w;
            logic signed [10:0] e_norm, exp_pre, exp_post;
            logic               sub_sticky;
            logic [23:0]        mant_24;
            logic               g_bit, r_bit, s_bit, inexact, inc;
            logic [24:0]        mant_rnd;
            logic [22:0]        frac_post;

            lz     = clz108(s2_mag_w);
            norm_w = s2_mag_w << lz; // MSB is now at bit 107!
            // In s2_mag_w, bit 105 had weight 2^s2_ebig, so bit 107 has weight 2^(s2_ebig + 2 - lz)
            e_norm = s2_ebig + 11'sd2 - 11'(signed'({4'b0, lz}));

            sub_sticky = 1'b0;
            if (e_norm < -11'sd126) begin
                logic signed [10:0] sub_sh_s;
                sub_sh_s = -11'sd126 - e_norm;
                if (sub_sh_s >= 11'sd107) begin
                    aligned_w  = 108'd0;
                    sub_sticky = |norm_w;
                end else begin
                    logic [6:0]   ssh;
                    logic [107:0] smask;
                    ssh        = sub_sh_s[6:0];
                    aligned_w  = norm_w >> ssh;
                    smask      = (108'd1 << ssh) - 108'd1;
                    sub_sticky = |(norm_w & smask);
                end
                exp_pre = 11'sd0;
            end else begin
                aligned_w = norm_w;
                exp_pre   = e_norm + 11'sd127;
            end

            // Extract 24-bit significand + G/R/S
            mant_24 = aligned_w[107:84];
            g_bit   = aligned_w[83];
            r_bit   = aligned_w[82];
            s_bit   = (|aligned_w[81:0]) | sub_sticky | s2_mag_sticky;
            inexact = g_bit | r_bit | s_bit;

            case (s2_rm)
                RM_RNE:  inc = g_bit && (r_bit || s_bit || mant_24[0]);
                RM_RTZ:  inc = 1'b0;
                RM_RDN:  inc = s2_res_sign && inexact;
                RM_RUP:  inc = !s2_res_sign && inexact;
                RM_RMM:  inc = g_bit;
                default: inc = g_bit && (r_bit || s_bit || mant_24[0]);
            endcase

            mant_rnd = {1'b0, mant_24} + {24'd0, inc};

            if (exp_pre == 11'sd0) begin
                if (mant_rnd[23]) begin
                    // Subnormal rounded up to smallest normal 2^-126 -> Tininess AFTER rounding => UF = 0!
                    c3_res    = {s2_res_sign, 8'd1, 23'd0};
                    c3_fflags = {4'b0000, inexact};
                end else begin
                    c3_res    = {s2_res_sign, 8'd0, mant_rnd[22:0]};
                    c3_fflags = {3'b000, inexact, inexact}; // UF = inexact, NX = inexact
                end
            end else begin
                if (mant_rnd[24]) begin
                    exp_post  = exp_pre + 11'sd1;
                    frac_post = mant_rnd[23:1];
                end else begin
                    exp_post  = exp_pre;
                    frac_post = mant_rnd[22:0];
                end

                if (exp_post >= 11'sd255) begin
                    logic to_max;
                    to_max = (s2_rm == RM_RTZ) ||
                             ((s2_rm == RM_RDN) && !s2_res_sign) ||
                             ((s2_rm == RM_RUP) &&  s2_res_sign);
                    c3_res    = to_max ? {s2_res_sign, 8'hFE, 23'h7FFFFF} : {s2_res_sign, 8'hFF, 23'h0};
                    c3_fflags = 5'b00101; // OF=1, NX=1
                end else begin
                    c3_res    = {s2_res_sign, exp_post[7:0], frac_post};
                    c3_fflags = {4'b0000, inexact};
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pipeline Sequential Registers
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_seen       <= 1'b0;
            s1_valid       <= 1'b0;
            s1_tag         <= 8'd0;
            s1_rm          <= 3'd0;
            s1_special     <= 1'b0;
            s1_spec_res    <= 32'h0;
            s1_spec_fflags <= 5'b0;
            s1_sign_p      <= 1'b0;
            s1_sign_c      <= 1'b0;
            s1_c_zero      <= 1'b0;
            s1_ep          <= 11'sd0;
            s1_p48         <= 48'd0;
            s1_ec          <= 11'sd0;
            s1_c48         <= 48'd0;
            s2_valid       <= 1'b0;
            s2_tag         <= 8'd0;
            s2_rm          <= 3'd0;
            s2_special     <= 1'b0;
            s2_spec_res    <= 32'h0;
            s2_spec_fflags <= 5'b0;
            s2_res_sign    <= 1'b0;
            s2_ebig        <= 11'sd0;
            s2_mag_w       <= 108'd0;
            s2_mag_sticky  <= 1'b0;
            s3_valid       <= 1'b0;
            s3_tag         <= 8'd0;
            s3_res         <= 32'h0;
            s3_fflags      <= 5'b0;
        end else begin
            rst_seen <= 1'b1;
            if (pipe_en) begin
                // Stage 1
                s1_valid       <= in_valid;
                s1_tag         <= in_tag;
                s1_rm          <= in_rm;
                s1_special     <= c1_special;
                s1_spec_res    <= c1_spec_res;
                s1_spec_fflags <= c1_spec_fflags;
                s1_sign_p      <= c1_sign_p;
                s1_sign_c      <= c1_sign_c;
                s1_c_zero      <= c1_c_zero;
                s1_ep          <= c1_ep;
                s1_p48         <= c1_p48;
                s1_ec          <= c1_ec;
                s1_c48         <= c1_c48;

                // Stage 2
                s2_valid       <= s1_valid;
                s2_tag         <= s1_tag;
                s2_rm          <= s1_rm;
                s2_special     <= s1_special;
                s2_spec_res    <= s1_spec_res;
                s2_spec_fflags <= s1_spec_fflags;
                s2_res_sign    <= c2_res_sign;
                s2_ebig        <= c2_ebig;
                s2_mag_w       <= c2_mag_w;
                s2_mag_sticky  <= c2_mag_sticky;

                // Stage 3
                s3_valid       <= s2_valid;
                s3_tag         <= s2_tag;
                s3_res         <= c3_res;
                s3_fflags      <= c3_fflags;
            end
        end
    end

endmodule
