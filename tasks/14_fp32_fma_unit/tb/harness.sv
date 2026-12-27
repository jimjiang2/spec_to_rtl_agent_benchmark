`timescale 1ns/1ps

module harness;
    logic        clk;
    logic        rst_n;
    logic        in_valid;
    logic        in_ready;
    logic [31:0] in_a;
    logic [31:0] in_b;
    logic [31:0] in_c;
    logic [2:0]  in_rm;
    logic [7:0]  in_tag;
    logic        out_valid;
    logic        out_ready;
    logic [31:0] out_res;
    logic [4:0]  out_fflags;
    logic [7:0]  out_tag;

    fp32_fma_unit dut (.*);

    initial begin
        clk       = 1'b0;
        rst_n     = 1'b0;
        in_valid  = 1'b0;
        in_a      = 32'h0;
        in_b      = 32'h0;
        in_c      = 32'h0;
        in_rm     = 3'd0;
        in_tag    = 8'd0;
        out_ready = 1'b1;
    end
endmodule
