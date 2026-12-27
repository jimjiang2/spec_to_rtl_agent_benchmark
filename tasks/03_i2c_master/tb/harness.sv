`timescale 1ns/1ps

module harness;
    logic        clk;
    logic        rst_n;
    logic        psel;
    logic        penable;
    logic        pwrite;
    logic [7:0]  paddr;
    logic [31:0] pwdata;
    logic [3:0]  pstrb;
    logic [2:0]  pprot;
    logic        pready;
    logic [31:0] prdata;
    logic        pslverr;
    logic        scl_i;
    logic        scl_oen;
    logic        sda_i;
    logic        sda_oen;
    logic        irq;

    i2c_master dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .psel    (psel),
        .penable (penable),
        .pwrite  (pwrite),
        .paddr   (paddr),
        .pwdata  (pwdata),
        .pstrb   (pstrb),
        .pprot   (pprot),
        .pready  (pready),
        .prdata  (prdata),
        .pslverr (pslverr),
        .scl_i   (scl_i),
        .scl_oen (scl_oen),
        .sda_i   (sda_i),
        .sda_oen (sda_oen),
        .irq     (irq)
    );

    initial begin
        clk     = 1'b0;
        rst_n   = 1'b0;
        psel    = 1'b0;
        penable = 1'b0;
        pwrite  = 1'b0;
        paddr   = 8'h00;
        pwdata  = 32'h0;
        pstrb   = 4'h0;
        pprot   = 3'h0;
        scl_i   = 1'b1;
        sda_i   = 1'b1;
    end
endmodule
