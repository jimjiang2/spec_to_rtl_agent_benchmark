`timescale 1ns/1ps

module harness;
    logic        clk;
    logic        rst_n;
    logic        reg_valid;
    logic        reg_ready;
    logic        reg_write;
    logic [7:0]  reg_addr;
    logic [31:0] reg_wdata;
    logic [31:0] reg_rdata;
    logic        spi_sclk;
    logic [3:0]  spi_cs_n;
    logic [3:0]  spi_io_o;
    logic [3:0]  spi_io_oe;
    logic [3:0]  spi_io_i;
    logic        irq;

    spi_master dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .reg_valid (reg_valid),
        .reg_ready (reg_ready),
        .reg_write (reg_write),
        .reg_addr  (reg_addr),
        .reg_wdata (reg_wdata),
        .reg_rdata (reg_rdata),
        .spi_sclk  (spi_sclk),
        .spi_cs_n  (spi_cs_n),
        .spi_io_o  (spi_io_o),
        .spi_io_oe (spi_io_oe),
        .spi_io_i  (spi_io_i),
        .irq       (irq)
    );

    initial begin
        clk       = 1'b0;
        rst_n     = 1'b0;
        reg_valid = 1'b0;
        reg_write = 1'b0;
        reg_addr  = 8'h00;
        reg_wdata = 32'h0;
        spi_io_i  = 4'h0;
    end
endmodule
