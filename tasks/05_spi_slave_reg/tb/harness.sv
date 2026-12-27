`timescale 1ns/1ps

module harness (
    input  wire       rst_n,

    // Instance 0: Mode 0 (CPOL=0, CPHA=0), N_BYTES=1
    input  wire       m0_n1_sclk,
    input  wire       m0_n1_cs_n,
    input  wire       m0_n1_mosi,
    output wire       m0_n1_miso,

    // Instance 1: Mode 1 (CPOL=0, CPHA=1), N_BYTES=1
    input  wire       m1_n1_sclk,
    input  wire       m1_n1_cs_n,
    input  wire       m1_n1_mosi,
    output wire       m1_n1_miso,

    // Instance 2: Mode 2 (CPOL=1, CPHA=0), N_BYTES=1
    input  wire       m2_n1_sclk,
    input  wire       m2_n1_cs_n,
    input  wire       m2_n1_mosi,
    output wire       m2_n1_miso,

    // Instance 3: Mode 3 (CPOL=1, CPHA=1), N_BYTES=1
    input  wire       m3_n1_sclk,
    input  wire       m3_n1_cs_n,
    input  wire       m3_n1_mosi,
    output wire       m3_n1_miso,

    // Instance 4: Mode 0 (CPOL=0, CPHA=0), N_BYTES=2 (16-bit addr & data)
    input  wire       m0_n2_sclk,
    input  wire       m0_n2_cs_n,
    input  wire       m0_n2_mosi,
    output wire       m0_n2_miso,

    // Instance 5: Mode 3 (CPOL=1, CPHA=1), N_BYTES=2 (16-bit addr & data)
    input  wire       m3_n2_sclk,
    input  wire       m3_n2_cs_n,
    input  wire       m3_n2_mosi,
    output wire       m3_n2_miso
);

    spi_slave_reg #(.CPOL(0), .CPHA(0), .N_BYTES(1), .REG_DEPTH(256)) U_M0_N1 (
        .rst_n    (rst_n),
        .spi_sclk (m0_n1_sclk),
        .spi_cs_n (m0_n1_cs_n),
        .spi_mosi (m0_n1_mosi),
        .spi_miso (m0_n1_miso)
    );

    spi_slave_reg #(.CPOL(0), .CPHA(1), .N_BYTES(1), .REG_DEPTH(256)) U_M1_N1 (
        .rst_n    (rst_n),
        .spi_sclk (m1_n1_sclk),
        .spi_cs_n (m1_n1_cs_n),
        .spi_mosi (m1_n1_mosi),
        .spi_miso (m1_n1_miso)
    );

    spi_slave_reg #(.CPOL(1), .CPHA(0), .N_BYTES(1), .REG_DEPTH(256)) U_M2_N1 (
        .rst_n    (rst_n),
        .spi_sclk (m2_n1_sclk),
        .spi_cs_n (m2_n1_cs_n),
        .spi_mosi (m2_n1_mosi),
        .spi_miso (m2_n1_miso)
    );

    spi_slave_reg #(.CPOL(1), .CPHA(1), .N_BYTES(1), .REG_DEPTH(256)) U_M3_N1 (
        .rst_n    (rst_n),
        .spi_sclk (m3_n1_sclk),
        .spi_cs_n (m3_n1_cs_n),
        .spi_mosi (m3_n1_mosi),
        .spi_miso (m3_n1_miso)
    );

    spi_slave_reg #(.CPOL(0), .CPHA(0), .N_BYTES(2), .REG_DEPTH(256)) U_M0_N2 (
        .rst_n    (rst_n),
        .spi_sclk (m0_n2_sclk),
        .spi_cs_n (m0_n2_cs_n),
        .spi_mosi (m0_n2_mosi),
        .spi_miso (m0_n2_miso)
    );

    spi_slave_reg #(.CPOL(1), .CPHA(1), .N_BYTES(2), .REG_DEPTH(256)) U_M3_N2 (
        .rst_n    (rst_n),
        .spi_sclk (m3_n2_sclk),
        .spi_cs_n (m3_n2_cs_n),
        .spi_mosi (m3_n2_mosi),
        .spi_miso (m3_n2_miso)
    );

    `ifdef WAVE_DUMP
    initial begin
        $fsdbDumpfile("wave.fsdb");
        $fsdbDumpvars(0, harness);
        $fsdbDumpSVA();
        $fsdbDumpMDA();
    end
    `endif

endmodule
