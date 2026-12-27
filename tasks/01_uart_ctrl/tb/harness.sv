`timescale 1ns/1ps

module harness (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [7:0]  paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    input  wire [2:0]  pprot,
    output wire        pready,
    output wire [31:0] prdata,
    output wire        pslverr,
    input  wire        rxd,
    output wire        txd,
    input  wire        cts_n,
    output wire        rts_n,
    output wire        irq
);

    uart_ctrl U_DUT (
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
        .rxd     (rxd),
        .txd     (txd),
        .cts_n   (cts_n),
        .rts_n   (rts_n),
        .irq     (irq)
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
