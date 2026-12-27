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
    input  wire        peer_tx,
    output wire        dut_tx,
    output wire        can_bus,
    output wire        irq
);

    // Wired-AND CAN bus (0 = dominant, 1 = recessive)
    assign can_bus = dut_tx & peer_tx;

    can20b_ctrl U_DUT (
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
        .can_rx  (can_bus),
        .can_tx  (dut_tx),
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
