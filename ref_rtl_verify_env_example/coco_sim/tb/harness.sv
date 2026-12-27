`timescale 1ns/1ps

module harness (
    input  wire       clk_in,
    input  wire       rst_n_in,
    input  wire       en_in,

    output wire [7:0] cnt,
    output wire       carry
);

    // DUT instantiation
    counter_8bit U_COUNTER_8BIT (
        .clk   (clk_in),
        .rst_n (rst_n_in),
        .en    (en_in),
        .cnt   (cnt),
        .carry (carry)
    );

    // ========================================================================
    // Waveform Dump (FSDB for Verdi)
    // ========================================================================
    `ifdef WAVE_DUMP
    initial begin
        $fsdbDumpfile("wave.fsdb");
        $fsdbDumpvars(0, harness);
        $fsdbDumpSVA();
        $fsdbDumpMDA();
    end
    `endif

endmodule
