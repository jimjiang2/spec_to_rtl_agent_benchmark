`timescale 1ns/1ps

module harness (
    input  wire clk,
    input  wire rst_n,
    input  wire scl,
    input  wire master_sda_oen,
    output wire sda_bus,
    output wire slave_sda_oen
);

    // Wired-AND open-drain SDA bus with pull-up
    assign sda_bus = master_sda_oen & slave_sda_oen;

    i2c_slave_sync #(
        .SLAVE_ADDR (7'h50)
    ) U_DUT (
        .clk     (clk),
        .rst_n   (rst_n),
        .scl_i   (scl),
        .sda_i   (sda_bus),
        .sda_oen (slave_sda_oen)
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
