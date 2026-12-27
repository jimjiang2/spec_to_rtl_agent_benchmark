// ============================================================================
//  file_name :  counter_8bit.v
//  author    :  claude
//  date      :  2026-09-08
//  description: 8-bit free-running counter, loops 0 -> 255 -> 0.
//               Rolls over naturally on 8-bit overflow.
// ============================================================================

`timescale 1ns/1ps

module counter_8bit (
    input  wire       clk,      // system clock
    input  wire       rst_n,    // async reset, active low
    input  wire       en,       // count enable
    output reg  [7:0] cnt,      // counter value 0~255
    output wire       carry     // pulses high for 1 cycle at rollover (255 -> 0)
);

// ------------------------------------------------------------
// Sequential: 8-bit counter, wraps 255 -> 0 automatically
// ------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if (~rst_n)
        cnt <= 8'h00;
    else if (en)
        cnt <= cnt + 8'h01;
    else
        ;  // hold current value
end

// ------------------------------------------------------------
// Combinational: rollover flag, asserted when cnt is 255
// ------------------------------------------------------------
assign carry = en & (&cnt);

endmodule
