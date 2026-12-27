`timescale 1ns/1ps

module harness (
    input  wire        s_clk,
    input  wire        s_rst_n,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire [31:0] s_axis_tdata,
    input  wire [3:0]  s_axis_tkeep,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tuser_err,
    input  wire        drop_on_overflow,
    output wire [15:0] drop_err_cnt,
    output wire [15:0] drop_ovf_cnt,
    output wire [6:0]  s_fifo_level,

    input  wire        m_clk,
    input  wire        m_rst_n,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire [31:0] m_axis_tdata,
    output wire [3:0]  m_axis_tkeep,
    output wire        m_axis_tlast,
    output wire [6:0]  m_fifo_level
);

    async_pkt_fifo #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (6)
    ) U_DUT (
        .s_clk            (s_clk),
        .s_rst_n          (s_rst_n),
        .s_axis_tvalid    (s_axis_tvalid),
        .s_axis_tready    (s_axis_tready),
        .s_axis_tdata     (s_axis_tdata),
        .s_axis_tkeep     (s_axis_tkeep),
        .s_axis_tlast     (s_axis_tlast),
        .s_axis_tuser_err (s_axis_tuser_err),
        .drop_on_overflow (drop_on_overflow),
        .drop_err_cnt     (drop_err_cnt),
        .drop_ovf_cnt     (drop_ovf_cnt),
        .s_fifo_level     (s_fifo_level),
        .m_clk            (m_clk),
        .m_rst_n          (m_rst_n),
        .m_axis_tvalid    (m_axis_tvalid),
        .m_axis_tready    (m_axis_tready),
        .m_axis_tdata     (m_axis_tdata),
        .m_axis_tkeep     (m_axis_tkeep),
        .m_axis_tlast     (m_axis_tlast),
        .m_fifo_level     (m_fifo_level)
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
