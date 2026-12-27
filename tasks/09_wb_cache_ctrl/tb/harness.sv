`timescale 1ns/1ps

module harness (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cpu_req_valid,
    output wire        cpu_req_ready,
    input  wire [1:0]  cpu_req_op,
    input  wire        cpu_req_cacheable,
    input  wire [31:0] cpu_req_addr,
    input  wire [31:0] cpu_req_wdata,
    input  wire [3:0]  cpu_req_wstrb,
    output wire        cpu_resp_valid,
    input  wire        cpu_resp_ready,
    output wire [31:0] cpu_resp_rdata,
    output wire        cpu_resp_err,
    output wire [31:0] stat_hit_cnt,
    output wire [31:0] stat_miss_cnt,
    output wire [31:0] stat_wb_cnt,
    output wire [31:0] m_axi_awaddr,
    output wire [7:0]  m_axi_awlen,
    output wire [2:0]  m_axi_awsize,
    output wire [1:0]  m_axi_awburst,
    output wire        m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [31:0] m_axi_wdata,
    output wire [3:0]  m_axi_wstrb,
    output wire        m_axi_wlast,
    output wire        m_axi_wvalid,
    input  wire        m_axi_wready,
    input  wire [1:0]  m_axi_bresp,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    output wire [31:0] m_axi_araddr,
    output wire [7:0]  m_axi_arlen,
    output wire [2:0]  m_axi_arsize,
    output wire [1:0]  m_axi_arburst,
    output wire        m_axi_arvalid,
    input  wire        m_axi_arready,
    input  wire [31:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire        m_axi_rlast,
    input  wire        m_axi_rvalid,
    output wire        m_axi_rready
);

    wb_cache_ctrl #(
        .ADDR_WIDTH (32),
        .DATA_WIDTH (32),
        .NUM_SETS   (16)
    ) U_DUT (
        .clk               (clk),
        .rst_n             (rst_n),
        .cpu_req_valid     (cpu_req_valid),
        .cpu_req_ready     (cpu_req_ready),
        .cpu_req_op        (cpu_req_op),
        .cpu_req_cacheable (cpu_req_cacheable),
        .cpu_req_addr      (cpu_req_addr),
        .cpu_req_wdata     (cpu_req_wdata),
        .cpu_req_wstrb     (cpu_req_wstrb),
        .cpu_resp_valid    (cpu_resp_valid),
        .cpu_resp_ready    (cpu_resp_ready),
        .cpu_resp_rdata    (cpu_resp_rdata),
        .cpu_resp_err      (cpu_resp_err),
        .stat_hit_cnt      (stat_hit_cnt),
        .stat_miss_cnt     (stat_miss_cnt),
        .stat_wb_cnt       (stat_wb_cnt),
        .m_axi_awaddr      (m_axi_awaddr),
        .m_axi_awlen       (m_axi_awlen),
        .m_axi_awsize      (m_axi_awsize),
        .m_axi_awburst     (m_axi_awburst),
        .m_axi_awvalid     (m_axi_awvalid),
        .m_axi_awready     (m_axi_awready),
        .m_axi_wdata       (m_axi_wdata),
        .m_axi_wstrb       (m_axi_wstrb),
        .m_axi_wlast       (m_axi_wlast),
        .m_axi_wvalid      (m_axi_wvalid),
        .m_axi_wready      (m_axi_wready),
        .m_axi_bresp       (m_axi_bresp),
        .m_axi_bvalid      (m_axi_bvalid),
        .m_axi_bready      (m_axi_bready),
        .m_axi_araddr      (m_axi_araddr),
        .m_axi_arlen       (m_axi_arlen),
        .m_axi_arsize      (m_axi_arsize),
        .m_axi_arburst     (m_axi_arburst),
        .m_axi_arvalid     (m_axi_arvalid),
        .m_axi_arready     (m_axi_arready),
        .m_axi_rdata       (m_axi_rdata),
        .m_axi_rresp       (m_axi_rresp),
        .m_axi_rlast       (m_axi_rlast),
        .m_axi_rvalid      (m_axi_rvalid),
        .m_axi_rready      (m_axi_rready)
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
