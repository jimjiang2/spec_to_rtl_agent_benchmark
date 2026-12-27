`timescale 1ns/1ps

module harness;
    logic        clk;
    logic        rst_n;
    logic        cpu_req_valid;
    logic        cpu_req_ready;
    logic [3:0]  cpu_req_id;
    logic        cpu_req_write;
    logic [31:0] cpu_req_addr;
    logic [31:0] cpu_req_wdata;
    logic [3:0]  cpu_req_wstrb;
    logic        cpu_rsp_valid;
    logic        cpu_rsp_ready;
    logic [3:0]  cpu_rsp_id;
    logic        cpu_rsp_write;
    logic [31:0] cpu_rsp_rdata;

    logic [3:0]  m_axi_arid;
    logic [31:0] m_axi_araddr;
    logic [7:0]  m_axi_arlen;
    logic [2:0]  m_axi_arsize;
    logic [1:0]  m_axi_arburst;
    logic        m_axi_arvalid;
    logic        m_axi_arready;
    logic [3:0]  m_axi_rid;
    logic [31:0] m_axi_rdata;
    logic [1:0]  m_axi_rresp;
    logic        m_axi_rlast;
    logic        m_axi_rvalid;
    logic        m_axi_rready;
    logic [3:0]  m_axi_awid;
    logic [31:0] m_axi_awaddr;
    logic [7:0]  m_axi_awlen;
    logic [2:0]  m_axi_awsize;
    logic [1:0]  m_axi_awburst;
    logic        m_axi_awvalid;
    logic        m_axi_awready;
    logic [31:0] m_axi_wdata;
    logic [3:0]  m_axi_wstrb;
    logic        m_axi_wlast;
    logic        m_axi_wvalid;
    logic        m_axi_wready;
    logic [3:0]  m_axi_bid;
    logic [1:0]  m_axi_bresp;
    logic        m_axi_bvalid;
    logic        m_axi_bready;

    nb_cache_mshr dut (.*);

    initial begin
        clk           = 1'b0;
        rst_n         = 1'b0;
        cpu_req_valid = 1'b0;
        cpu_req_id    = 4'd0;
        cpu_req_write = 1'b0;
        cpu_req_addr  = 32'h0;
        cpu_req_wdata = 32'h0;
        cpu_req_wstrb = 4'hF;
        cpu_rsp_ready = 1'b1;
        m_axi_arready = 1'b1;
        m_axi_rid     = 4'd0;
        m_axi_rdata   = 32'h0;
        m_axi_rresp   = 2'b00;
        m_axi_rlast   = 1'b0;
        m_axi_rvalid  = 1'b0;
        m_axi_awready = 1'b1;
        m_axi_wready  = 1'b1;
        m_axi_bid     = 4'd0;
        m_axi_bresp   = 2'b00;
        m_axi_bvalid  = 1'b0;
    end
endmodule
