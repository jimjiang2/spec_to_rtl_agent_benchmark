`timescale 1ns/1ps

module harness;
    localparam int NUM_MASTERS     = 4;
    localparam int NUM_SLAVES      = 4;
    localparam int ADDR_WIDTH      = 32;
    localparam int DATA_WIDTH      = 32;
    localparam int M_ID_WIDTH      = 4;
    localparam int S_ID_WIDTH      = 6;
    localparam int MAX_OUTSTANDING = 4;

    logic                                    clk;
    logic                                    rst_n;

    logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_awid;
    logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_awaddr;
    logic [NUM_MASTERS*8-1:0]                m_awlen;
    logic [NUM_MASTERS*3-1:0]                m_awsize;
    logic [NUM_MASTERS*2-1:0]                m_awburst;
    logic [NUM_MASTERS-1:0]                  m_awvalid;
    logic [NUM_MASTERS-1:0]                  m_awready;
    logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_wdata;
    logic [NUM_MASTERS*(DATA_WIDTH/8)-1:0]   m_wstrb;
    logic [NUM_MASTERS-1:0]                  m_wlast;
    logic [NUM_MASTERS-1:0]                  m_wvalid;
    logic [NUM_MASTERS-1:0]                  m_wready;
    logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_bid;
    logic [NUM_MASTERS*2-1:0]                m_bresp;
    logic [NUM_MASTERS-1:0]                  m_bvalid;
    logic [NUM_MASTERS-1:0]                  m_bready;
    logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_arid;
    logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_araddr;
    logic [NUM_MASTERS*8-1:0]                m_arlen;
    logic [NUM_MASTERS*3-1:0]                m_arsize;
    logic [NUM_MASTERS*2-1:0]                m_arburst;
    logic [NUM_MASTERS-1:0]                  m_arvalid;
    logic [NUM_MASTERS-1:0]                  m_arready;
    logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_rid;
    logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_rdata;
    logic [NUM_MASTERS*2-1:0]                m_rresp;
    logic [NUM_MASTERS-1:0]                  m_rlast;
    logic [NUM_MASTERS-1:0]                  m_rvalid;
    logic [NUM_MASTERS-1:0]                  m_rready;

    logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_awid;
    logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_awaddr;
    logic [NUM_SLAVES*8-1:0]                 s_awlen;
    logic [NUM_SLAVES*3-1:0]                 s_awsize;
    logic [NUM_SLAVES*2-1:0]                 s_awburst;
    logic [NUM_SLAVES-1:0]                   s_awvalid;
    logic [NUM_SLAVES-1:0]                   s_awready;
    logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_wdata;
    logic [NUM_SLAVES*(DATA_WIDTH/8)-1:0]    s_wstrb;
    logic [NUM_SLAVES-1:0]                   s_wlast;
    logic [NUM_SLAVES-1:0]                   s_wvalid;
    logic [NUM_SLAVES-1:0]                   s_wready;
    logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_bid;
    logic [NUM_SLAVES*2-1:0]                 s_bresp;
    logic [NUM_SLAVES-1:0]                   s_bvalid;
    logic [NUM_SLAVES-1:0]                   s_bready;
    logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_arid;
    logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_araddr;
    logic [NUM_SLAVES*8-1:0]                 s_arlen;
    logic [NUM_SLAVES*3-1:0]                 s_arsize;
    logic [NUM_SLAVES*2-1:0]                 s_arburst;
    logic [NUM_SLAVES-1:0]                   s_arvalid;
    logic [NUM_SLAVES-1:0]                   s_arready;
    logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_rid;
    logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_rdata;
    logic [NUM_SLAVES*2-1:0]                 s_rresp;
    logic [NUM_SLAVES-1:0]                   s_rlast;
    logic [NUM_SLAVES-1:0]                   s_rvalid;
    logic [NUM_SLAVES-1:0]                   s_rready;

    axi4_ooo_xbar #(
        .NUM_MASTERS     (NUM_MASTERS),
        .NUM_SLAVES      (NUM_SLAVES),
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .M_ID_WIDTH      (M_ID_WIDTH),
        .S_ID_WIDTH      (S_ID_WIDTH),
        .MAX_OUTSTANDING (MAX_OUTSTANDING)
    ) dut (.*);

    initial begin
        clk       = 1'b0;
        rst_n     = 1'b0;
        m_awid    = '0; m_awaddr = '0; m_awlen = '0; m_awsize = '0; m_awburst = '0; m_awvalid = '0;
        m_wdata   = '0; m_wstrb  = '0; m_wlast = '0; m_wvalid = '0;
        m_bready  = '0;
        m_arid    = '0; m_araddr = '0; m_arlen = '0; m_arsize = '0; m_arburst = '0; m_arvalid = '0;
        m_rready  = '0;
        s_awready = '0; s_wready = '0; s_bid = '0; s_bresp = '0; s_bvalid = '0;
        s_arready = '0; s_rid = '0; s_rdata = '0; s_rresp = '0; s_rlast = '0; s_rvalid = '0;
    end
endmodule
