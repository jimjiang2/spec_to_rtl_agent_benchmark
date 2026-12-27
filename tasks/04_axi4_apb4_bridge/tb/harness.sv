`timescale 1ns/1ps

module harness;
    localparam int ADDR_WIDTH         = 32;
    localparam int DATA_WIDTH         = 32;
    localparam int ID_WIDTH           = 4;
    localparam int NUM_SLAVES         = 4;
    localparam int APB_TIMEOUT_CYCLES = 16;

    logic                              clk;
    logic                              rst_n;
    logic [ID_WIDTH-1:0]               s_axi_awid;
    logic [ADDR_WIDTH-1:0]             s_axi_awaddr;
    logic [7:0]                        s_axi_awlen;
    logic [2:0]                        s_axi_awsize;
    logic [1:0]                        s_axi_awburst;
    logic [2:0]                        s_axi_awprot;
    logic                              s_axi_awvalid;
    logic                              s_axi_awready;
    logic [DATA_WIDTH-1:0]             s_axi_wdata;
    logic [DATA_WIDTH/8-1:0]           s_axi_wstrb;
    logic                              s_axi_wlast;
    logic                              s_axi_wvalid;
    logic                              s_axi_wready;
    logic [ID_WIDTH-1:0]               s_axi_bid;
    logic [1:0]                        s_axi_bresp;
    logic                              s_axi_bvalid;
    logic                              s_axi_bready;
    logic [ID_WIDTH-1:0]               s_axi_arid;
    logic [ADDR_WIDTH-1:0]             s_axi_araddr;
    logic [7:0]                        s_axi_arlen;
    logic [2:0]                        s_axi_arsize;
    logic [1:0]                        s_axi_arburst;
    logic [2:0]                        s_axi_arprot;
    logic                              s_axi_arvalid;
    logic                              s_axi_arready;
    logic [ID_WIDTH-1:0]               s_axi_rid;
    logic [DATA_WIDTH-1:0]             s_axi_rdata;
    logic [1:0]                        s_axi_rresp;
    logic                              s_axi_rlast;
    logic                              s_axi_rvalid;
    logic                              s_axi_rready;
    logic [ADDR_WIDTH-1:0]             m_apb_paddr;
    logic [2:0]                        m_apb_pprot;
    logic [NUM_SLAVES-1:0]             m_apb_psel;
    logic                              m_apb_penable;
    logic                              m_apb_pwrite;
    logic [DATA_WIDTH-1:0]             m_apb_pwdata;
    logic [DATA_WIDTH/8-1:0]           m_apb_pstrb;
    logic [NUM_SLAVES-1:0]             m_apb_pready;
    logic [NUM_SLAVES*DATA_WIDTH-1:0]  m_apb_prdata;
    logic [NUM_SLAVES-1:0]             m_apb_pslverr;

    axi4_apb4_bridge #(
        .ADDR_WIDTH         (ADDR_WIDTH),
        .DATA_WIDTH         (DATA_WIDTH),
        .ID_WIDTH           (ID_WIDTH),
        .NUM_SLAVES         (NUM_SLAVES),
        .APB_TIMEOUT_CYCLES (APB_TIMEOUT_CYCLES)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awid    (s_axi_awid),
        .s_axi_awaddr  (s_axi_awaddr),
        .s_axi_awlen   (s_axi_awlen),
        .s_axi_awsize  (s_axi_awsize),
        .s_axi_awburst (s_axi_awburst),
        .s_axi_awprot  (s_axi_awprot),
        .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_wdata   (s_axi_wdata),
        .s_axi_wstrb   (s_axi_wstrb),
        .s_axi_wlast   (s_axi_wlast),
        .s_axi_wvalid  (s_axi_wvalid),
        .s_axi_wready  (s_axi_wready),
        .s_axi_bid     (s_axi_bid),
        .s_axi_bresp   (s_axi_bresp),
        .s_axi_bvalid  (s_axi_bvalid),
        .s_axi_bready  (s_axi_bready),
        .s_axi_arid    (s_axi_arid),
        .s_axi_araddr  (s_axi_araddr),
        .s_axi_arlen   (s_axi_arlen),
        .s_axi_arsize  (s_axi_arsize),
        .s_axi_arburst (s_axi_arburst),
        .s_axi_arprot  (s_axi_arprot),
        .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_rid     (s_axi_rid),
        .s_axi_rdata   (s_axi_rdata),
        .s_axi_rresp   (s_axi_rresp),
        .s_axi_rlast   (s_axi_rlast),
        .s_axi_rvalid  (s_axi_rvalid),
        .s_axi_rready  (s_axi_rready),
        .m_apb_paddr   (m_apb_paddr),
        .m_apb_pprot   (m_apb_pprot),
        .m_apb_psel    (m_apb_psel),
        .m_apb_penable (m_apb_penable),
        .m_apb_pwrite  (m_apb_pwrite),
        .m_apb_pwdata  (m_apb_pwdata),
        .m_apb_pstrb   (m_apb_pstrb),
        .m_apb_pready  (m_apb_pready),
        .m_apb_prdata  (m_apb_prdata),
        .m_apb_pslverr (m_apb_pslverr)
    );

    initial begin
        clk           = 1'b0;
        rst_n         = 1'b0;
        s_axi_awid    = '0;
        s_axi_awaddr  = '0;
        s_axi_awlen   = 8'd0;
        s_axi_awsize  = 3'd2;
        s_axi_awburst = 2'd1;
        s_axi_awprot  = 3'd0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = '0;
        s_axi_wstrb   = 4'hF;
        s_axi_wlast   = 1'b0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;
        s_axi_arid    = '0;
        s_axi_araddr  = '0;
        s_axi_arlen   = 8'd0;
        s_axi_arsize  = 3'd2;
        s_axi_arburst = 2'd1;
        s_axi_arprot  = 3'd0;
        s_axi_arvalid = 1'b0;
        s_axi_rready  = 1'b0;
        m_apb_pready  = 4'hF;
        m_apb_prdata  = '0;
        m_apb_pslverr = 4'h0;
    end
endmodule
