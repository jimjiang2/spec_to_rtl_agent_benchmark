`timescale 1ns/1ps

module harness;
    localparam int ADDR_WIDTH  = 18;
    localparam int DATA_WIDTH  = 32;
    localparam int ID_WIDTH    = 4;
    localparam int QUEUE_DEPTH = 8;
    localparam int T_RCD       = 3;
    localparam int T_RP        = 3;
    localparam int T_RAS       = 7;
    localparam int T_CAS       = 3;
    localparam int T_WR        = 3;
    localparam int T_WTR       = 2;
    localparam int T_RTW       = 4;
    localparam int T_RFC       = 8;
    localparam int T_REFI      = 128;

    logic                    clk;
    logic                    rst_n;
    logic                    req_valid;
    logic                    req_ready;
    logic [ID_WIDTH-1:0]     req_id;
    logic                    req_write;
    logic [ADDR_WIDTH-1:0]   req_addr;
    logic [DATA_WIDTH-1:0]   req_wdata;
    logic [DATA_WIDTH/8-1:0] req_wstrb;
    logic                    rsp_valid;
    logic                    rsp_ready;
    logic [ID_WIDTH-1:0]     rsp_id;
    logic                    rsp_write;
    logic [DATA_WIDTH-1:0]   rsp_rdata;
    logic [2:0]              ddr_cmd;
    logic [1:0]              ddr_bank;
    logic [7:0]              ddr_row;
    logic [7:0]              ddr_col;
    logic                    ddr_pre_all;
    logic [DATA_WIDTH-1:0]   ddr_wdata;
    logic [DATA_WIDTH/8-1:0] ddr_wstrb;
    logic [DATA_WIDTH-1:0]   ddr_rdata;
    logic                    ddr_rvalid;

    ddr_frfcfs_ctrl #(
        .ADDR_WIDTH  (ADDR_WIDTH),
        .DATA_WIDTH  (DATA_WIDTH),
        .ID_WIDTH    (ID_WIDTH),
        .QUEUE_DEPTH (QUEUE_DEPTH),
        .T_RCD       (T_RCD),
        .T_RP        (T_RP),
        .T_RAS       (T_RAS),
        .T_CAS       (T_CAS),
        .T_WR        (T_WR),
        .T_WTR       (T_WTR),
        .T_RTW       (T_RTW),
        .T_RFC       (T_RFC),
        .T_REFI      (T_REFI)
    ) dut (.*);

    initial begin
        clk        = 1'b0;
        rst_n      = 1'b0;
        req_valid  = 1'b0;
        req_id     = '0;
        req_write  = 1'b0;
        req_addr   = '0;
        req_wdata  = '0;
        req_wstrb  = 4'hF;
        rsp_ready  = 1'b1;
        ddr_rdata  = '0;
        ddr_rvalid = 1'b0;
    end
endmodule
