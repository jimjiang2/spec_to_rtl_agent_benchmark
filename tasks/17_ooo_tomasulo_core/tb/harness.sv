`timescale 1ns/1ps

module harness;
    logic        clk;
    logic        rst_n;
    logic        disp_valid;
    logic        disp_ready;
    logic [3:0]  disp_op;
    logic [31:0] disp_pc;
    logic [3:0]  disp_rd;
    logic [3:0]  disp_rs1;
    logic [3:0]  disp_rs2;
    logic [31:0] disp_imm;
    logic [3:0]  disp_strb;
    logic        disp_pred_taken;
    logic        mem_rd_valid;
    logic        mem_rd_ready;
    logic [31:0] mem_rd_addr;
    logic        mem_rd_rvalid;
    logic [31:0] mem_rd_rdata;
    logic        mem_wr_valid;
    logic        mem_wr_ready;
    logic [31:0] mem_wr_addr;
    logic [31:0] mem_wr_wdata;
    logic [3:0]  mem_wr_wstrb;
    logic        commit_valid;
    logic [31:0] commit_pc;
    logic        commit_we;
    logic [3:0]  commit_rd;
    logic [31:0] commit_wdata;
    logic        br_mispredict;
    logic [31:0] br_redirect_pc;
    logic        cdb_valid;
    logic [31:0] cdb_pc;

    ooo_tomasulo_core dut (.*);

    initial begin
        clk             = 1'b0;
        rst_n           = 1'b0;
        disp_valid      = 1'b0;
        disp_op         = 4'd0;
        disp_pc         = 32'd0;
        disp_rd         = 4'd0;
        disp_rs1        = 4'd0;
        disp_rs2        = 4'd0;
        disp_imm        = 32'd0;
        disp_strb       = 4'hF;
        disp_pred_taken = 1'b0;
        mem_rd_ready    = 1'b1;
        mem_rd_rvalid   = 1'b0;
        mem_rd_rdata    = 32'd0;
        mem_wr_ready    = 1'b1;
    end
endmodule
