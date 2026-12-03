// cxl_rxq_sram_bb.v - timing black box of the cxl_rxq_sram macro (ports only, for STA).
module cxl_rxq_sram (clk, we, waddr, wdata, raddr, rdata);
  input clk, we;
  input  [8:0]   waddr, raddr;
  input  [511:0] wdata;
  output [511:0] rdata;
endmodule
