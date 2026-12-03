// cc_wrcur_sram_bb.v - timing black box of the cc_wrcur_sram macro (ports only, for STA).
module cc_wrcur_sram (clk, we, waddr, wdata, raddr, rdata);
  input clk, we;
  input  [8:0]  waddr, raddr;
  input  [30:0] wdata;
  output [30:0] rdata;
endmodule
