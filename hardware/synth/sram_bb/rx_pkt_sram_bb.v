// rx_pkt_sram_bb.v - timing black box of the rx_pkt_sram macro (ports only, for STA).
module rx_pkt_sram (clk, wr_en, wr_addr, wr_data, wr_wmask, rd_en, rd_addr, rd_data);
  input clk, wr_en, rd_en;
  input  [11:0]  wr_addr, rd_addr;
  input  [511:0] wr_data;
  input  [3:0]   wr_wmask;
  output [511:0] rd_data;
endmodule
