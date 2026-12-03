// cmd_sram_bb.v - timing black box of the cmd_sram macro (ports only, for STA).
module cmd_sram (clk, wr_en, wr_addr, wr_data, rd_en, rd_addr, rd_data);
  input clk, wr_en, rd_en;
  input  [9:0]   wr_addr, rd_addr;
  input  [511:0] wr_data;
  output [511:0] rd_data;
endmodule
// cmd_sram2: split command store (448 b + 64 b macros, the 64 b macro has its own write address).
module cmd_sram2 (clk, wr_en, wr_addr, wr_addr_lo, wr_data, rd_en, rd_addr, rd_data);
  input clk, wr_en, rd_en;
  input  [9:0]   wr_addr, wr_addr_lo, rd_addr;
  input  [511:0] wr_data;
  output [511:0] rd_data;
endmodule
