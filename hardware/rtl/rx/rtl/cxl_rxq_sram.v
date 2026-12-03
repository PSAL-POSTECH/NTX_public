// cxl_rxq_sram.v - CXL.mem receive queue storage (1W1R, 1-cycle read, read-first)
//
// Behavioural model; treated as an SRAM macro (blackbox) in the ASIC flow.
module cxl_rxq_sram #(
    parameter integer DEPTH = 512,
    parameter integer AW    = 9,
    parameter integer W     = 512
)(
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [W-1:0]  wdata,
    input  wire [AW-1:0] raddr,
    output reg  [W-1:0]  rdata
);
    (* ram_style = "block" *) reg [W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule
