// cc_wrcur_sram.v - CXL.cache WrCur buffer storage (1W1R, 1-cycle read)
//
// One entry per held WrCur: {err, CQID, deadline}. Kept as a separate module so
// the ASIC flow can blackbox it as an SRAM macro.
// Read-first: a same-address write and read return the old value.
module cc_wrcur_sram #(
    parameter integer DEPTH = 512,
    parameter integer AW    = 9,
    parameter integer W     = 31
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
