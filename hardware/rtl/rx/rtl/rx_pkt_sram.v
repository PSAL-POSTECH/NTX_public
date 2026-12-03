// rx_pkt_sram.v - packet buffer storage macro (1R1W)
//
// Behavioural model of the packet buffer array, treated as an SRAM macro (blackbox)
// in the ASIC flow. Reads and writes are fully pipelined (1/cycle) with RD_LAT/WR_LAT
// cycles of latency; the read-side consumer must use a matching capture depth.
// wr_wmask enables 128b lanes so a meta write can update one quadrant of a shared line.
module rx_pkt_sram #(
    parameter AW = 11,          // address width  (depth = 2^AW)
    parameter DW = 512,         // data width (one flit)
    parameter WORD_W = 128,     // write-enable granularity (128b quadrant)
    parameter RD_LAT = 2,       // read latency in cycles (2 for a compiled SRAM at 2 GHz)
    parameter WR_LAT = 2        // write latency in cycles (2 for a compiled SRAM at 2 GHz)
)(
    input  wire          clk,
    // write port (single writer)
    input  wire          wr_en,
    input  wire [AW-1:0] wr_addr,
    input  wire [DW-1:0] wr_data,
    input  wire [DW/WORD_W-1:0] wr_wmask,   // per-128b-lane write enable (all-1 = full write)
    // read port (RD_LAT-cycle registered)
    input  wire          rd_en,
    input  wire [AW-1:0] rd_addr,
    output wire [DW-1:0] rd_data
);
    localparam NWORD = DW / WORD_W;
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [DW-1:0] rd_s1;                 // stage 1 (array output register)
    // WR_LAT=2: the write is pipelined one stage, so data lands 2 cycles after wr_en.
    reg              wr_en_q;
    reg [AW-1:0]     wr_addr_q;
    reg [DW-1:0]     wr_data_q;
    reg [NWORD-1:0]  wr_wmask_q;
    wire             wr_en_eff    = (WR_LAT >= 2) ? wr_en_q    : wr_en;
    wire [AW-1:0]    wr_addr_eff  = (WR_LAT >= 2) ? wr_addr_q  : wr_addr;
    wire [DW-1:0]    wr_data_eff  = (WR_LAT >= 2) ? wr_data_q  : wr_data;
    wire [NWORD-1:0] wr_wmask_eff = (WR_LAT >= 2) ? wr_wmask_q : wr_wmask;
    integer wl;
    always @(posedge clk) begin
        wr_en_q <= wr_en; wr_addr_q <= wr_addr; wr_data_q <= wr_data; wr_wmask_q <= wr_wmask; // stage 1
        if (wr_en_eff)                                                  // write lands (stage 2)
            for (wl = 0; wl < NWORD; wl = wl + 1)
                if (wr_wmask_eff[wl])
                    mem[wr_addr_eff][wl*WORD_W +: WORD_W] <= wr_data_eff[wl*WORD_W +: WORD_W];
        if (rd_en) rd_s1 <= mem[rd_addr];
    end
    generate
        if (RD_LAT >= 2) begin : g_lat2
            reg [DW-1:0] rd_s2;            // stage 2 (pipeline register, shifts every cycle)
            always @(posedge clk) rd_s2 <= rd_s1;
            assign rd_data = rd_s2;
        end else begin : g_lat1
            assign rd_data = rd_s1;
        end
    endgenerate
endmodule
