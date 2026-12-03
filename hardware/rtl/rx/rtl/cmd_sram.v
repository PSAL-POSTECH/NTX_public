// cmd_sram.v - command staging storage macro (1R1W)
//
// Same shape and latency contract as rx_pkt_sram, but a separate module so the two
// macros (different geometries) can be blackboxed independently. The behavioural
// model is for simulation. RD_LAT/WR_LAT default to 2 (compiled SRAM at 2 GHz); the
// consumer presents a beat RD_LAT cycles after issue and waits WR_LAT after a write.
module cmd_sram #(
    parameter AW     = 10,
    parameter DW     = 512,
    parameter RD_LAT = 2,
    parameter WR_LAT = 2
)(
    input  wire          clk,
    input  wire          wr_en,
    input  wire [AW-1:0] wr_addr,
    input  wire [DW-1:0] wr_data,
    input  wire          rd_en,
    input  wire [AW-1:0] rd_addr,
    output wire [DW-1:0] rd_data
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [DW-1:0] rd_s1;

    reg              wr_en_q;
    reg [AW-1:0]     wr_addr_q;
    reg [DW-1:0]     wr_data_q;
    wire             wr_en_eff   = (WR_LAT >= 2) ? wr_en_q   : wr_en;
    wire [AW-1:0]    wr_addr_eff = (WR_LAT >= 2) ? wr_addr_q : wr_addr;
    wire [DW-1:0]    wr_data_eff = (WR_LAT >= 2) ? wr_data_q : wr_data;

    always @(posedge clk) begin
        wr_en_q <= wr_en; wr_addr_q <= wr_addr; wr_data_q <= wr_data;
        if (wr_en_eff) mem[wr_addr_eff] <= wr_data_eff;
        if (rd_en) rd_s1 <= mem[rd_addr];
    end

    generate
      if (RD_LAT >= 2) begin : g_lat2
        reg [DW-1:0] rd_s2;
        always @(posedge clk) rd_s2 <= rd_s1;
        assign rd_data = rd_s2;
      end else begin : g_lat1
        assign rd_data = rd_s1;
      end
    endgenerate
endmodule

// cmd_sram2 - the same command store split into two banks (two macros, same total
// bits, same read latency): hi = bits [DW-1:LOW], lo = bits [LOW-1:0]. The lo bank has its
// own write address. cmd_queue writes a type0 command's lo 8 B one entry earlier
// (wr_addr_lo = wr_addr - 1), so a natural read of entry k returns
// {F_k[511:64], F_{k+1}[63:0]}: the 8 B that follow F_k's 56 B land next to them with no
// realignment register or mux. Other commands use wr_addr_lo == wr_addr (same as cmd_sram).
module cmd_sram2 #(
    parameter AW     = 10,
    parameter DW     = 512,
    parameter LOW    = 64,
    parameter RD_LAT = 2,
    parameter WR_LAT = 1
)(
    input  wire          clk,
    input  wire          wr_en,
    input  wire [AW-1:0] wr_addr,
    input  wire [AW-1:0] wr_addr_lo,
    input  wire [DW-1:0] wr_data,
    input  wire          rd_en,
    input  wire [AW-1:0] rd_addr,
    output wire [DW-1:0] rd_data
);
    cmd_sram #(.AW(AW), .DW(DW-LOW), .RD_LAT(RD_LAT), .WR_LAT(WR_LAT)) u_hi (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data[DW-1:LOW]),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data[DW-1:LOW]));
    cmd_sram #(.AW(AW), .DW(LOW), .RD_LAT(RD_LAT), .WR_LAT(WR_LAT)) u_lo (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr_lo), .wr_data(wr_data[LOW-1:0]),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data[LOW-1:0]));
endmodule
