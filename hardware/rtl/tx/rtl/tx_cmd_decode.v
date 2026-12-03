// tx_cmd_decode.v - per-core TX command head pre-decode stage
//
// Parses the command head (batch_m1/m2, last, tx_type) into registered outputs so
// the batch manager FSM starts from local registers instead of a cross-module
// cmd_valid. 1-deep (one batch per core); data flits bypass this stage.
// Head format: [BATCH_SIZE_W-1:0] batch_size | [+CMD_LEN_W] cmd_len |
//              [+TX_TYPE_W] tx_type | [+VADDR_W] compl_addr.
module tx_cmd_decode #(
    parameter integer FLIT_W       = 512,
    parameter integer BATCH_SIZE_W = 32,
    parameter integer CMD_LEN_W    = 16,
    parameter integer TX_TYPE_W    = 16,
    parameter integer VADDR_W      = 64,
    parameter integer BCNT_W       = 7
)(
    input  wire                    clk,
    input  wire                    rst_n,
    // from command demux
    input  wire                    cmd_valid,
    output wire                    cmd_ready,
    input  wire [FLIT_W-1:0]       cmd_head_flit,
    // to batch manager (all registered)
    output wire                    d_valid,
    input  wire                    d_ready,
    output wire [BATCH_SIZE_W-1:0] d_batch_size,
    output wire [BCNT_W-1:0]       d_batch_n,
    output wire [TX_TYPE_W-1:0]    d_tx_type,
    output wire                    d_is_type0,
    output wire [VADDR_W-1:0]      d_compl_addr,
    output wire [BCNT_W-1:0]       d_batch_m1,
    output wire [BCNT_W-1:0]       d_batch_m2,
    output wire                    d_last          // batch_n == 1
);
    localparam [TX_TYPE_W-1:0] TX_TYPE_0 = {TX_TYPE_W{1'b0}};

    // head fields (valid in the capture cycle; stable while cmd_valid)
    wire [BATCH_SIZE_W-1:0] bs = cmd_head_flit[BATCH_SIZE_W-1:0];
    wire [TX_TYPE_W-1:0]    tt = cmd_head_flit[(BATCH_SIZE_W+CMD_LEN_W) +: TX_TYPE_W];
    wire [VADDR_W-1:0]      ca = cmd_head_flit[(BATCH_SIZE_W+CMD_LEN_W+TX_TYPE_W) +: VADDR_W];
    wire [BCNT_W-1:0]       bn = bs[BCNT_W-1:0];

    reg                     v;
    reg [BATCH_SIZE_W-1:0]  bs_q;
    reg [BCNT_W-1:0]        bn_q, m1_q, m2_q;
    reg [TX_TYPE_W-1:0]     tt_q;
    reg                     t0_q, last_q;
    reg [VADDR_W-1:0]       ca_q;

    assign cmd_ready    = ~v;              // accept only when empty (1-deep)
    assign d_valid      = v;
    assign d_batch_size = bs_q;
    assign d_batch_n    = bn_q;
    assign d_tx_type    = tt_q;
    assign d_is_type0   = t0_q;
    assign d_compl_addr = ca_q;
    assign d_batch_m1   = m1_q;
    assign d_batch_m2   = m2_q;
    assign d_last       = last_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) v <= 1'b0;
        else begin
            if (cmd_valid & ~v) begin      // capture head + decode
                v      <= 1'b1;
                bs_q   <= bs;
                bn_q   <= bn;
                tt_q   <= tt;
                ca_q   <= ca;
                m1_q   <= bn - 1'b1;
                m2_q   <= bn - 2'd2;
                t0_q   <= (tt == TX_TYPE_0);
                last_q <= (bn == {{(BCNT_W-1){1'b0}}, 1'b1});
            end else if (v & d_ready) begin // consumed by batch manager
                v <= 1'b0;
            end
        end
    end
endmodule
