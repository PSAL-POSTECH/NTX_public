// tx_pkt_buf_desc.v - TX packet buffer (1R1W SRAM) with a LIFO slot free list
//
// alloc: the batch manager claims a slot; write: single writer (responses are already
// serialized by the read arbiter); read and free: single client (TX egress).
// Read and free requests are registered and granted the next cycle; read data is
// valid RD_LAT cycles after the grant.
module tx_pkt_buf_desc #(
    parameter N_CORES  = 1,
    parameter N_SLOTS  = 32,
    parameter BUF_ID_W = 6,
    parameter OFF_W    = 5,
    parameter FLIT_W   = 512
)(
    input  wire                    clk,
    input  wire                    rst_n,

    // alloc (batch manager)
    input  wire                    alloc_req,
    output wire                    alloc_ack,
    output wire                    alloc_ack_nx,   // next-cycle value of alloc_ack (D input of ne_r)
    output wire [BUF_ID_W-1:0]     alloc_id,

    // write (single writer)
    input  wire                    wr_en,
    input  wire [BUF_ID_W-1:0]     wr_id,
    input  wire [OFF_W-1:0]        wr_offset,
    input  wire [FLIT_W-1:0]       wr_data,

    // read (single reader: egress)
    input  wire                    rd_req,
    output wire                    rd_grant,
    input  wire [BUF_ID_W-1:0]     rd_id,
    input  wire [OFF_W-1:0]        rd_offset,
    output wire [FLIT_W-1:0]       rd_data,        // valid RD_LAT cycles later

    // free (single client: egress)
    input  wire                    free_req,
    output wire                    free_grant,
    input  wire [BUF_ID_W-1:0]     free_id
);
    localparam MAX_FLITS = (1 << OFF_W);
    localparam SRAM_AW   = $clog2(N_SLOTS*MAX_FLITS);
    localparam SIDW      = $clog2(N_SLOTS);

    // free list = LIFO stack
    reg [BUF_ID_W-1:0] fstack [0:N_SLOTS-1];
    reg [SIDW:0]       fsp;      // # free (write side)
    reg [SIDW:0]       fsp_r;    // read-side copy (splits alloc_ack/id fanout)
    reg                ne_r;     // companion = (fsp_r != 0)
    reg [BUF_ID_W-1:0] alloc_id_r;
    // Next pop index (= fsp_r-2) kept in a register so alloc_id_r <= fstack[rd_ptr]
    // has no live subtract. rd_ptr tracks fsp_r by +/-1; underflow is don't-care (ne_r=0).
    reg [SIDW-1:0]     rd_ptr;
    wire [SIDW-1:0] sp0       = fsp[SIDW-1:0];
    wire [SIDW-1:0] top_idx   = (fsp   != 0) ? (sp0             - 1'b1) : {SIDW{1'b0}};
    assign alloc_ack = ne_r;
    assign alloc_id  = alloc_id_r;
    wire   alloc_fire = alloc_req & alloc_ack;

    // read: registered request, granted next cycle; address sampled at grant
    reg rd_pending;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)        rd_pending <= 1'b0;
        else if (rd_req)   rd_pending <= 1'b1;
        else if (rd_grant) rd_pending <= 1'b0;
    end
    assign rd_grant = rd_pending;
    wire rd_fire = rd_grant;

    // 1R1W SRAM (full-width writes)
    wire [SRAM_AW-1:0] sram_wr_addr = wr_id*MAX_FLITS + wr_offset;
    wire [SRAM_AW-1:0] sram_rd_addr = rd_id*MAX_FLITS + rd_offset;
    rx_pkt_sram #(.AW(SRAM_AW), .DW(FLIT_W)) u_sram (
        .clk(clk),
        .wr_en(wr_en), .wr_addr(sram_wr_addr), .wr_data(wr_data),
        .wr_wmask({(FLIT_W/128){1'b1}}),
        .rd_en(rd_fire), .rd_addr(sram_rd_addr), .rd_data(rd_data)
    );

    // free: registered pulse, granted next cycle (fire-and-forget)
    reg               free_pending;
    reg [BUF_ID_W-1:0] free_pending_id;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) free_pending <= 1'b0;
        else if (free_req) begin
            free_pending    <= 1'b1;
            free_pending_id <= free_id;
        end else if (free_grant)
            free_pending <= 1'b0;
    end
    assign free_grant = free_pending;
    wire [BUF_ID_W-1:0] g_fr_id = free_pending_id;
    wire fr_fire = free_grant;
    reg               fr_fire_q;
    reg [BUF_ID_W-1:0] g_fr_id_q;
    // Next value of alloc_ack, computed with the same case as the ne_r update below.
    assign alloc_ack_nx = ( alloc_fire & ~fr_fire_q) ? (fsp_r != {{SIDW{1'b0}}, 1'b1}) :
                          (~alloc_fire &  fr_fire_q) ? 1'b1 : ne_r;

    // free-list update: alloc = pop, free = push
    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fr_fire_q  <= 1'b0;
            g_fr_id_q  <= {BUF_ID_W{1'b0}};
            fsp        <= N_SLOTS[SIDW:0];
            fsp_r      <= N_SLOTS[SIDW:0];
            ne_r       <= 1'b1;
            alloc_id_r <= (N_SLOTS-1);
            rd_ptr     <= (N_SLOTS-2);              // = fsp_r-2
            for (k = 0; k < N_SLOTS; k = k + 1)
                fstack[k] <= k[BUF_ID_W-1:0];
        end else begin
            fr_fire_q <= fr_fire;
            g_fr_id_q <= g_fr_id;
            case ({alloc_fire, fr_fire_q})
                2'b10: begin fsp <= fsp - 1'b1; fsp_r <= fsp_r - 1'b1;
                    ne_r <= (fsp_r != {{SIDW{1'b0}}, 1'b1});
                    alloc_id_r <= fstack[rd_ptr];   // registered index (no live subtract)
                    rd_ptr     <= rd_ptr - 1'b1;     // pop
                end
                2'b01: begin
                    fstack[sp0] <= g_fr_id_q;
                    fsp <= fsp + 1'b1; fsp_r <= fsp_r + 1'b1;
                    ne_r <= 1'b1;
                    alloc_id_r <= g_fr_id_q;
                    rd_ptr     <= rd_ptr + 1'b1;     // push
                end
                2'b11: begin fstack[top_idx] <= g_fr_id_q;
                    alloc_id_r <= g_fr_id_q;
                end
                default: ;
            endcase
        end
    end
endmodule
