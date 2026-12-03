// ntx_rx_batch_mgr_v3.v - per-core RX batch manager (control only)
//
// Parses the RX command (head flit plus data flits of eight 64-bit mbuf VAs),
// pairs each walker descriptor with the next mbuf VA and emits one descriptor
// per packet to the delivery engine, then a completion descriptor at batch end.
// Batches end on batch_size packets, exhausted mbuf VAs, or slack timer expiry.
//
// Descriptor to the engine (100 b used, upper bits of wr_payload are zero):
//   [63:0]    dest      mbuf VA (PKT) / completion VA (COMPL) / meta base (CFG)
//   [79:64]   len       {meta_seq[3:0], pkt_len[11:0]} (PKT) / packet count (COMPL)
//   [81:80]   coff      chunk offset of the record inside its first ring word
//   [90:82]   ring_word ring word index of the record start
//   [97:91]   rid       ring record id, returned by the engine to free the ring
//   [99:98]   typ       0=PKT 1=COMPL 2=CFG
module ntx_rx_batch_mgr_v3 #(
    parameter CORE_ID           = 0,
    parameter VADDR_W           = 64,
    parameter FLIT_W            = 512,
    parameter BATCH_SIZE_W      = 32,
    parameter CMD_LEN_W         = 16,
    parameter SLACK_TIMER_W     = 16,
    parameter SLACK_TIMER_INIT  = 16'hFFFF,
    parameter MAX_BUF_ADDRS     = 8,
    parameter WDW               = 34,     // walker descriptor width
    parameter DESC_W            = 107
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // command interface (shared cmd_queue, demuxed to this core)
    input  wire                  cmd_valid,
    output wire                  cmd_ready,
    input  wire [FLIT_W-1:0]     cmd_head_flit,
    input  wire                  data_flit_valid,
    output wire                  data_flit_ready,
    input  wire [FLIT_W-1:0]     data_flit_data,
    input  wire                  data_flit_last,

    // walker descriptor in
    input  wire                  wd_valid,
    output wire                  wd_ready,
    input  wire [WDW-1:0]        wd_data,      // {rid,ring_word,coff,pkt_len}

    // descriptor out (to the 8:1 tree, then the engine)
    output wire                  wr_valid,
    input  wire                  wr_ready,
    output wire [DESC_W-1:0]     wr_payload,

    output wire                  busy
);
    localparam RX_HEAD_RSVD_W = 16;
    wire [BATCH_SIZE_W-1:0] cmd_batch_size_i    = cmd_head_flit[BATCH_SIZE_W-1:0];
    wire [CMD_LEN_W-1:0]    cmd_cmd_len_i       = cmd_head_flit[BATCH_SIZE_W +: CMD_LEN_W];
    wire [VADDR_W-1:0]      cmd_compl_addr_i    = cmd_head_flit[(BATCH_SIZE_W+CMD_LEN_W+RX_HEAD_RSVD_W) +: VADDR_W];
    wire [VADDR_W-1:0]      cmd_meta_buf_addr_i = cmd_head_flit[(BATCH_SIZE_W+CMD_LEN_W+RX_HEAD_RSVD_W+VADDR_W) +: VADDR_W];

    localparam [5:0] S_IDLE   = 6'b000001,
                     S_CFG    = 6'b000010,   // hand meta base to the engine
                     S_PARSE  = 6'b000100,
                     S_RUN    = 6'b001000,   // steady state: 1 packet/cycle
                     S_COMPL  = 6'b010000,
                     S_DONE   = 6'b100000;

    // Internal batch counters are 8 bits (batch <= 128 assumed). The command
    // field stays 32 b; the narrow counters keep the pkt_count == batch_size_max
    // compare short.
    localparam BATCH_CNT_W = 8;

    reg [5:0]                state;
    reg [BATCH_CNT_W-1:0]    batch_size_max, pkt_count;
    reg [VADDR_W-1:0]        compl_addr;
    // The metadata destination is held here rather than in the engine: a BM owns
    // exactly one core, so no per-core 64:1 select is needed.
    reg [VADDR_W-1:0]        meta_buf_ptr;
    reg [VADDR_W-1:0]        buf_addrs [0:MAX_BUF_ADDRS-1];
    reg [3:0]                addr_idx, addr_count;
    reg [CMD_LEN_W-1:0]      parse_remaining;
    reg [SLACK_TIMER_W-1:0]  slack_timer;
    reg                      pkt_received_once;
    reg                      aok_r;    // registered (addr_idx <  addr_count)
    reg                      bend_r;   // registered (pkt_count == batch_size_max)

    wire slack_expired = (slack_timer == 0) && pkt_received_once;

    assign cmd_ready       = (state == S_IDLE);
    assign busy            = (state != S_IDLE);
    assign data_flit_ready = (state == S_PARSE);

    // buf_addrs load: replicated enables, (* keep *) discourages merging so each
    // 64 b register enable keeps a low fanout
    wire st_parse = (state == S_PARSE);
    (* keep *) wire ba_ld0 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld1 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld2 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld3 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld4 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld5 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld6 = st_parse & data_flit_valid;
    (* keep *) wire ba_ld7 = st_parse & data_flit_valid;

    integer bi;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (bi=0; bi<MAX_BUF_ADDRS; bi=bi+1) buf_addrs[bi] <= {VADDR_W{1'b0}};
        end else begin
            if (ba_ld0) buf_addrs[0] <= data_flit_data[1*VADDR_W-1 -: VADDR_W];
            if (ba_ld1) buf_addrs[1] <= data_flit_data[2*VADDR_W-1 -: VADDR_W];
            if (ba_ld2) buf_addrs[2] <= data_flit_data[3*VADDR_W-1 -: VADDR_W];
            if (ba_ld3) buf_addrs[3] <= data_flit_data[4*VADDR_W-1 -: VADDR_W];
            if (ba_ld4) buf_addrs[4] <= data_flit_data[5*VADDR_W-1 -: VADDR_W];
            if (ba_ld5) buf_addrs[5] <= data_flit_data[6*VADDR_W-1 -: VADDR_W];
            if (ba_ld6) buf_addrs[6] <= data_flit_data[7*VADDR_W-1 -: VADDR_W];
            if (ba_ld7) buf_addrs[7] <= data_flit_data[8*VADDR_W-1 -: VADDR_W];
        end
    end

    // Descriptor emit
    wire [15:0] wd_pkt_len   = wd_data[15:0];
    wire [1:0]  wd_coff      = wd_data[17:16];
    wire [8:0]  wd_ring_word = wd_data[26:18];
    wire [6:0]  wd_rid       = wd_data[33:27];

    // The two compares are registered so they do not reach the walker FIFO
    // counters through wd_ready. pkt_count/addr_idx/addr_count change only on
    // pkt_fire (or load), so comparing the next value there is exactly equivalent.
    wire addr_ok   = aok_r;
    wire batch_end = bend_r;

    // There is no per-group META descriptor: every descriptor costs the engine a
    // fetch cycle. The engine detects metadata group completion itself, and the
    // BM hands over the metadata base once per batch via CFG.
    wire pkt_avail = wd_valid && addr_ok && !batch_end;
    wire desc_pkt  = (state == S_RUN) && pkt_avail;
    wire desc_cfg  = (state == S_CFG);
    wire desc_cmpl = (state == S_COMPL);

    assign wr_valid = desc_pkt || desc_cfg || desc_cmpl;
    // wd_ready does not depend on wd_valid: fire = wd_valid && wd_ready is
    // unchanged and the valid->ready combinational dependency is cut.
    assign wd_ready = (state == S_RUN) && aok_r && !bend_r && wr_ready;

    // typ: 0=PKT 1=COMPL 2=CFG
    wire [1:0]  d_typ  = desc_pkt ? 2'd0 : desc_cmpl ? 2'd1 : 2'd2;   // 2 = CFG
    wire        d_flush= desc_cmpl;
    wire [VADDR_W-1:0] d_dest = desc_pkt  ? buf_addrs[addr_idx] :
                                desc_cmpl ? compl_addr : meta_buf_ptr;
    // Per-core metadata sequence, carried in the unused d_len[15:12] (pkt_len <= 1518):
    //     PKT   : d_len = {meta_seq[3:0], pkt_len[11:0]}
    //     COMPL : d_len = pkt_count
    // [1:0] is the quadrant inside the 64 B metadata group, [3:2] the ping-pong
    // line. It free-runs (not reset per batch), which requires batch_size = 0
    // (mod 4) so a group never straddles two batches.
    reg [3:0] meta_seq;
    wire [15:0] d_len  = desc_pkt  ? {meta_seq, wd_pkt_len[11:0]}
                                   : {{(16-BATCH_CNT_W){1'b0}}, pkt_count};
    wire [1:0]  d_coff = wd_coff;

    // The core id is not in the payload: the arbiter already knows it (mem_wr_idx).
    assign wr_payload = { d_typ, wd_rid, wd_ring_word, d_coff, d_len, d_dest };

    wire pkt_fire  = desc_pkt  && wr_ready;

    // FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            batch_size_max <= 0; pkt_count <= 0; meta_seq <= 4'd0;
            compl_addr <= 0; meta_buf_ptr <= 0;
            addr_idx <= 0; addr_count <= 0; parse_remaining <= 0;
            slack_timer <= 0; pkt_received_once <= 0;
            aok_r <= 1'b0; bend_r <= 1'b0;
        end else begin
            case (state)
                S_IDLE: if (cmd_valid) begin
                    batch_size_max    <= cmd_batch_size_i[BATCH_CNT_W-1:0];
                    compl_addr        <= cmd_compl_addr_i;
                    meta_buf_ptr      <= cmd_meta_buf_addr_i;
                    addr_idx          <= 0;
                    addr_count        <= 0;
                    pkt_count         <= 0;
                    aok_r             <= 1'b0;      // addr_count <= 0
                    bend_r            <= (cmd_batch_size_i[BATCH_CNT_W-1:0] == 0);
                    pkt_received_once <= 0;
                    slack_timer       <= SLACK_TIMER_INIT;
                    parse_remaining   <= cmd_cmd_len_i - 1;   // cmd_len includes head
                    state             <= S_CFG;
                end

                S_PARSE: if (data_flit_valid) begin
                    addr_idx        <= 0;
                    addr_count      <= MAX_BUF_ADDRS;
                    aok_r           <= (MAX_BUF_ADDRS > 0);   // 0 < MAX_BUF_ADDRS
                    parse_remaining <= parse_remaining - 1;
                    state           <= S_RUN;
                end

                // steady state: accept one walker descriptor and emit one engine
                // descriptor per cycle.
                S_RUN: begin
                    if (pkt_fire) begin
                        addr_idx          <= addr_idx + 1;
                        pkt_count         <= pkt_count + 1;
                        aok_r             <= ((addr_idx + 4'd1) <  addr_count);
                        bend_r            <= ((pkt_count + 1'b1) == batch_size_max);
                        meta_seq          <= meta_seq + 4'd1;   // free-running
                        pkt_received_once <= 1;
                        slack_timer       <= SLACK_TIMER_INIT;
                        if (pkt_count + 1'b1 == batch_size_max)      state <= S_COMPL;
                        else if (addr_idx + 1'b1 >= addr_count) begin
                            if (parse_remaining > 0)                 state <= S_PARSE;
                            else                                     state <= S_COMPL;
                        end
                    end else if (batch_end) begin
                        state <= S_COMPL;
                    end else if (!addr_ok) begin
                        if (parse_remaining > 0)                     state <= S_PARSE;
                        else                                         state <= S_COMPL;
                    end else if (slack_expired) begin
                        state <= S_COMPL;
                    end else if (pkt_received_once && slack_timer != 0) begin
                        slack_timer <= slack_timer - 1;
                    end
                end

                // The engine drains outstanding packets and then issues the
                // completion write. With batch_size = 0 (mod 4) no partial
                // metadata group is left at batch end.
                S_CFG: if (wr_ready) state <= S_PARSE;

                S_COMPL: if (wr_ready) state <= S_DONE;

                S_DONE: state <= S_IDLE;

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
