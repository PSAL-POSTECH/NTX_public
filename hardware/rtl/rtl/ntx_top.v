// ntx_top.v - NTX top level: RX and TX pipelines with shared command queue and memory ports
//
// RX (network -> host memory) and TX (host memory -> egress) are independent pipes.
// Host memory ports are split by operation: one shared write port (RX payload/meta/
// completion + TX completion, merged 2:1 after the 512b beat is formed) and one tagged
// read port for TX suffix fetches. RX and TX share the same command head-flit layout.
module ntx_top #(
    // Shared
    parameter FLIT_W        = 512,
    parameter VADDR_W       = 64,
    parameter BUF_ID_W      = 6,
    // RX
    parameter NC            = 1,    // number of cores
    parameter META_W        = 128,
    parameter PKT_LEN_W     = 16,
    parameter CORE_ID_W     = 6,
    parameter RETA_IDX_W    = 7,
    parameter N_SLOTS       = 64,   // packet slots
    parameter OFF_W         = 5,
    parameter RX_CMD_MAX_DATA = 8,   // 8 VA/flit   -> batch <= 64
    // TX
    parameter TX_CORE_ID    = 0,
    parameter BATCH_SIZE_W  = 32,
    parameter CMD_LEN_W     = 16,
    parameter TX_TYPE_W     = 16,
    parameter TX_PKT_BUF_ENTRIES = 64,
    parameter TX_CMD_MAX_DATA = 16,  // 4 desc/flit -> batch <= 64
    parameter TX_CMD_QUEUE   = 0,    // unused
    // TX_EGRESS=1: instantiate the egress model. 0: omit it; rd/free are tied off.
    parameter TX_EGRESS      = 1,
    // Command queue depth in data flits. type0 carries the whole payload as command
    // flits, so large type0 batches need a larger value.
    parameter integer CMD_MAXDAT = 96
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // RX network ingress (CXL.mem read req/resp)
    output wire                     cxl_rd_req_valid,
    input  wire                     cxl_rd_req_ready,
    output wire [9:0]               cxl_rd_req_tag,     // CXL.mem read tag (receive-queue slot)
    input  wire                     cxl_rd_resp_valid,
    input  wire [9:0]               cxl_rd_resp_tag,    // returned with the response, any order
    output wire                     cxl_rd_resp_ready,
    input  wire [FLIT_W-1:0]        cxl_rd_resp_data,
    input  wire                     cxl_rd_resp_meta_valid,
    input  wire [9:0]               cfg_max_inflight,

    // CXL.cache mode (cfg_cc_mode=1: RX receives on these channels instead of cxl_rd_*)
    input  wire                     cfg_cc_mode,
    input  wire [45:0]              cfg_cc_base,      // staging buffer range [base, lim), Addr[51:6]
    input  wire [45:0]              cfg_cc_lim,
    input  wire [19:0]              cfg_cc_T,         // WrCur hold timeout (cycles, 0=off)
    input  wire                     cc_req_valid,     // D2H Req (WrCur)
    output wire                     cc_req_ready,
    input  wire [45:0]              cc_req_addr,
    input  wire [11:0]              cc_req_cqid,
    output wire                     cc_rsp_valid,     // H2D Rsp (GO-WritePull / GO-ERR-WritePull)
    input  wire                     cc_rsp_ready,
    output wire                     cc_rsp_err,
    output wire [11:0]              cc_rsp_cqid,
    output wire [11:0]              cc_rsp_uqid,
    input  wire                     cc_data_valid,    // D2H Data
    output wire                     cc_data_ready,
    input  wire [11:0]              cc_data_uqid,
    input  wire [FLIT_W-1:0]        cc_data_data,
    input  wire [FLIT_W/8-1:0]      cc_data_be,

    // RX control plane
    input  wire                     cfg_reta_wr_en,
    input  wire [RETA_IDX_W-1:0]    cfg_reta_wr_idx,
    input  wire [CORE_ID_W-1:0]     cfg_reta_wr_data,
    // Unified command queue port (shared by RX and TX, one per core). The host pushes
    // a head-first flit burst terminated by in_last. Head layout:
    // BatchSz|CmdLen|TXtype|ComplAddr|MetaStart(RX)|Reserved; head[192] = is_rx
    // (1 = RX descriptor -> rx_batch_mgr, 0 = TX command -> tx_batch_mgr).
    input  wire [NC-1:0]            cq_in_valid,
    output wire [NC-1:0]            cq_in_ready,
    input  wire [NC*FLIT_W-1:0]     cq_in_data,
    input  wire [NC-1:0]            cq_in_last,

    // Host memory shared write port (RX payload/meta/compl + TX completion)
    output wire                     mem_wr_valid,
    input  wire                     mem_wr_ready,
    output wire                     mem_wr_op,
    output wire [VADDR_W-1:0]       mem_wr_vaddr,
    output wire [15:0]              mem_wr_len,
    output wire [FLIT_W-1:0]        mem_wr_data,

    // TX egress. TX commands enter through cq_in; the packet buffer is internal.
    output wire                     tx_eg_valid,
    output wire [FLIT_W-1:0]        tx_eg_data,
    output wire [BUF_ID_W-1:0]      tx_eg_pkt_id,
    output wire                     tx_eg_last,

    // Host memory read request port (TX suffix fetch), tag = {core_id, buf_id, off}
    output wire                     mem_rd_req_valid,
    input  wire                     mem_rd_req_ready,
    output wire [VADDR_W-1:0]       mem_rd_req_vaddr,
    output wire [15:0]              mem_rd_req_len,
    output wire [CORE_ID_W+BUF_ID_W+4:0] mem_rd_req_tag,
    // Host memory read response port (tagged 512b responses, any order)
    input  wire                     mem_rd_resp_valid,
    output wire                     mem_rd_resp_ready,
    input  wire [FLIT_W-1:0]        mem_rd_resp_data,
    input  wire [CORE_ID_W+BUF_ID_W+4:0] mem_rd_resp_tag,

    // Status
    output wire                     rx_busy,
    output wire                     tx_busy,
    output wire                     busy
);

    assign busy = rx_busy | tx_busy;

    // RX busy is a per-core vector; OR-reduce it.
    wire [NC-1:0] rx_busy_v;
    assign rx_busy = |rx_busy_v;

    // Shared command queue (one per core) followed by an output demux on head[192]=is_rx.
    // The queue is store-and-forward and holds the head for the whole command, so is_rx
    // stays stable while the data flits are routed.
    localparam integer CMD_RDLAT  = 2;
    wire [NC-1:0]        q_cmd_v, q_cmd_r, q_data_v, q_data_r, q_data_last;
    wire [NC*FLIT_W-1:0] q_cmd_head, q_data_d;
    wire [NC*20-1:0]     q_data_aux;     // fields precomputed by cmd_queue (TX only)
    wire [NC-1:0]        q_data_vt, q_data_vr;   // registered data valid, split by is_rx
    wire [NC-1:0]        q_data_nv;              // registered next-valid look-ahead
    wire [NC-1:0] rxc_cmd_v, rxc_cmd_r, rxc_data_v, rxc_data_r, rxc_data_last;
    wire [NC-1:0] txc_cmd_v, txc_cmd_r, txc_data_v, txc_data_r;
    genvar qc;
    generate for (qc=0; qc<NC; qc=qc+1) begin : g_cmdq
        cmd_queue #(.FLIT_W(FLIT_W), .MAX_DATA(CMD_MAXDAT), .RD_LAT(CMD_RDLAT)) u_cq (
            .clk(clk), .rst_n(rst_n),
            .in_valid(cq_in_valid[qc]), .in_ready(cq_in_ready[qc]),
            .in_data(cq_in_data[qc*FLIT_W +: FLIT_W]), .in_last(cq_in_last[qc]),
            .cmd_valid(q_cmd_v[qc]), .cmd_ready(q_cmd_r[qc]),
            .cmd_head_flit(q_cmd_head[qc*FLIT_W +: FLIT_W]),
            .data_flit_valid(q_data_v[qc]), .data_flit_ready(q_data_r[qc]),
            .data_flit_data(q_data_d[qc*FLIT_W +: FLIT_W]), .data_flit_last(q_data_last[qc]),
            .data_flit_aux(q_data_aux[qc*20 +: 20]),
            .data_flit_valid_tx(q_data_vt[qc]), .data_flit_valid_rx(q_data_vr[qc]),
            .data_flit_nv(q_data_nv[qc]));
        // Output demux (head[192]=is_rx)
        wire is_rx = q_cmd_head[qc*FLIT_W + 192];
        assign rxc_cmd_v[qc]     = q_cmd_v[qc]  &  is_rx;
        assign txc_cmd_v[qc]     = q_cmd_v[qc]  & ~is_rx;
        assign q_cmd_r[qc]       = is_rx ? rxc_cmd_r[qc]  : txc_cmd_r[qc];
        assign rxc_data_v[qc]    = q_data_vr[qc];   // == q_data_v &  is_rx (flop)
        assign txc_data_v[qc]    = q_data_vt[qc];   // == q_data_v & ~is_rx (flop)
        assign q_data_r[qc]      = is_rx ? rxc_data_r[qc] : txc_data_r[qc];
        assign rxc_data_last[qc] = q_data_last[qc];
    end endgenerate

    // RX pipeline. Its write output feeds one input of the shared write 2:1 merge below.
    wire                rxw_valid, rxw_ready, rxw_op;
    wire [VADDR_W-1:0]  rxw_vaddr; wire [15:0] rxw_len; wire [FLIT_W-1:0] rxw_data;
    ntx_rx_top_nc_v2 #(
        .NC(NC), .FLIT_W(FLIT_W), .BUF_ID_W(BUF_ID_W), .META_W(META_W),
        .PKT_LEN_W(PKT_LEN_W), .CORE_ID_W(CORE_ID_W), .RETA_IDX_W(RETA_IDX_W),
        .N_SLOTS(N_SLOTS), .OFF_W(OFF_W), .VADDR_W(VADDR_W)
    ) u_rx (
        .clk(clk), .rst_n(rst_n),
        .cxl_rd_req_valid(cxl_rd_req_valid), .cxl_rd_req_ready(cxl_rd_req_ready),
        .cxl_rd_req_tag(cxl_rd_req_tag), .cxl_rd_resp_tag(cxl_rd_resp_tag),
        .cxl_rd_resp_valid(cxl_rd_resp_valid), .cxl_rd_resp_ready(cxl_rd_resp_ready),
        .cxl_rd_resp_data(cxl_rd_resp_data), .cxl_rd_resp_meta_valid(cxl_rd_resp_meta_valid),
        .cfg_max_inflight(cfg_max_inflight),
        .cfg_cc_mode(cfg_cc_mode), .cfg_cc_base(cfg_cc_base), .cfg_cc_lim(cfg_cc_lim), .cfg_cc_T(cfg_cc_T),
        .cc_req_valid(cc_req_valid), .cc_req_ready(cc_req_ready),
        .cc_req_addr(cc_req_addr), .cc_req_cqid(cc_req_cqid),
        .cc_rsp_valid(cc_rsp_valid), .cc_rsp_ready(cc_rsp_ready), .cc_rsp_err(cc_rsp_err),
        .cc_rsp_cqid(cc_rsp_cqid), .cc_rsp_uqid(cc_rsp_uqid),
        .cc_data_valid(cc_data_valid), .cc_data_ready(cc_data_ready),
        .cc_data_uqid(cc_data_uqid), .cc_data_data(cc_data_data), .cc_data_be(cc_data_be),
        .cfg_reta_wr_en(cfg_reta_wr_en), .cfg_reta_wr_idx(cfg_reta_wr_idx),
        .cfg_reta_wr_data(cfg_reta_wr_data),
        // RX-routed command/data from the shared queue (buses shared, gated by valid)
        .rx_cmd_valid(rxc_cmd_v), .rx_cmd_ready(rxc_cmd_r), .rx_cmd_head_flat(q_cmd_head),
        .rx_data_valid(rxc_data_v), .rx_data_ready(rxc_data_r),
        .rx_data_flat(q_data_d), .rx_data_last(rxc_data_last),
        .mem_wr_valid(rxw_valid), .mem_wr_ready(rxw_ready),
        .mem_wr_op(rxw_op), .mem_wr_vaddr(rxw_vaddr),
        .mem_wr_len(rxw_len), .mem_wr_data(rxw_data),
        .busy(rx_busy_v)
    );

    // TX pipeline. Per-core batch managers are replicated; shared logic:
    //   - read arb  (u_txrd_arb) : N->1 suffix reads -> mem_rd_req, tag={core_id,buf_id,off}
    //   - compl arb (u_compl_arb): N->1 completion writes -> shared write 2:1 (with RX)
    //   - central response count engine and response write into the shared buffer
    //   - alloc/imm-write/set_ready arbiters, one shared tx_pkt_buf + tx_egress
    // Memory holds responses until ready, so late write grants are lossless.
    localparam integer TX_TAG_W  = CORE_ID_W + BUF_ID_W + 5;          // external tag {core_id,buf_id,off}
    localparam integer TX_LTAG_W = BUF_ID_W + 5;                       // batch_mgr internal tag {buf_id,off}
    // Per-core mem_req is split into read (op=0) and completion write (op=1).
    //   read  arb payload = {vaddr, tag}         -> mem_rd_req (no 512b data)
    //   compl arb payload = {vaddr, batch_size}  -> shared write 2:1 (data={0,batch})
    // batch_size fits in 7 bits since batch <= 64 (zero-extended on output).
    localparam integer BATCH_NW  = 7;
    // burst_sequencer splits reads into 64 B, so len is always 64 and is rebuilt as a
    // constant at the output instead of being carried through the arbiter.
    localparam integer TX_RD_PW  = VADDR_W + TX_TAG_W;                // read: vaddr+tag (len=64 constant)
    // Completion len is also always 64, so it is not carried either.
    localparam integer TX_CW_PW  = VADDR_W + BATCH_NW;                // compl: vaddr+batch7b (len=64 constant)

    wire [NC-1:0]           c_buf_req, c_buf_isalloc;
    wire [NC-1:0]           c_imm_req;     // core imm-write request (= c_buf_req & ~c_buf_isalloc)
    wire [NC-1:0]           c_wr_want_s;   // state-only write-want (grant re-check)
    wire [NC-1:0]           c_wr_cont;     // type0 imm-write continue look-ahead (flop)
    wire [NC-1:0]           c_is_t0;       // core's batch type (flop)
    wire [NC-1:0]           c_alloc_grant, c_imm_grant;   // core selects by its own state
    wire [NC-1:0]           c_wr_src;       // 1=response write, 0=imm (top write-stage select)
    wire [NC*BUF_ID_W-1:0]  c_wr_id, c_sr_id;
    wire [NC*5-1:0]         c_wr_off;
    wire [NC*FLIT_W-1:0]    c_imm_data;     // per-core imm 512b (cmd flit), write-stage input
    wire [NC-1:0]           c_wr_md;        // type1 header valid with this core's imm write
    wire [NC*64-1:0]        c_md;           // type1 header {Metadata, 16'b0, PktLen}
    wire [NC-1:0]           c_md_t0;        // header write is a type0 metadata-data flit
    wire [NC-1:0]           c_set_ready;
    wire [NC-1:0]           c_req_v, c_req_r, c_req_op;
    // Read / completion-write streams (per-core demux)
    wire [NC-1:0]           c_rd_v, c_rd_r, c_cw_v, c_cw_r;
    wire [NC*TX_RD_PW-1:0]  c_rd_pl;
    wire [NC*TX_CW_PW-1:0]  c_cw_pl;
    // Central response count: one remaining[] engine below, shared by all cores.
    wire [NC-1:0]           c_resp_last;                 // central->core: my slot done pulse
    wire [BUF_ID_W-1:0]     cc_resp_last_id;             // buf_id of that completion (shared, gated)
    wire [NC-1:0]           c_sfx_v, c_sfx_r;            // core->central: suffix setup req/ack
    wire [NC*BUF_ID_W-1:0]  c_sfx_id;
    wire [NC*5-1:0]         c_sfx_val;
    wire [FLIT_W-1:0]       resp_data_q;      // response skid head 512b -> central write
    wire [NC-1:0]           c_busy;
    wire [BUF_ID_W-1:0]     txb_alloc_id;      // shared free-list result (broadcast)
    wire                    txb_alloc_ack;

    genvar tc;
    generate for (tc=0; tc<NC; tc=tc+1) begin : tx_core
        localparam [CORE_ID_W-1:0] MY_CORE = tc[CORE_ID_W-1:0];
        // TX-routed command/data from the shared queue -> tx_batch_mgr (direct connection).
        wire scmd_v, scmd_r, sdata_v, sdata_r;
        wire [FLIT_W-1:0] scmd_head, sdata_d;
        assign scmd_v         = txc_cmd_v[tc];
        assign txc_cmd_r[tc]  = scmd_r;
        assign scmd_head      = q_cmd_head[tc*FLIT_W +: FLIT_W];
        assign sdata_v        = txc_data_v[tc];
        assign txc_data_r[tc] = sdata_r;
        assign sdata_d        = q_data_d[tc*FLIT_W +: FLIT_W];

        wire [VADDR_W-1:0]   mrq_vaddr; wire [15:0] mrq_len; wire [FLIT_W-1:0] mrq_data;
        wire [TX_LTAG_W-1:0] mrq_tag;
        ntx_tx_batch_mgr_top #(
            .CORE_ID(tc), .BUF_ID_W(BUF_ID_W), .VADDR_W(VADDR_W), .FLIT_W(FLIT_W),
            .META_W(META_W), .BATCH_SIZE_W(BATCH_SIZE_W), .CMD_LEN_W(CMD_LEN_W),
            .PKT_LEN_W(PKT_LEN_W), .TX_TYPE_W(TX_TYPE_W), .TX_PKT_BUF_ENTRIES(TX_PKT_BUF_ENTRIES)
        ) u_tx (
            .clk(clk), .rst_n(rst_n),
            .cmd_valid(scmd_v), .cmd_ready(scmd_r), .cmd_head_flit(scmd_head),
            .data_flit_valid(sdata_v), .data_flit_ready(sdata_r), .data_flit_data(sdata_d),
            .data_flit_aux(q_data_aux[tc*20 +: 20]),
            .tx_buf_req(c_buf_req[tc]),
            .tx_buf_alloc_grant(c_alloc_grant[tc]), .tx_buf_imm_grant(c_imm_grant[tc]),
            .tx_buf_is_alloc(c_buf_isalloc[tc]), .tx_buf_imm_req(c_imm_req[tc]), .tx_buf_wr_want_s(c_wr_want_s[tc]),
            .tx_buf_wr_cont(c_wr_cont[tc]), .tx_buf_is_t0(c_is_t0[tc]),
            .tx_buf_alloc_id(txb_alloc_id),
            .tx_buf_wr_id(c_wr_id[tc*BUF_ID_W +: BUF_ID_W]), .tx_buf_wr_offset(c_wr_off[tc*5 +: 5]),
            .tx_buf_wr_src(c_wr_src[tc]),
            .tx_buf_set_ready(c_set_ready[tc]), .tx_buf_set_ready_id(c_sr_id[tc*BUF_ID_W +: BUF_ID_W]),
            .tx_buf_wr_md(c_wr_md[tc]), .tx_buf_md(c_md[tc*64 +: 64]), .tx_buf_md_t0(c_md_t0[tc]),
            .mem_req_valid(c_req_v[tc]), .mem_req_ready(c_req_r[tc]), .mem_req_op(c_req_op[tc]),
            .mem_req_vaddr(mrq_vaddr), .mem_req_len(mrq_len), .mem_req_data(mrq_data), .mem_req_tag(mrq_tag),
            .resp_last(c_resp_last[tc]), .resp_last_id(cc_resp_last_id),
            .sfx_setup_valid(c_sfx_v[tc]), .sfx_setup_id(c_sfx_id[tc*BUF_ID_W +: BUF_ID_W]),
            .sfx_setup_val(c_sfx_val[tc*5 +: 5]), .sfx_setup_ready(c_sfx_r[tc]),
            .busy(c_busy[tc]));
        assign c_imm_data[tc*FLIT_W +: FLIT_W] = sdata_d;   // imm 512b = this core's cmd flit
        // Op demux: a core asserts either read (op=0) or compl-write (op=1) per cycle
        assign c_rd_v[tc]  = c_req_v[tc] & ~c_req_op[tc];    // read  -> read arb
        assign c_cw_v[tc]  = c_req_v[tc] &  c_req_op[tc];    // compl -> compl arb (-> shared write)
        assign c_req_r[tc] = c_req_op[tc] ? c_cw_r[tc] : c_rd_r[tc];
        // READ  payload: {vaddr, tag={core_id,buf_id,off}}; tag routes the response
        assign c_rd_pl[tc*TX_RD_PW +: TX_RD_PW] = { mrq_vaddr, MY_CORE, mrq_tag };  // len dropped (=64)
        // COMPL payload: {vaddr(=compl_addr), batch_size 7b}; no tag (write, no response)
        assign c_cw_pl[tc*TX_CW_PW +: TX_CW_PW] = { mrq_vaddr, mrq_data[BATCH_NW-1:0] };  // len dropped (=64)
    end endgenerate
    assign tx_busy = |c_busy;

    // Read arb (N->1): TX suffix reads -> mem_rd_req port, payload={vaddr,tag}.
    // RADIX=8 keeps the tree at two levels for NC=64 (64->8->1).
    wire [TX_RD_PW-1:0] rd_pl_out;
    mem_rd_arb #(.N_CORES(NC), .PAYLOAD_W(TX_RD_PW), .RADIX(8)) u_txrd_arb (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(c_rd_v), .wr_ready(c_rd_r), .wr_op({NC{1'b0}}), .wr_payload_flat(c_rd_pl),
        .mem_wr_valid(mem_rd_req_valid), .mem_wr_ready(mem_rd_req_ready), .mem_wr_op(/*read*/),
        .mem_wr_payload(rd_pl_out));
    assign mem_rd_req_vaddr = rd_pl_out[TX_RD_PW-1 -: VADDR_W];
    assign mem_rd_req_len   = 16'd64;                         // suffix read = 64 B constant
    assign mem_rd_req_tag   = rd_pl_out[TX_TAG_W-1:0];

    // Completion arb (N->1): TX completion writes -> one input of the shared write 2:1.
    // payload={vaddr(=compl_addr), batch 7b}.
    wire [TX_CW_PW-1:0] cw_pl_out;
    wire                cw_valid, cw_ready;
    wr_arb #(.N_CORES(NC), .PAYLOAD_W(TX_CW_PW), .RADIX(8)) u_compl_arb (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(c_cw_v), .wr_ready(c_cw_r), .wr_op({NC{1'b1}}), .wr_payload_flat(c_cw_pl),
        .mem_wr_valid(cw_valid), .mem_wr_ready(cw_ready), .mem_wr_op(/*write*/),
        .mem_wr_payload(cw_pl_out));
    wire [VADDR_W-1:0] cw_vaddr = cw_pl_out[TX_CW_PW-1 -: VADDR_W];
    wire [15:0]        cw_len   = 16'd64;   // completion len is always 64
    // Completion data = {0, batch_size}: 7 bits zero-extended to 512b
    wire [FLIT_W-1:0]  cw_data  = {{(FLIT_W-BATCH_NW){1'b0}}, cw_pl_out[BATCH_NW-1:0]};

    // RX write skid (2-deep): decouples readout backpressure from the merge arbitration.
    // rxw_ready depends only on "slot free" (+1 cycle latency, throughput unchanged).
    reg  [FLIT_W-1:0]  rw_data [0:1];
    reg  [VADDR_W-1:0] rw_vaddr[0:1];
    reg                rw_op   [0:1];
    // RX write length is carried: the delivery engine emits short beats (a packet's
    // partial tail, e.g. 46 B for 1518 B, and a partial metadata group on flush).
    reg  [15:0]        rw_len  [0:1];
    reg  [1:0]         rw_head, rw_tail;
    wire rw_empty = (rw_head == rw_tail);
    wire rw_full  = (rw_head[0] == rw_tail[0]) && (rw_head[1] != rw_tail[1]);
    assign rxw_ready = !rw_full;                                   // slot free, independent of arbitration
    wire rw_push = rxw_valid && !rw_full;
    wire               rxwq_valid = !rw_empty;
    // The 512b data select uses replicated copies (rep_ff) of rw_head[0], 32 bits per
    // copy, to split its high fanout (generated below).
    wire [FLIT_W-1:0]  rxwq_data;
    wire [VADDR_W-1:0] rxwq_vaddr = rw_vaddr[rw_head[0]];
    wire               rxwq_op    = rw_op   [rw_head[0]];
    wire [15:0]        rxwq_len   = rw_len  [rw_head[0]];

    // Shared write port 2:1 fair merge: RX write (post-skid) + TX completion.
    // wr_rr toggles on every accept, so the two sides alternate when both are valid.
    reg wr_rr;
    wire wm_both   = rxwq_valid & cw_valid;
    wire wm_pick_cw = cw_valid & (~rxwq_valid | (wm_both & wr_rr));  // compl wins this cycle
    wire wm_pick_rx = rxwq_valid & ~wm_pick_cw;
    assign mem_wr_valid = rxwq_valid | cw_valid;
    assign mem_wr_op    = wm_pick_cw ? 1'b1     : rxwq_op;
    assign mem_wr_vaddr = wm_pick_cw ? cw_vaddr : rxwq_vaddr;
    assign mem_wr_len   = wm_pick_cw ? cw_len   : rxwq_len;         // RX may emit partial beats
    assign mem_wr_data  = wm_pick_cw ? cw_data  : rxwq_data;
    wire rxwq_ready = wm_pick_rx & mem_wr_ready;                    // skid pop = RX accepted this cycle
    assign cw_ready = wm_pick_cw & mem_wr_ready;
    wire rw_pop = rxwq_valid && rxwq_ready;
    localparam integer WREP = 16, WSL = FLIT_W / WREP;
    wire rw_h0_nx = rw_pop ? ~rw_head[0] : rw_head[0];
    genvar grw;
    generate for (grw = 0; grw < WREP; grw = grw + 1) begin : g_rw_rep
        wire h0_r;
        rep_ff u_rep (.clk(clk), .rst_n(rst_n), .d(rw_h0_nx), .q(h0_r));
        assign rxwq_data[grw*WSL +: WSL] = h0_r ? rw_data[1][grw*WSL +: WSL] : rw_data[0][grw*WSL +: WSL];
    end endgenerate
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                            wr_rr <= 1'b0;
        else if (mem_wr_valid & mem_wr_ready)  wr_rr <= ~wr_rr;   // alternate on every accept (no starvation)
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rw_head <= 2'd0; rw_tail <= 2'd0; end
        else begin
            if (rw_push) begin
                rw_data [rw_tail[0]] <= rxw_data;
                rw_vaddr[rw_tail[0]] <= rxw_vaddr;
                rw_op   [rw_tail[0]] <= rxw_op;
                rw_len  [rw_tail[0]] <= rxw_len;
                rw_tail <= rw_tail + 1'b1;
            end
            if (rw_pop) rw_head <= rw_head + 1'b1;
        end
    end

    // Response skid (2-deep FIFO). The 512b response write is handled centrally here,
    // independent of the core FSMs; the tag's buf_id drives the central count engine.
    reg  [FLIT_W-1:0]   rs_data [0:1];
    reg  [TX_TAG_W-1:0] rs_tag  [0:1];
    reg  [1:0]          rs_head, rs_tail;
    wire rs_empty = (rs_head == rs_tail);
    wire rs_full  = (rs_head[0] == rs_tail[0]) && (rs_head[1] != rs_tail[1]);
    assign mem_rd_resp_ready = !rs_full;                       // slot free (tag-independent)
    wire rs_push = mem_rd_resp_valid && !rs_full;

    wire                 rs_ov    = !rs_empty;
    wire [TX_TAG_W-1:0]  rs_otag  = rs_tag [rs_head[0]];
    wire [CORE_ID_W-1:0] rs_ocore = rs_otag[TX_TAG_W-1 -: CORE_ID_W];    // target core
    wire [BUF_ID_W-1:0]  rs_obuf  = rs_otag[TX_LTAG_W-1 -: BUF_ID_W];    // target slot (buf_id)
    wire [4:0]           rs_ooff  = rs_otag[4:0];                        // offset
    // The 512b data select uses replicated copies of rs_head[0] (generated below)

    // Central count engine: one remaining[] array for all slots.
    // Response stream (skid pop, <=1/cycle) -> s2 registered one-hot read -> s3 decrement
    // and last check. Setups are accepted 1/cycle via an arbiter (remaining[id]=val).
    // On the last flit, a 1-bit done pulse goes to the owning core (c_resp_last).
    localparam integer ARB_LW = (NC <= 1) ? 1 : $clog2(NC);   // registered arb index width (count/imm/alloc)
    localparam integer CENT = TX_PKT_BUF_ENTRIES;
    reg [4:0] cc_rem    [0:CENT-1];
    reg [4:0] cc_rem_m1 [0:CENT-1];
    reg       cc_is1    [0:CENT-1];

    // Suffix setup accept with a registered grant. Cores issue the burst read only after
    // the grant (sfx_setup_ready), so the extra cycle is harmless.
    wire [NC-1:0] sfx_gnt;
    wire          sfx_gnt_any;
    rr_arb #(.N(NC), .LW(ARB_LW), .RR(0)) u_sfx_arb (   // sparse setup -> fixed priority
        .clk(clk), .rst_n(rst_n), .req(c_sfx_v), .gnt(sfx_gnt), .gnt_any(sfx_gnt_any));
    assign c_sfx_r = sfx_gnt;
    // Select sfx id/val with a one-hot (grant) AND-OR, log depth.
    wire                 sfx_sel_v   = sfx_gnt_any;
    reg  [BUF_ID_W-1:0]  sfx_sel_id;
    reg  [4:0]           sfx_sel_val;
    integer sfc;
    always @* begin
        sfx_sel_id  = {BUF_ID_W{1'b0}};
        sfx_sel_val = 5'd0;
        for (sfc = 0; sfc < NC; sfc = sfc + 1) begin
            sfx_sel_id  = sfx_sel_id  | ({BUF_ID_W{sfx_gnt[sfc]}} & c_sfx_id [sfc*BUF_ID_W +: BUF_ID_W]);
            sfx_sel_val = sfx_sel_val | ({5{sfx_gnt[sfc]}}        & c_sfx_val[sfc*5 +: 5]);
        end
    end
    // Register the setup mux output to separate the core->mux path from the cc_rem write.
    // Setup arrives well before responses, so the extra cycle is harmless.
    reg                  sfx_sel_v_r; reg [BUF_ID_W-1:0] sfx_sel_id_r; reg [4:0] sfx_sel_val_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sfx_sel_v_r <= 1'b0;
        else begin
            sfx_sel_v_r   <= sfx_sel_v;
            sfx_sel_id_r  <= sfx_sel_id;
            sfx_sel_val_r <= sfx_sel_val;
        end
    end

    // s2/s3 pipeline
    reg                  cc_s2_v; reg [BUF_ID_W-1:0] cc_s2_buf; reg [CORE_ID_W-1:0] cc_s2_core;
    reg [CENT-1:0]       cc_s2_sel;
    reg                  cc_s3_v; reg [BUF_ID_W-1:0] cc_s3_buf;
    reg [4:0]            cc_s3_rem, cc_s3_rem_m1;
    // c_resp_last is a registered per-core flag that drives the core directly. The done
    // condition is merged with the core one-hot in s2, so no per-core compare remains.
    reg [NC-1:0]         cc_s3_last_oh;

    reg [4:0] cc_rem_w, cc_m1_w; reg cc_is1_w; integer cj;
    always @* begin
        cc_rem_w = 5'd0; cc_m1_w = 5'd0; cc_is1_w = 1'b0;
        for (cj=0; cj<CENT; cj=cj+1) begin
            cc_rem_w = cc_rem_w | ({5{cc_s2_sel[cj]}} & cc_rem[cj]);
            cc_m1_w  = cc_m1_w  | ({5{cc_s2_sel[cj]}} & cc_rem_m1[cj]);
            cc_is1_w = cc_is1_w | (cc_s2_sel[cj] & cc_is1[cj]);
        end
    end
    wire cc_s3_dec = cc_s3_v && (cc_s3_rem != 5'd0);
    wire cc_fwd    = cc_s2_v && cc_s3_dec && (cc_s2_buf == cc_s3_buf);
    wire [4:0] cc_rem_f = cc_fwd ? cc_s3_rem_m1          : cc_rem_w;
    wire [4:0] cc_m1_f  = cc_fwd ? (cc_s3_rem_m1 - 5'd1) : cc_m1_w;
    wire       cc_is1_f = cc_fwd ? (cc_s3_rem_m1 == 5'd1): cc_is1_w;

    // Last flit -> done pulse to the owning core (1 bit per core + shared buf_id)
    genvar grl;
    generate for (grl=0; grl<NC; grl=grl+1) begin : g_resp_last
        assign c_resp_last[grl] = cc_s3_last_oh[grl];   // registered flag drives the core directly
    end endgenerate
    assign cc_resp_last_id = cc_s3_buf;

    // Alloc arb with a registered grant. The winner captures the registered alloc_id at
    // grant time; with no free slot the grant is blocked by ack and retried next cycle.
    // Grants are one-hot and masked the next cycle, so each core pops exactly once.
    // tx_buf_req = is_alloc | imm_req and the core state is one-hot, so the alloc and imm
    // wants are taken directly from is_alloc and imm_req.
    wire [NC-1:0] alloc_want = c_buf_isalloc;
    wire [NC-1:0] alloc_gnt;                                        // registered fixed-priority grant
    wire          alloc_gnt_any;                                    // = |alloc_gnt, registered together
    // Alloc requests are once per packet and naturally spaced, so fixed priority (RR=0)
    // does not starve in practice and gives a shorter arbiter path than round-robin.
    // The arbiter also registers the grant already qualified by alloc_ack (gate_nx = the
    // buffer's next alloc_ack), so the core grant comes straight from a flop.
    wire [NC-1:0] alloc_gnt_g;
    wire          txb_alloc_ack_nx;
    rr_arb #(.N(NC), .LW(ARB_LW), .RR(0), .GATED(1)) u_alloc_arb (
        .clk(clk), .rst_n(rst_n), .req(alloc_want), .gnt(alloc_gnt), .gnt_any(alloc_gnt_any),
        .gate_nx(txb_alloc_ack_nx), .gnt_g(alloc_gnt_g));
    wire          txb_alloc_req = alloc_gnt_any;                    // registered grant drives free-list pop

    // Write arb: imm-write (cores) and response-write (skid) share one buffer write port.
    // Responses write already-allocated slots, so they never block on buffer-full. The
    // response write has lowest priority; imm is rare (1 flit/packet), so it does not starve.
    wire [NC-1:0] imm_want = c_imm_req;                            // cores do imm-write only
    wire [NC-1:0] imm_gnt;                                          // registered fixed-priority (sparse imm)
    wire          imm_gnt_any;                                     // = |imm_gnt, registered together
    // imm is sparse (1 flit/packet), so fixed priority (RR=0) is used; masking the winner
    // for one cycle after grant avoids momentary starvation.
    // Burst grant: a type0 core that is writing a packet keeps the grant for the next flit
    // when both look-aheads (core: another flit of this packet after this one; command
    // queue: next flit already in the prefetch FIFO) are set. Both are flops, ANDed once,
    // and only change the winner exclusion (the grant stays registered, fixed priority
    // unchanged). Type1 imm writes are 1 flit/packet, so cont is never set for them.
    wire [NC-1:0] imm_cont = c_wr_cont & q_data_nv;
    rr_arb #(.N(NC), .LW(ARB_LW), .RR(0), .BURST(1)) u_imm_arb (
        .clk(clk), .rst_n(rst_n), .req(imm_want), .gnt(imm_gnt), .gnt_any(imm_gnt_any),
        .gate_nx(1'b0), .gnt_g(), .cont(imm_cont));
    // Re-qualify the registered grant with the state-only want of the grant cycle, so the
    // buffer write stays consistent with core state.
    wire [NC-1:0] imm_gnt_q     = imm_gnt & c_wr_want_s;
    wire          imm_gnt_any_q = |imm_gnt_q;
    // Responses write only when there is no imm write. The central count engine accepts
    // one response per cycle, so no count backpressure is needed.
    wire resp_wr_gnt = rs_ov && !imm_gnt_any_q;
    wire          txb_wr_en = (|imm_gnt_q) || resp_wr_gnt;
    // Encode imm_gnt (one-hot) to an index to binary-select the 512b mux, so imm_gnt
    // drives only the core grants and the encoder.
    wire [ARB_LW-1:0] imm_win;
    genvar mb, mk;
    generate for (mb=0; mb<ARB_LW; mb=mb+1) begin: g_immwin
        wire [NC-1:0] msel;
        for (mk=0; mk<NC; mk=mk+1) begin: g_immwbit
            if (((mk >> mb) & 1) != 0) assign msel[mk] = imm_gnt_q[mk];
            else                       assign msel[mk] = 1'b0;
        end
        assign imm_win[mb] = |msel;
    end endgenerate
    // A type0 core's command entry is {F_k[511:64], F_{k+1}[63:0]} (split-bank command
    // store); rotating it by 8 B gives the 64 B-aligned packet data, as for type1 and
    // responses. One shared 512b 2:1 select after the winner mux (wiring rotation, select =
    // winner type).
    wire imm_t0w = |(imm_gnt_q & c_is_t0);
    wire [FLIT_W-1:0] imm_sel = c_imm_data[imm_win*FLIT_W +: FLIT_W];
    reg  [BUF_ID_W-1:0] wr_id_mux; reg [4:0] wr_off_mux; reg [FLIT_W-1:0] wr_data_mux;
    always @* begin
        wr_id_mux   = c_wr_id  [imm_win*BUF_ID_W +: BUF_ID_W];    // binary-select (imm winner)
        wr_off_mux  = c_wr_off [imm_win*5 +: 5];
        wr_data_mux = imm_t0w ? {imm_sel[63:0], imm_sel[FLIT_W-1:64]} : imm_sel;   // imm 512b(cmd flit)
        if (resp_wr_gnt) begin                                    // no imm -> response write
            wr_id_mux   = rs_obuf;
            wr_off_mux  = rs_ooff;
            wr_data_mux = resp_data_q;                            // response 512b straight from skid
        end
    end
    wire rs_pop = resp_wr_gnt;    // response write pops the skid
    localparam integer SREP = 8, SSL = FLIT_W / SREP;
    wire rs_h0_nx = rs_pop ? ~rs_head[0] : rs_head[0];
    genvar grs;
    generate for (grs = 0; grs < SREP; grs = grs + 1) begin : g_rs_rep
        wire h0_r;
        rep_ff u_rep (.clk(clk), .rst_n(rst_n), .d(rs_h0_nx), .q(h0_r));
        assign resp_data_q[grs*SSL +: SSL] = h0_r ? rs_data[1][grs*SSL +: SSL] : rs_data[0][grs*SSL +: SSL];  // to central write
    end endgenerate

    // The type1 header is captured with the imm-write grant and stored per slot in the
    // egress, which prepends it when packing the packet. The egress-side copies (write
    // snoop + header) are taken one cycle after the write from registered grants and
    // id/offset; the header source (core registers) stays stable after the write.
    reg  [NC-1:0]          eg_g_q, eg_m_q;
    reg                    eg_r_q;
    reg  [BUF_ID_W-1:0]    eg_rbuf_q; reg [4:0] eg_roff_q;
    reg  [NC*BUF_ID_W-1:0] c_wr_id_q;
    reg  [NC*5-1:0]        c_wr_off_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin eg_g_q <= {NC{1'b0}}; eg_m_q <= {NC{1'b0}}; eg_r_q <= 1'b0; end
        else begin eg_g_q <= imm_gnt_q; eg_m_q <= imm_gnt_q & c_wr_md; eg_r_q <= resp_wr_gnt; end
    always @(posedge clk) begin
        c_wr_id_q <= c_wr_id; c_wr_off_q <= c_wr_off; eg_rbuf_q <= rs_obuf; eg_roff_q <= rs_ooff;
    end
    reg [BUF_ID_W-1:0] eg_wid, eg_mid; reg [4:0] eg_woff; reg [63:0] eg_mhdr; integer ei;
    always @* begin
        eg_wid = eg_r_q ? eg_rbuf_q : {BUF_ID_W{1'b0}};
        eg_woff = eg_r_q ? eg_roff_q : 5'd0;
        eg_mid = {BUF_ID_W{1'b0}}; eg_mhdr = 64'd0;
        for (ei=0; ei<NC; ei=ei+1) begin
            eg_wid  = eg_wid  | ({BUF_ID_W{eg_g_q[ei]}} & c_wr_id_q[ei*BUF_ID_W +: BUF_ID_W]);
            eg_woff = eg_woff | ({5{eg_g_q[ei]}} & c_wr_off_q[ei*5 +: 5]);
            eg_mid  = eg_mid  | ({BUF_ID_W{eg_m_q[ei]}} & c_wr_id_q[ei*BUF_ID_W +: BUF_ID_W]);
            eg_mhdr = eg_mhdr | ({64{eg_m_q[ei]}} & c_md[ei*64 +: 64]);
        end
    end
    wire                eg_wen     = (|eg_g_q) | eg_r_q;
    wire                txb_md_we  = |eg_m_q;
    wire [BUF_ID_W-1:0] txb_md_id  = eg_mid;
    // type0: the header is the first 8 B of the buffer write data; type1: the core's
    // registered header.
    wire [63:0]         txb_md_hdr = eg_mhdr;

    // Per-core grant: alloc or imm-write (response write is not a core grant).
    genvar gc;
    // Both grants are passed and the core selects by its local state (mutually exclusive),
    // avoiding a core->top->core round trip.
    generate for (gc=0; gc<NC; gc=gc+1) begin : tx_grant
        assign c_alloc_grant[gc] = alloc_gnt_g[gc];   // == alloc_gnt[gc] & txb_alloc_ack
        // The core gets the registered grant directly: every core-side use is already ANDed
        // with the core's own write-want. The top uses the re-checked imm_gnt_q for the
        // actual buffer write.
        assign c_imm_grant[gc]   = imm_gnt[gc];
    end endgenerate

    // Response skid state
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs_head <= 0; rs_tail <= 0;
        end else begin
            if (rs_push) begin
                rs_data[rs_tail[0]] <= mem_rd_resp_data;
                rs_tag [rs_tail[0]] <= mem_rd_resp_tag;
                rs_tail <= rs_tail + 1'b1;
            end
            if (rs_pop) rs_head <= rs_head + 1'b1;
        end
    end

    // Central count engine s2/s3 pipeline
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cc_s2_v <= 1'b0; cc_s2_sel <= {CENT{1'b0}};
            cc_s3_v <= 1'b0; cc_s3_last_oh <= {NC{1'b0}};
        end else begin
            cc_s2_v    <= rs_pop;                                  // consume one response
            cc_s2_buf  <= rs_obuf;
            cc_s2_core <= rs_ocore;
            cc_s2_sel  <= ({{(CENT-1){1'b0}}, 1'b1}) << rs_obuf;
            cc_s3_v      <= cc_s2_v;
            cc_s3_buf    <= cc_s2_buf;
            cc_s3_rem    <= cc_rem_f;
            cc_s3_rem_m1 <= cc_m1_f;
            cc_s3_last_oh<= {NC{cc_s2_v && cc_is1_f}}
                          & (({{(NC-1){1'b0}}, 1'b1}) << cc_s2_core);
        end
    end

    // Central remaining[] update: s3 decrement commit, setup has priority
    integer ce;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ce=0; ce<CENT; ce=ce+1) begin
                cc_rem[ce] <= 5'd0; cc_rem_m1[ce] <= 5'd0; cc_is1[ce] <= 1'b0;
            end
        end else begin
            if (cc_s3_dec) begin
                cc_rem[cc_s3_buf]    <= cc_s3_rem_m1;
                cc_rem_m1[cc_s3_buf] <= cc_s3_rem_m1 - 5'd1;
                cc_is1[cc_s3_buf]    <= (cc_s3_rem_m1 == 5'd1);
            end
            if (sfx_sel_v_r) begin                                 // setup has priority
                cc_rem[sfx_sel_id_r]    <= sfx_sel_val_r;
                cc_rem_m1[sfx_sel_id_r] <= sfx_sel_val_r - 5'd1;
                cc_is1[sfx_sel_id_r]    <= (sfx_sel_val_r == 5'd1);
            end
        end
    end

    // set_ready merge: per-core FIFO (lossless), drained one per cycle by an arbiter.
    // set_ready follows a packet's last write into the shared buffer, whose single write
    // port allows at most one completion per cycle overall, so a depth of 4 per core is
    // sufficient. Overflow is checked in simulation.
    localparam integer SRD  = 4;
    localparam integer SRAW = $clog2(SRD);
    // Per-core FIFOs are separate arrays (one generate block per core), so each read stays
    // local to the core. Each FIFO has a registered output entry (ov/oid); the drain winner
    // comes from a registered-grant arbiter and its id is an AND-OR of registered values.
    wire [NC-1:0]          srq_ov;                    // per-core output entry valid
    wire [NC*BUF_ID_W-1:0] srq_oid;                   // per-core output entry id
    wire [NC-1:0]          srq_gnt;                   // registered one-hot drain grant
    wire                   srq_gnt_any;
    genvar sc;
    generate for (sc=0; sc<NC; sc=sc+1) begin : tx_srne
        reg [BUF_ID_W-1:0] q_mem [0:SRD-1];
        reg [SRAW:0]       q_h, q_t;
        reg                ov; reg [BUF_ID_W-1:0] oid;
        // set_ready from the core is registered once before the push (order unchanged)
        reg                sr_v_q; reg [BUF_ID_W-1:0] sr_id_q;
        wire q_ne = (q_h != q_t);
        wire take = q_ne && (!ov || srq_gnt[sc]);       // refill the output entry
        assign srq_ov[sc] = ov;
        assign srq_oid[sc*BUF_ID_W +: BUF_ID_W] = oid;
        always @(posedge clk or negedge rst_n)
            if (!rst_n) sr_v_q <= 1'b0; else sr_v_q <= c_set_ready[sc];
        always @(posedge clk) sr_id_q <= c_sr_id[sc*BUF_ID_W +: BUF_ID_W];
        always @(posedge clk) if (sr_v_q) q_mem[q_t[SRAW-1:0]] <= sr_id_q;
        always @(posedge clk) if (take) oid <= q_mem[q_h[SRAW-1:0]];
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin q_h <= 0; q_t <= 0; ov <= 1'b0; end
            else begin
                if (sr_v_q) q_t <= q_t + 1'b1;                            // push (lossless)
                if (take)   q_h <= q_h + 1'b1;
                if (take)   ov  <= 1'b1;
                else if (srq_gnt[sc]) ov <= 1'b0;
            end
        end
`ifndef SYNTHESIS
        always @(posedge clk) if (rst_n && sr_v_q && ((q_t - q_h) == SRD) && !take) begin
            $display("[FAIL] set_ready FIFO overflow core %0d (depth %0d)", sc, SRD);
            $finish;
        end
`endif
    end endgenerate
    rr_arb #(.N(NC), .LW(ARB_LW), .RR(0)) u_sr_arb (
        .clk(clk), .rst_n(rst_n), .req(srq_ov), .gnt(srq_gnt), .gnt_any(srq_gnt_any));
    reg [BUF_ID_W-1:0] sr_id_mux; integer sj;
    always @* begin
        sr_id_mux = {BUF_ID_W{1'b0}};
        for (sj=0; sj<NC; sj=sj+1)
            sr_id_mux = sr_id_mux | ({BUF_ID_W{srq_gnt[sj]}} & srq_oid[sj*BUF_ID_W +: BUF_ID_W]);
    end
    wire                txb_set_ready    = srq_gnt_any;
    wire [BUF_ID_W-1:0] txb_set_ready_id = sr_id_mux;

    // Shared tx_pkt_buf + tx_egress
    wire                 txb_rd_req, txb_rd_grant, txb_free_req;
    wire [BUF_ID_W-1:0]  txb_rd_id, txb_free_id;
    wire [4:0]           txb_rd_offset;
    wire [FLIT_W-1:0]    txb_rd_data;

    tx_pkt_buf_desc #(.N_CORES(NC), .N_SLOTS(TX_PKT_BUF_ENTRIES), .BUF_ID_W(BUF_ID_W),
                      .OFF_W(OFF_W), .FLIT_W(FLIT_W)) u_txbuf (
        .clk(clk), .rst_n(rst_n),
        .alloc_req(txb_alloc_req), .alloc_ack(txb_alloc_ack), .alloc_ack_nx(txb_alloc_ack_nx), .alloc_id(txb_alloc_id),
        .wr_en(txb_wr_en), .wr_id(wr_id_mux), .wr_offset(wr_off_mux), .wr_data(wr_data_mux),
        .rd_req(txb_rd_req), .rd_grant(txb_rd_grant), .rd_id(txb_rd_id),
        .rd_offset(txb_rd_offset), .rd_data(txb_rd_data),
        .free_req(txb_free_req), .free_grant(), .free_id(txb_free_id));

    generate
    if (TX_EGRESS != 0) begin : g_egress
        tx_egress #(.N_SLOTS(TX_PKT_BUF_ENTRIES), .BUF_ID_W(BUF_ID_W), .OFF_W(OFF_W),
                    .FLIT_W(FLIT_W), .RD_LAT(2)) u_txeg (
            .clk(clk), .rst_n(rst_n),
            .wr_en(eg_wen), .wr_id(eg_wid), .wr_offset(eg_woff),
            .md_we(txb_md_we), .md_id(txb_md_id), .md_hdr(txb_md_hdr),
            .set_ready(txb_set_ready), .set_ready_id(txb_set_ready_id),
            .rd_req(txb_rd_req), .rd_grant(txb_rd_grant), .rd_id(txb_rd_id),
            .rd_offset(txb_rd_offset), .rd_data(txb_rd_data),
            .free_req(txb_free_req), .free_id(txb_free_id),
            .eg_valid(tx_eg_valid), .eg_data(tx_eg_data), .eg_pkt_id(tx_eg_pkt_id), .eg_last(tx_eg_last));
    end else begin : g_noegress
        assign txb_rd_req = 1'b0; assign txb_rd_id = 0; assign txb_rd_offset = 0;
        assign txb_free_req = 1'b0; assign txb_free_id = 0;
        assign tx_eg_valid = 1'b0; assign tx_eg_data = 0; assign tx_eg_pkt_id = 0; assign tx_eg_last = 1'b0;
    end
    endgenerate

`ifndef SYNTHESIS
    // Every re-qualified imm grant is a real write (the core fires: valid data, or the
    // header-only T1_MDO write). A burst grant must never land on an empty queue.
    always @(posedge clk) if (rst_n && ((imm_gnt_q & ~c_imm_req) != {NC{1'b0}})) begin
        $display("[FAIL] imm grant without a write (gnt_q=%h req=%h) @%0t", imm_gnt_q, c_imm_req, $time); $finish;
    end
    // Registered gated grant must equal alloc_gnt & alloc_ack
    always @(posedge clk) if (rst_n && (alloc_gnt_g !== (alloc_gnt & {NC{txb_alloc_ack}}))) begin
        $display("[FAIL] alloc_gnt_g mismatch @%0t", $time); $finish;
    end
`endif
endmodule
