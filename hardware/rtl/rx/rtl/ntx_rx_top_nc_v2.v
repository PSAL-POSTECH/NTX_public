// ntx_rx_top_nc_v2.v - RX integrated top (dense-ring architecture)
//
// CXL -> rx_ring -> rx_walker -> batch manager x NC -> wr_arb (2-level 8:1)
//     -> rx_deliv_engine -> mem_wr. Descriptors are per packet; the engine expands beats.
// cfg_cc_mode (static): 0 = CXL.mem (PRI reads via cxl_rx_queue, in-order fill),
// 1 = CXL.cache (NIC pre-issues WrCur, ntx_cc_rx owns the ring write port, PRI idle).
module ntx_rx_top_nc_v2 #(
    parameter NC        = 64,
    parameter FLIT_W    = 512,
    parameter BUF_ID_W  = 6,     // (unused; kept for port compatibility)
    parameter META_W    = 128,   // (unused)
    parameter PKT_LEN_W = 16,
    parameter CORE_ID_W = 6,
    parameter RETA_IDX_W= 7,
    parameter N_SLOTS   = 64,    // (unused)
    parameter OFF_W     = 5,     // (unused)
    parameter VADDR_W   = 64,
    // ring geometry
    parameter RING_WORDS= 512,   // 512 x 64 B = 32 KB
    parameter RING_AW   = 9,
    parameter REC_SLOTS = 128,
    parameter RID_W     = 7,
    parameter LCH_W     = 7,
    parameter RD_LAT    = 2
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // CXL side
    output wire                     cxl_rd_req_valid,
    input  wire                     cxl_rd_req_ready,
    output wire [RING_AW:0]         cxl_rd_req_tag,     // receive-queue slot {lap, slot}
    input  wire                     cxl_rd_resp_valid,
    input  wire [RING_AW:0]         cxl_rd_resp_tag,
    output wire                     cxl_rd_resp_ready,
    input  wire [FLIT_W-1:0]        cxl_rd_resp_data,
    input  wire                     cxl_rd_resp_meta_valid,
    input  wire [9:0]               cfg_max_inflight,

    // CXL.cache channels (D2H Req / H2D Rsp / D2H Data)
    input  wire                     cfg_cc_mode,
    input  wire [45:0]              cfg_cc_base,
    input  wire [45:0]              cfg_cc_lim,
    input  wire [19:0]              cfg_cc_T,
    input  wire                     cc_req_valid,
    output wire                     cc_req_ready,
    input  wire [45:0]              cc_req_addr,
    input  wire [11:0]              cc_req_cqid,
    output wire                     cc_rsp_valid,
    input  wire                     cc_rsp_ready,
    output wire                     cc_rsp_err,
    output wire [11:0]              cc_rsp_cqid,
    output wire [11:0]              cc_rsp_uqid,
    input  wire                     cc_data_valid,
    output wire                     cc_data_ready,
    input  wire [11:0]              cc_data_uqid,
    input  wire [FLIT_W-1:0]        cc_data_data,
    input  wire [FLIT_W/8-1:0]      cc_data_be,

    // host control plane
    input  wire                     cfg_reta_wr_en,
    input  wire [RETA_IDX_W-1:0]    cfg_reta_wr_idx,
    input  wire [CORE_ID_W-1:0]     cfg_reta_wr_data,

    // command interface (shared cmd_queue, demuxed)
    input  wire [NC-1:0]            rx_cmd_valid,
    output wire [NC-1:0]            rx_cmd_ready,
    input  wire [NC*FLIT_W-1:0]     rx_cmd_head_flat,
    input  wire [NC-1:0]            rx_data_valid,
    output wire [NC-1:0]            rx_data_ready,
    input  wire [NC*FLIT_W-1:0]     rx_data_flat,
    input  wire [NC-1:0]            rx_data_last,

    // mem side (single merged port)
    output wire                     mem_wr_valid,
    input  wire                     mem_wr_ready,
    output wire                     mem_wr_op,
    output wire [VADDR_W-1:0]       mem_wr_vaddr,
    output wire [15:0]              mem_wr_len,
    output wire [FLIT_W-1:0]        mem_wr_data,
    output wire [NC-1:0]            busy
);
    localparam DESC_W = 100;      // BM -> engine descriptor (core id travels separately)
    localparam WDW    = 34;       // walker -> BM descriptor

    // ring <-> walker / engine
    wire                  wk_rd_en;
    wire [RING_AW-1:0]    wk_rd_addr;
    wire [FLIT_W-1:0]     wk_rd_data;
    wire [RING_AW-1:0]    commit_word;
    wire                  en_rd_en;
    wire [RING_AW-1:0]    en_rd_word;
    wire [2*FLIT_W-1:0]   en_rd_win;
    wire                  rec_alloc_ok, rec_alloc, rec_alloc_done;
    wire [LCH_W-1:0]      rec_alloc_len;
    wire [RID_W-1:0]      rec_alloc_id;
    wire                  rec_done_valid;
    wire [RID_W-1:0]      rec_done_id;

    // walker -> BM
    wire [NC-1:0]         wd_valid, wd_ready;
    wire [NC*WDW-1:0]     wd_data_flat;

    // BM -> arb -> engine
    wire [NC-1:0]         c_valid, c_ready;
    wire [NC*DESC_W-1:0]  c_payload;
    wire                  a_valid, a_ready;
    wire [DESC_W-1:0]     a_payload;
    wire [5:0]            a_core;      // arbiter winner core
    wire [15:0]           a_core_oh;   // registered factored one-hot of a_core {core[5:3], core[2:0]}

    // PRI + CXL.mem receive queue. Each read's tag is its queue slot and is issued
    // only when a slot is free, so responses are always accepted. In-flight is
    // released when the slot drains into the ring (in issue order).
    // PRI issues no reads in CXL.cache mode.
    wire                  ring_room;
    wire                  pri_req_valid, rxq_room, rxq_free, rxq_out_v;
    wire [FLIT_W-1:0]     rxq_out_d;
    wire                  rd_req_ok = ~cfg_cc_mode & rxq_room;
    assign cxl_rd_req_valid  = pri_req_valid & rd_req_ok;
    assign cxl_rd_resp_ready = ~cfg_cc_mode;

    // cfg_max_inflight is a static CSR; register it so the port does not reach the
    // PRI compare -> read-issue -> receive-queue pointer path.
    reg  [9:0]            cfg_infl_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) cfg_infl_q <= 10'd0;
        else        cfg_infl_q <= cfg_max_inflight;

    // PRI valid is registered inside ntx_pri: it compares the next count against the next
    // cfg value (this register's input), so neither reaches the issue path.
    ntx_pri #(.REG_VALID(1)) u_pri (.clk(clk), .rst_n(rst_n),
        .cxl_rd_req_valid(pri_req_valid), .cxl_rd_req_ready(cxl_rd_req_ready & rd_req_ok),
        .resp_accepted(rxq_free), .cfg_max_inflight(cfg_infl_q), .cfg_max_inflight_nx(cfg_max_inflight));

    cxl_rx_queue #(.FLIT_W(FLIT_W), .AW(RING_AW)) u_rxq (
        .clk(clk), .rst_n(rst_n), .enable(~cfg_cc_mode),
        .iss_tag(cxl_rd_req_tag), .iss_room(rxq_room),
        .iss_fire(cxl_rd_req_valid & cxl_rd_req_ready),
        .rsp_valid(cxl_rd_resp_valid & ~cfg_cc_mode), .rsp_tag(cxl_rd_resp_tag), .rsp_data(cxl_rd_resp_data),
        .out_room(ring_room), .out_valid(rxq_out_v), .out_data(rxq_out_d), .slot_free(rxq_free),
        .st_rsp(), .st_drop(), .st_win_max());

    // CXL.cache receive path
    wire                  cc_gnt, cc_wr_en;
    wire [RING_AW-1:0]    cc_wr_line, cc_cf_line;
    wire [FLIT_W-1:0]     cc_wr_data;

    ntx_cc_rx #(.FLIT_W(FLIT_W), .AW(RING_AW)) u_cc (
        .clk(clk), .rst_n(rst_n),
        .cfg_cc_mode(cfg_cc_mode), .cfg_cc_base(cfg_cc_base), .cfg_cc_lim(cfg_cc_lim),
        .cfg_cc_T(cfg_cc_T),
        .d2h_req_valid(cc_req_valid), .d2h_req_ready(cc_req_ready),
        .d2h_req_addr(cc_req_addr), .d2h_req_cqid(cc_req_cqid),
        .h2d_rsp_valid(cc_rsp_valid), .h2d_rsp_ready(cc_rsp_ready), .h2d_rsp_err(cc_rsp_err),
        .h2d_rsp_cqid(cc_rsp_cqid), .h2d_rsp_uqid(cc_rsp_uqid),
        .d2h_data_valid(cc_data_valid), .d2h_data_ready(cc_data_ready),
        .d2h_data_uqid(cc_data_uqid), .d2h_data_data(cc_data_data), .d2h_data_be(cc_data_be),
        .rg_ok(ring_room), .rg_fire(cc_gnt),
        .rw_en(cc_wr_en), .rw_line(cc_wr_line), .rw_data(cc_wr_data), .cf_line(cc_cf_line),
        .st_go(), .st_err_to(), .st_err_rng(), .st_pad(), .st_drop(),
        .st_held(), .st_held_max());

    // Receive ring
    rx_ring #(.RING_WORDS(RING_WORDS), .AW(RING_AW), .FLIT_W(FLIT_W),
              .REC_SLOTS(REC_SLOTS), .RID_W(RID_W), .LCH_W(LCH_W), .RD_LAT(RD_LAT))
    u_ring (.clk(clk), .rst_n(rst_n),
        .fill_valid(rxq_out_v), .fill_ready(), .fill_data(rxq_out_d),
        .cc_mode(cfg_cc_mode), .room(ring_room), .cc_gnt(cc_gnt),
        .cc_wr_en(cc_wr_en), .cc_wr_line(cc_wr_line), .cc_wr_data(cc_wr_data), .cc_cf_line(cc_cf_line),
        .commit_word(commit_word),
        .wk_rd_en(wk_rd_en), .wk_rd_addr(wk_rd_addr), .wk_rd_data(wk_rd_data),
        .en_rd_en(en_rd_en), .en_rd_word(en_rd_word), .en_rd_win(en_rd_win),
        .rec_alloc_ok(rec_alloc_ok), .rec_alloc(rec_alloc), .rec_alloc_len(rec_alloc_len),
        .rec_alloc_done(rec_alloc_done), .rec_alloc_id(rec_alloc_id),
        .rec_done_valid(rec_done_valid), .rec_done_id(rec_done_id));

    // Record walker + RETA lookup
    rx_walker #(.NC(NC), .FLIT_W(FLIT_W), .AW(RING_AW), .RID_W(RID_W), .LCH_W(LCH_W),
                .CORE_ID_W(CORE_ID_W), .RETA_IDX_W(RETA_IDX_W), .RD_LAT(RD_LAT))
    u_walk (.clk(clk), .rst_n(rst_n),
        .wk_rd_en(wk_rd_en), .wk_rd_addr(wk_rd_addr), .wk_rd_data(wk_rd_data),
        .commit_word(commit_word),
        .rec_alloc_ok(rec_alloc_ok), .rec_alloc(rec_alloc), .rec_alloc_len(rec_alloc_len),
        .rec_alloc_done(rec_alloc_done), .rec_alloc_id(rec_alloc_id),
        .wd_valid(wd_valid), .wd_ready(wd_ready), .wd_data_flat(wd_data_flat),
        .cfg_reta_wr_en(cfg_reta_wr_en), .cfg_reta_wr_idx(cfg_reta_wr_idx),
        .cfg_reta_wr_data(cfg_reta_wr_data));

    // Per-core batch managers
    genvar c;
    generate for (c = 0; c < NC; c = c + 1) begin : g_core
        ntx_rx_batch_mgr_v3 #(.CORE_ID(c), .VADDR_W(VADDR_W), .FLIT_W(FLIT_W),
                              .WDW(WDW), .DESC_W(DESC_W))
        u_rxbm (.clk(clk), .rst_n(rst_n),
            .cmd_valid(rx_cmd_valid[c]), .cmd_ready(rx_cmd_ready[c]),
            .cmd_head_flit(rx_cmd_head_flat[c*FLIT_W +: FLIT_W]),
            .data_flit_valid(rx_data_valid[c]), .data_flit_ready(rx_data_ready[c]),
            .data_flit_data(rx_data_flat[c*FLIT_W +: FLIT_W]), .data_flit_last(rx_data_last[c]),
            .wd_valid(wd_valid[c]), .wd_ready(wd_ready[c]),
            .wd_data(wd_data_flat[c*WDW +: WDW]),
            .wr_valid(c_valid[c]), .wr_ready(c_ready[c]),
            .wr_payload(c_payload[c*DESC_W +: DESC_W]),
            .busy(busy[c]));
    end endgenerate

    // Cores converge on narrow descriptors, not 512b data. RADIX=8 with 64 cores
    // gives a 2-level registered 8:1 tree.
    wr_arb #(.N_CORES(NC), .PAYLOAD_W(DESC_W), .RADIX(8), .OH_EN(1), .OH_W(16)) u_darb (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(c_valid), .wr_ready(c_ready), .wr_op({NC{1'b1}}),
        .wr_payload_flat(c_payload),
        .mem_wr_valid(a_valid), .mem_wr_ready(a_ready), .mem_wr_op(),
        .mem_wr_payload(a_payload), .mem_wr_idx(a_core), .mem_wr_oh(a_core_oh));

    // Delivery engine
    rx_deliv_engine #(.NC(NC), .FLIT_W(FLIT_W), .AW(RING_AW), .RID_W(RID_W),
                      .VADDR_W(VADDR_W), .DESC_W(DESC_W), .RD_LAT(RD_LAT))
    u_eng (.clk(clk), .rst_n(rst_n),
        .desc_valid(a_valid), .desc_ready(a_ready), .desc_payload(a_payload),
        .desc_core(a_core), .desc_core_oh(a_core_oh),
        .en_rd_en(en_rd_en), .en_rd_word(en_rd_word), .en_rd_win(en_rd_win),
        .rec_done_valid(rec_done_valid), .rec_done_id(rec_done_id),
        .mem_wr_valid(mem_wr_valid), .mem_wr_ready(mem_wr_ready),
        .mem_wr_vaddr(mem_wr_vaddr), .mem_wr_len(mem_wr_len), .mem_wr_data(mem_wr_data));

    assign mem_wr_op = 1'b1;   // RX never reads host memory

endmodule
