// tb_ntx_v2.v - end-to-end testbench for ntx_top (RX and TX)
//
// All writes share one mem_wr port, so the scoreboard recovers the owning core from the
// write address (payload/meta/completion regions per core); a write outside every core's
// region, or in the wrong core's region, is flagged. TX egress is unpacked and checked
// word by word. Scenarios are selected with plusargs (+DO_TX, +NO_RX, +SEQ, +TX0, +CC, ...).
`timescale 1ns/1ps
module tb_rx_v2_top;
    parameter integer NC        = 4;   // cores built
    parameter integer NC_USED   = 0;   // cores actually fed (0 = all NC)
    parameter integer NBATCH    = 1;
    parameter integer PER_BATCH = 8;
    parameter integer PKT_LEN   = 1518;
    // Make the NIC pause mid-record (cfg_gap only pauses between packets).
    // Exercises the ring read guard.
    parameter integer NIC_FLIT_GAP = 0;
    // Command queue: 16 KB per core = 256 data flits
    parameter integer CMD_MAXDAT = 256;
    // Host-memory read latency (cycles) of the TX read model. 0 = respond as soon as possible
    // (throughput, E5); the power run (E3) uses 10.
    parameter integer RD_LAT = 0;
    // CXL.cache mode (+CC) parameters
    parameter integer CC_SHUF   = 8;      // Data shuffle pool size
    parameter integer CC_DUP    = 0;      // inject delayed duplicate every Nth Data (0=off)
    parameter integer CC_BAD    = 0;      // out-of-range address every Nth WrCur (0=off)
    parameter integer CC_LIMIT  = 512;    // NIC pre-issue limit (= PRI limit)
    // WrCur issue-to-end <= T + slack. Slack = worst serialization of simultaneously expired
    // GOs on the NIC Data channel (limit 512) + max packet lines (24) + margin.
    parameter integer LIFE_SLACK= CC_LIMIT + 32;

    localparam FLIT_W=512, BUF_ID_W=6, META_W=128, PKT_LEN_W=16, RSS_HASH_W=16,
               CORE_ID_W=6, RETA_IDX_W=7, N_SLOTS=64, OFF_W=5, VADDR_W=64;
    localparam integer NCU          = (NC_USED == 0) ? NC : NC_USED;
    localparam integer PER_CORE     = NBATCH * PER_BATCH;
    localparam integer TOTAL_PKTS   = NCU * PER_CORE;
    // The meta chunk carries the record length in 16 B chunks (including the meta chunk).
    localparam integer LEN_CHUNKS = 1 + (PKT_LEN + 15)/16;
    localparam integer FLIT_PER_PKT = (PKT_LEN + 63) / 64;
    localparam integer MAX_SEQ      = TOTAL_PKTS;
    localparam integer DUP_WAIT     = 3000;   // wait before CC compare (covers DUP_DELAY=1500 duplicates)

    reg clk=0, rst_n=0; always #5 clk=~clk;

    // NIC model <-> top (CXL)
    wire pri_req_v, pri_req_r, nic_v, rss_r, nic_mv;
    wire [FLIT_W-1:0] nic_data;
    reg  cfg_enable; reg [1:0] cfg_len_mode; reg [15:0] cfg_len_fixed;
    reg  [1:0] cfg_hash_mode; reg [RSS_HASH_W-1:0] cfg_hash_fixed; reg [6:0] cfg_hash_ncores;
    reg  [15:0] cfg_gap; reg [31:0] cfg_max_packets; reg [9:0] max_inflight;

    // Host control
    reg cfg_reta_wr_en; reg [RETA_IDX_W-1:0] cfg_reta_wr_idx; reg [CORE_ID_W-1:0] cfg_reta_wr_data;
    reg  [NC-1:0]        cq_in_valid, cq_in_last;
    wire [NC-1:0]        cq_in_ready;
    reg  [NC*FLIT_W-1:0] cq_in_data;

    // Merged memory write port
    wire                mw_valid, mw_op;
    reg                 mw_ready;
    wire [VADDR_W-1:0]  mw_vaddr;
    wire [15:0]         mw_len;
    wire [FLIT_W-1:0]   mw_data;
    wire [NC-1:0]       busy;

    reg cc_mode;      // +CC : CXL.cache mode

    // CXL.mem response reordering (NIC answers in order; responses arrive out of order)
    //   +OOO shuffle a pool of +OOOPOOL=n responses   +OOOHOLD deliver only when the pool is full
    //   RO_DUP / RO_BAD: inject duplicate / out-of-window responses every Nth
    parameter integer RO_DUP = 0;
    parameter integer RO_BAD = 0;
    wire        nic_r, ro_v;
    wire [9:0]  pri_tag, ro_tag;
    wire [FLIT_W-1:0] ro_data;
    reg         ro_shuf, ro_hold; reg [7:0] ro_pool;
    wire        nic_rq_v, nic_rq_r;      // NIC model read-request handshake
`ifdef CXLM
    // CXL.mem transaction-layer model: host port <-> 4 channels <-> NIC front-end.
    //   +OOO/+OOOPOOL/+OOOHOLD reorder responses at the NIC front-end, before DRS issue.
    parameter integer CXL_REQ_CRD = 16, CXL_RWD_CRD = 16, CXL_DRS_CRD = 16, CXL_NDR_CRD = 16;
    parameter integer CXL_TAG_N   = 65536;
    parameter integer CXL_TMO     = 100000;            // 50 us @ 2 GHz
    wire        m2s_req_v, m2s_req_crd, m2s_rwd_v, m2s_rwd_crd, s2m_drs_v, s2m_drs_crd, s2m_ndr_v, s2m_ndr_crd;
    wire [3:0]  m2s_req_op, m2s_rwd_op, s2m_drs_op, s2m_ndr_op;
    wire [15:0] m2s_req_tg, m2s_rwd_tg, s2m_drs_tg, s2m_ndr_tg;
    wire [45:0] m2s_req_ad, m2s_rwd_ad;
    wire [FLIT_W-1:0] m2s_rwd_d, s2m_drs_d;
    wire [5:0]  m2s_rwd_pid; wire m2s_rwd_lst;
    wire        fe_tx_v, fe_tx_last; wire [FLIT_W-1:0] fe_tx_d; wire [5:0] fe_tx_pid;
    wire        tx_eg_valid_w, tx_eg_last_w; wire [FLIT_W-1:0] tx_eg_data_w; wire [5:0] tx_eg_pkt_id_w;
    cxl_host_port #(.FLIT_W(FLIT_W), .NTX_TW(10), .TXID_W(6), .TAG_N(CXL_TAG_N),
                    .REQ_CRD_MAX(CXL_REQ_CRD), .RWD_CRD_MAX(CXL_RWD_CRD),
                    .DRS_DEPTH(CXL_DRS_CRD), .NDR_DEPTH(CXL_NDR_CRD), .TMO_LIMIT(CXL_TMO)) u_hp (
        .clk(clk), .rst_n(rst_n),
        .ntx_rd_valid(pri_req_v), .ntx_rd_ready(pri_req_r), .ntx_rd_tag(pri_tag),
        .ntx_rsp_valid(ro_v), .ntx_rsp_ready(rss_r), .ntx_rsp_tag(ro_tag), .ntx_rsp_data(ro_data),
        .eg_valid(tx_eg_valid_w), .eg_data(tx_eg_data_w), .eg_pkt_id(tx_eg_pkt_id_w), .eg_last(tx_eg_last_w),
        .m2s_req_valid(m2s_req_v), .m2s_req_opcode(m2s_req_op), .m2s_req_tag(m2s_req_tg), .m2s_req_addr(m2s_req_ad),
        .m2s_req_crd_rtn(m2s_req_crd),
        .m2s_rwd_valid(m2s_rwd_v), .m2s_rwd_opcode(m2s_rwd_op), .m2s_rwd_tag(m2s_rwd_tg), .m2s_rwd_addr(m2s_rwd_ad),
        .m2s_rwd_data(m2s_rwd_d), .m2s_rwd_sb_pkt_id(m2s_rwd_pid), .m2s_rwd_sb_last(m2s_rwd_lst),
        .m2s_rwd_crd_rtn(m2s_rwd_crd),
        .s2m_drs_valid(s2m_drs_v), .s2m_drs_opcode(s2m_drs_op), .s2m_drs_tag(s2m_drs_tg), .s2m_drs_data(s2m_drs_d),
        .s2m_drs_crd_rtn(s2m_drs_crd),
        .s2m_ndr_valid(s2m_ndr_v), .s2m_ndr_opcode(s2m_ndr_op), .s2m_ndr_tag(s2m_ndr_tg), .s2m_ndr_crd_rtn(s2m_ndr_crd));
    cxl_nic_frontend #(.FLIT_W(FLIT_W), .TXID_W(6), .REQ_DEPTH(CXL_REQ_CRD), .RWD_DEPTH(CXL_RWD_CRD),
                       .DRS_CRD_MAX(CXL_DRS_CRD), .NDR_CRD_MAX(CXL_NDR_CRD), .POOL(64)) u_fe (
        .clk(clk), .rst_n(rst_n), .cfg_shuffle(ro_shuf), .cfg_hold(ro_hold), .cfg_pool(ro_pool),
        .m2s_req_valid(m2s_req_v), .m2s_req_opcode(m2s_req_op), .m2s_req_tag(m2s_req_tg), .m2s_req_addr(m2s_req_ad),
        .m2s_req_crd_rtn(m2s_req_crd),
        .m2s_rwd_valid(m2s_rwd_v), .m2s_rwd_opcode(m2s_rwd_op), .m2s_rwd_tag(m2s_rwd_tg), .m2s_rwd_addr(m2s_rwd_ad),
        .m2s_rwd_data(m2s_rwd_d), .m2s_rwd_sb_pkt_id(m2s_rwd_pid), .m2s_rwd_sb_last(m2s_rwd_lst),
        .m2s_rwd_crd_rtn(m2s_rwd_crd),
        .s2m_drs_valid(s2m_drs_v), .s2m_drs_opcode(s2m_drs_op), .s2m_drs_tag(s2m_drs_tg), .s2m_drs_data(s2m_drs_d),
        .s2m_drs_crd_rtn(s2m_drs_crd),
        .s2m_ndr_valid(s2m_ndr_v), .s2m_ndr_opcode(s2m_ndr_op), .s2m_ndr_tag(s2m_ndr_tg), .s2m_ndr_crd_rtn(s2m_ndr_crd),
        .nic_req_valid(nic_rq_v), .nic_req_ready(nic_rq_r),
        .nic_rsp_valid(nic_v), .nic_rsp_ready(nic_r), .nic_rsp_data(nic_data),
        .tx_valid(fe_tx_v), .tx_ready(1'b1), .tx_data(fe_tx_d), .tx_pkt_id(fe_tx_pid), .tx_last(fe_tx_last));
`else
    assign nic_rq_v = pri_req_v;
    assign pri_req_r = nic_rq_r;
    cxl_mem_reorder #(.FLIT_W(FLIT_W), .TW(10), .POOL(64), .DUP_EVERY(RO_DUP), .BAD_EVERY(RO_BAD)) u_ro (
        .clk(clk), .rst_n(rst_n), .cfg_shuffle(ro_shuf), .cfg_hold(ro_hold), .cfg_pool(ro_pool),
        .req_fire(pri_req_v & pri_req_r), .req_tag(pri_tag),
        .nic_valid(nic_v), .nic_ready(nic_r), .nic_data(nic_data),
        .out_valid(ro_v), .out_tag(ro_tag), .out_data(ro_data));
`endif
    integer ro_nack = 0;   // responses NTX did not accept (must stay 0)
    always @(posedge clk) if (rst_n && ro_v && !rss_r) ro_nack = ro_nack + 1;
`ifdef NIC_TO
    // CXL.mem NIC model with the PRI timeout handler.
    //   +TOT=T  timeout (cycles)   +GAPMIN/+GAPMAX  random inter-packet gap
    //   +INFL=n PRI max inflight   +TAIL=n idle cycles after RX   +EXPTO  require >= 1 PAD
    reg  [31:0] to_T, to_tail, to_slack; reg [15:0] gap_max; reg to_expect;
    wire [31:0] to_cnt, to_tailpad; wire [20:0] to_age; wire [15:0] to_held;
    fake_nic_dense_to #(.FLIT_GAP(NIC_FLIT_GAP)) u_nic (.clk(clk), .rst_n(rst_n),
        .cfg_enable(cfg_enable & ~cc_mode), .cfg_len_mode(cfg_len_mode), .cfg_len_fixed(cfg_len_fixed),
        .cfg_hash_mode(cfg_hash_mode), .cfg_hash_fixed(cfg_hash_fixed), .cfg_hash_ncores(cfg_hash_ncores),
        .cfg_gap(cfg_gap), .cfg_max_packets(cfg_max_packets),
        .cfg_max_inflight(max_inflight), .cfg_timeout_T(to_T[19:0]), .cfg_gap_max(gap_max),
        .cxl_rd_req_valid(nic_rq_v), .cxl_rd_req_ready(nic_rq_r),
        .cxl_rd_resp_valid(nic_v), .cxl_rd_resp_ready(nic_r),
        .cxl_rd_resp_data(nic_data), .cxl_rd_resp_meta_valid(nic_mv),
        .st_pkts_sent(), .st_flits_sent(), .st_credit(),
        .st_to_count(to_cnt), .st_max_age(to_age), .st_held(to_held), .st_tail_pad(to_tailpad));
`else
    fake_nic_dense #(.FLIT_GAP(NIC_FLIT_GAP)) u_nic (.clk(clk), .rst_n(rst_n),
        .cfg_enable(cfg_enable & ~cc_mode), .cfg_len_mode(cfg_len_mode), .cfg_len_fixed(cfg_len_fixed),
        .cfg_hash_mode(cfg_hash_mode), .cfg_hash_fixed(cfg_hash_fixed), .cfg_hash_ncores(cfg_hash_ncores),
        .cfg_gap(cfg_gap), .cfg_max_packets(cfg_max_packets),
        .cxl_rd_req_valid(nic_rq_v), .cxl_rd_req_ready(nic_rq_r),
        .cxl_rd_resp_valid(nic_v), .cxl_rd_resp_ready(nic_r),
        .cxl_rd_resp_data(nic_data), .cxl_rd_resp_meta_valid(nic_mv),
        .st_pkts_sent(), .st_flits_sent(), .st_credit());
`endif

    // CXL.cache NIC model (WrCur pre-issue / GO hold / issue-time timeout / reorder)
    localparam [45:0] CC_BASE = 46'h0000_0010_0000;
    localparam [45:0] CC_LIM  = CC_BASE + 46'd512;        // 512 lines = 32 KB
    reg  [31:0] cc_T, cc_burst_pkts, cc_burst_gap, cc_bgap_max;
    reg         cc_shuffle, cc_rsp_bp;
    wire        cc_req_v, cc_req_r, cc_rsp_v, cc_rsp_r, cc_rsp_err, cc_dat_v, cc_dat_r;
    wire [45:0] cc_req_addr;
    wire [11:0] cc_req_cqid, cc_rsp_cqid, cc_rsp_uqid, cc_dat_uqid;
    wire [FLIT_W-1:0]   cc_dat_data;
    wire [FLIT_W/8-1:0] cc_dat_be;
    fake_nic_cc #(.LIMIT(CC_LIMIT), .SHUF(CC_SHUF), .DUP_EVERY(CC_DUP), .BAD_EVERY(CC_BAD)) u_ccnic (
        .clk(clk), .rst_n(rst_n),
        .cfg_enable(cfg_enable & cc_mode), .cfg_len_mode(cfg_len_mode), .cfg_len_fixed(cfg_len_fixed),
        .cfg_hash_mode(cfg_hash_mode), .cfg_hash_fixed(cfg_hash_fixed), .cfg_hash_ncores(cfg_hash_ncores),
        .cfg_max_packets(cfg_max_packets), .cfg_burst_pkts(cc_burst_pkts), .cfg_burst_gap(cc_burst_gap),
        .cfg_burst_gap_max(cc_bgap_max),
        .cfg_T(cc_T), .cfg_shuffle(cc_shuffle), .cfg_rsp_bp(cc_rsp_bp),
        .cfg_base(CC_BASE), .cfg_lim(CC_LIM),
        .req_valid(cc_req_v), .req_ready(cc_req_r), .req_addr(cc_req_addr), .req_cqid(cc_req_cqid),
        .rsp_valid(cc_rsp_v), .rsp_ready(cc_rsp_r), .rsp_err(cc_rsp_err),
        .rsp_cqid(cc_rsp_cqid), .rsp_uqid(cc_rsp_uqid),
        .data_valid(cc_dat_v), .data_ready(cc_dat_r), .data_uqid(cc_dat_uqid),
        .data_data(cc_dat_data), .data_be(cc_dat_be));

    // TX side signals (TX commands enter through the unified cq_in)
    localparam integer TX_TAG_W = CORE_ID_W + BUF_ID_W + 5;   // {core_id, buf_id, off}
    wire tx_mem_req_valid; wire [VADDR_W-1:0] tx_mem_req_vaddr;   // read request (no op/data)
    wire [15:0] tx_mem_req_len; wire [TX_TAG_W-1:0] tx_mem_req_tag;
    reg  tx_mem_req_ready, tx_mem_resp_valid; reg [FLIT_W-1:0] tx_mem_resp_data; reg [TX_TAG_W-1:0] tx_mem_resp_tag;
    wire tx_mem_resp_ready;
    wire tx_eg_valid, tx_eg_last; wire [FLIT_W-1:0] tx_eg_data; wire [BUF_ID_W-1:0] tx_eg_pkt_id;
    wire rx_busy_t, tx_busy_t, busy_t;
    assign busy = {NC{rx_busy_t}};   // alias for RX scoreboard compatibility

    ntx_top
`ifndef GL_SIM
           #(.NC(NC), .FLIT_W(FLIT_W), .VADDR_W(VADDR_W), .BUF_ID_W(BUF_ID_W), .META_W(META_W),
              .PKT_LEN_W(PKT_LEN_W), .CORE_ID_W(CORE_ID_W), .RETA_IDX_W(RETA_IDX_W),
              .N_SLOTS(N_SLOTS), .OFF_W(OFF_W), .TX_EGRESS(1), .CMD_MAXDAT(CMD_MAXDAT))
`endif
             dut (
        .clk(clk), .rst_n(rst_n),
        // RX
        .cxl_rd_req_valid(pri_req_v), .cxl_rd_req_ready(pri_req_r), .cxl_rd_req_tag(pri_tag),
        .cxl_rd_resp_valid(ro_v), .cxl_rd_resp_ready(rss_r), .cxl_rd_resp_tag(ro_tag),
        .cxl_rd_resp_data(ro_data), .cxl_rd_resp_meta_valid(nic_mv),
        .cfg_max_inflight(max_inflight),
        .cfg_cc_mode(cc_mode), .cfg_cc_base(CC_BASE), .cfg_cc_lim(CC_LIM), .cfg_cc_T(cc_T[19:0]),
        .cc_req_valid(cc_req_v), .cc_req_ready(cc_req_r), .cc_req_addr(cc_req_addr), .cc_req_cqid(cc_req_cqid),
        .cc_rsp_valid(cc_rsp_v), .cc_rsp_ready(cc_rsp_r), .cc_rsp_err(cc_rsp_err),
        .cc_rsp_cqid(cc_rsp_cqid), .cc_rsp_uqid(cc_rsp_uqid),
        .cc_data_valid(cc_dat_v), .cc_data_ready(cc_dat_r), .cc_data_uqid(cc_dat_uqid),
        .cc_data_data(cc_dat_data), .cc_data_be(cc_dat_be),
        .cfg_reta_wr_en(cfg_reta_wr_en), .cfg_reta_wr_idx(cfg_reta_wr_idx), .cfg_reta_wr_data(cfg_reta_wr_data),
        // Unified command queue (shared RX+TX, routed by head[192]=is_rx)
        .cq_in_valid(cq_in_valid), .cq_in_ready(cq_in_ready),
        .cq_in_data(cq_in_data), .cq_in_last(cq_in_last),
        // Shared write port (RX payload/meta/compl + TX completion)
        .mem_wr_valid(mw_valid), .mem_wr_ready(mw_ready), .mem_wr_op(mw_op),
        .mem_wr_vaddr(mw_vaddr), .mem_wr_len(mw_len), .mem_wr_data(mw_data),
        // Read port (TX suffix fetch)
        .mem_rd_req_valid(tx_mem_req_valid), .mem_rd_req_ready(tx_mem_req_ready),
        .mem_rd_req_vaddr(tx_mem_req_vaddr), .mem_rd_req_len(tx_mem_req_len), .mem_rd_req_tag(tx_mem_req_tag),
        .mem_rd_resp_valid(tx_mem_resp_valid), .mem_rd_resp_ready(tx_mem_resp_ready),
        .mem_rd_resp_data(tx_mem_resp_data), .mem_rd_resp_tag(tx_mem_resp_tag),
        .tx_eg_valid(tx_eg_valid), .tx_eg_data(tx_eg_data), .tx_eg_pkt_id(tx_eg_pkt_id), .tx_eg_last(tx_eg_last),
        .rx_busy(rx_busy_t), .tx_busy(tx_busy_t), .busy(busy_t));

    // VCD for report_power (E3), opt-in.
    //   +VCD=<path>                                 dump the whole run
    //   +VCD=<path> +VCD_START=<cyc> +VCD_CYCLES=<n> start dumping at cycle cyc, $finish n cycles later
    //                                               (power-only run; functional PASS comes from the RTL run of E3)
    // $dumpoff/$dumpon are not used because OpenSTA read_vcd does not parse them. Instead
    // $dumpfile/$dumpvars are called at the start of the window and the run ends with the window,
    // so the whole VCD is the window. Only the DUT is dumped (read_vcd -scope tb_rx_v2_top/dut).
    reg [1023:0] tb_vcd_path;
    integer vcd_start = 0, vcd_cycles = 0, vcd_cyc = 0, vcd_dummy = 0;
    reg vcd_req = 1'b0, vcd_on = 1'b0;
    initial begin
        if ($value$plusargs("VCD=%s", tb_vcd_path)) begin
            vcd_req = 1'b1;
            vcd_dummy = $value$plusargs("VCD_START=%d",  vcd_start);
            vcd_dummy = $value$plusargs("VCD_CYCLES=%d", vcd_cycles);
            if (vcd_cycles > 0) begin
                $display("[INFO] VCD window (power-only run): start=%0d cycles=%0d scope=dut file=%0s",
                         vcd_start, vcd_cycles, tb_vcd_path);
            end else begin
                $dumpfile(tb_vcd_path);
                $dumpvars(0, dut);
                vcd_on = 1'b1;
                $display("[INFO] VCD full run: scope=dut file=%0s", tb_vcd_path);
            end
        end
    end
    always @(posedge clk) if (vcd_req && vcd_cycles > 0) begin
        vcd_cyc = vcd_cyc + 1;
        if (!vcd_on && vcd_cyc >= vcd_start) begin
            $dumpfile(tb_vcd_path);
            $dumpvars(0, dut);
            vcd_on = 1'b1;
            $display("[INFO] VCD dump start @cyc=%0d", vcd_cyc);
        end else if (vcd_on && vcd_cyc >= vcd_start + vcd_cycles) begin
            $display("[INFO] VCD window done @cyc=%0d -> $finish (power-only run)", vcd_cyc);
            $dumpflush;
            $finish;
        end
    end

`ifdef CXLM
    assign tx_eg_valid_w = tx_eg_valid; assign tx_eg_last_w = tx_eg_last;
    assign tx_eg_data_w  = tx_eg_data;  assign tx_eg_pkt_id_w = tx_eg_pkt_id;
    // End-to-end TX: every egress flit must reach the NIC TX queue once, in order, unchanged.
    reg [FLIT_W-1:0] cx_q_d [0:4095]; integer cx_q_p [0:4095]; reg cx_q_l [0:4095];
    integer cx_qh = 0, cx_qt = 0, cx_tx_bad = 0, cx_tx_ok = 0;
    always @(posedge clk) if (rst_n) begin
        if (tx_eg_valid) begin
            cx_q_d[cx_qt % 4096] = tx_eg_data; cx_q_p[cx_qt % 4096] = tx_eg_pkt_id;
            cx_q_l[cx_qt % 4096] = tx_eg_last; cx_qt = cx_qt + 1;
        end
        if (fe_tx_v) begin
            if (cx_qh >= cx_qt || fe_tx_d !== cx_q_d[cx_qh % 4096]) begin   // packed lines (data only)
                if (cx_tx_bad < 5) $display("[FAIL][CXL-TX] NIC TX flit %0d differs from egress (pkt %0d)", cx_qh, fe_tx_pid);
                cx_tx_bad = cx_tx_bad + 1;
            end else cx_tx_ok = cx_tx_ok + 1;
            cx_qh = cx_qh + 1;
        end
    end
`endif

    // Address map. Regions are separated by upper bits so they never overlap.
    function [63:0] pbase; input integer cc; pbase = 64'h0000_0001_0000_0000 + cc*64'h40_0000; endfunction
    function [63:0] cbase; input integer cc; input integer bb; cbase = 64'h0000_0002_0000_0000 + cc*64'h1_0000 + bb*64'h40; endfunction
    function [63:0] mbase; input integer cc; input integer bb; mbase = 64'h0000_0003_0000_0000 + cc*64'h10_0000 + bb*64'h1000; endfunction

    // Scoreboard: recover the core from the address
    integer cbb;
    integer errors=0, pay0_seen=0, compl_seen=0, meta_seen=0;
    // Order check: a batch's completion must arrive after all its payload/meta
    // (verifies the per-core completion barrier in rx_deliv_engine).
    integer pay_c [0:63]; integer meta_c [0:63]; integer oc;
    initial for (oc=0; oc<64; oc=oc+1) begin pay_c[oc]=0; meta_c[oc]=0; end
    integer tx_compl_seen=0;   // TX completion writes (on the shared mem_wr)
    integer body_ok=0;   // body flits passing full compare
    integer seq_seen [0:MAX_SEQ-1];

    always @(posedge clk) if (rst_n) begin : sb
        // Locals only; do not share these with other always blocks.
        integer own, foff, seqv, hashv, lenv, exp_core, exp_i, k;
        reg [63:0] exp_va;
        reg matched;
        // Full body-flit content check (every beat, not just the first).
        integer pkt_i, exp_seq;
        reg [31:0] exp_word;
        reg [FLIT_W-1:0] exp_body;
        // Meta content check
        integer moff, mbb, mg, mj, mi, mseq;
        reg [META_W-1:0] exp_q, got_q;
        // Payload check helpers: byte mask for the partial tail beat, and an explicitly
        // 8-bit chunk index (an unsized integer would widen the concatenation).
        reg [FLIT_W-1:0] vmask;
        reg [7:0]        pc8;
        if (mw_valid && mw_ready) begin
            matched = 1'b0;
            own = 0;
            // Payload. The metadata chunk is stripped, so every mbuf beat is pure payload.
            // Beat foff carries payload chunks 4*foff .. 4*foff+3 (lowest at the LSB), each
            // four copies of {seq[15:0], pc[7:0], 8'hAC}, so the address determines the beat.
            //   packet index = (va - pbase(core)) >> 12,  seq = pkt_i*NCU + core
            // Only the mw_len valid bytes of the partial tail beat are compared.
            for (k=0; k<NC; k=k+1)
                if (!matched && mw_vaddr >= pbase(k) && mw_vaddr < pbase(k)+PER_CORE*64'h1000) begin
                    matched = 1'b1; own = k;
                    foff    = (mw_vaddr & 64'hFFF) >> 6;
                    pkt_i   = (mw_vaddr - pbase(own)) >> 12;
                    exp_seq = pkt_i*NCU + own;
                    for (mj=0; mj<4; mj=mj+1) begin
                        pc8      = foff*4 + mj;
                        exp_word = {exp_seq[15:0], pc8, 8'hAC};
                        exp_body[mj*128 +: 128] = {4{exp_word}};
                    end
                    vmask = {FLIT_W{1'b0}};
                    for (mj=0; mj<64; mj=mj+1)
                        if (mj < mw_len) vmask[mj*8 +: 8] = 8'hFF;
                    if ((mw_data & vmask) !== (exp_body & vmask)) begin
                        if (errors < 8)
                            $display("[FAIL] core%0d pkt%0d(seq%0d) beat%0d len%0d data mismatch @%h\n        got=%h\n        exp=%h",
                                     own, pkt_i, exp_seq, foff, mw_len, mw_vaddr,
                                     mw_data[63:0], exp_body[63:0]);
                        errors=errors+1;
                    end else begin
                        body_ok = body_ok + 1;
                    end
                    // Arrival is counted independently of content, so a payload
                    // mismatch is reported as a failure rather than a timeout.
                    if (foff == 0) begin
                        if (exp_seq < MAX_SEQ) seq_seen[exp_seq]=seq_seen[exp_seq]+1;
                        else begin errors=errors+1;
                            $display("[FAIL] seq %0d out of range", exp_seq); end
                        pay0_seen=pay0_seen+1;
                        pay_c[own] = pay_c[own] + 1;
                    end
                    // Beat count per packet must be ceil(PKT_LEN/64)
                    if (foff >= FLIT_PER_PKT) begin
                        if (errors < 5)
                            $display("[FAIL] core%0d pkt%0d beat%0d > expected beats %0d", own, pkt_i, foff, FLIT_PER_PKT);
                        errors=errors+1;
                    end
                end
            // Meta line (512b = 4 x 128b packed): verify content, not just address.
            //   group g (in batch bb) -> packets i=bb*PER_BATCH+g*4+j land in quadrant j.
            //   each 128b meta = {0, len_chunks, seq, hash(=core), len}.
            for (k=0; k<NC; k=k+1)
                if (!matched && mw_vaddr >= mbase(k,0) && mw_vaddr < mbase(k,0)+NBATCH*64'h1000) begin
                    matched   = 1'b1;
                    meta_seen = meta_seen + 1;
                    meta_c[k] = meta_c[k] + 1;
                    moff = mw_vaddr - mbase(k,0);
                    mbb  = moff / 64'h1000;              // batch index
                    mg   = (moff % 64'h1000) / 64;       // group index within batch
                    for (mj=0; mj<4; mj=mj+1) begin
                        mi    = mbb*PER_BATCH + mg*4 + mj;         // core-local packet index
                        mseq  = mi*NCU + k;
                        exp_q = {{(META_W-72){1'b0}}, 1'b0, LEN_CHUNKS[6:0], mseq[31:0], k[15:0], PKT_LEN[15:0]};
                        got_q = mw_data[mj*META_W +: META_W];
                        if (got_q !== exp_q) begin
                            if (errors < 8) $display("[FAIL] core%0d meta bb%0d g%0d q%0d: got=%h exp=%h",
                                                      k, mbb, mg, mj, got_q, exp_q);
                            errors = errors + 1;
                        end
                    end
                end
            // Completion
            for (k=0; k<NC; k=k+1)
                if (!matched && mw_vaddr >= cbase(k,0) && mw_vaddr < cbase(k,0)+NBATCH*64'h40) begin
                    matched = 1'b1;
                    compl_seen = compl_seen + 1;
                    // Order check
                    cbb = (mw_vaddr - cbase(k,0)) / 64'h40;      // batch index
                    if (pay_c[k] < (cbb+1)*PER_BATCH) begin
                        $display("[FAIL-ORDER] core%0d batch%0d completion before payload: pay=%0d exp>=%0d",
                                 k, cbb, pay_c[k], (cbb+1)*PER_BATCH);
                        errors=errors+1;
                    end
                    if (meta_c[k] < (cbb+1)*(PER_BATCH/4)) begin
                        $display("[FAIL-ORDER] core%0d batch%0d completion before meta: meta=%0d exp>=%0d",
                                 k, cbb, meta_c[k], (cbb+1)*(PER_BATCH/4));
                        errors=errors+1;
                    end
                    if (mw_data[31:0] !== PER_BATCH) begin
                        if (errors < 5) $display("[FAIL] core%0d COMPL %0d (exp %0d)", k, mw_data[31:0], PER_BATCH);
                        errors=errors+1;
                    end
                end
            // TX completion on the shared mem_wr. TX compl_addr has [63:60]!=0
            // (type1=0x5000.., type0=0x1000..|bsz); all RX regions have [63:60]==0.
            // data[31:0]=batch_size.
            if (!matched && mw_vaddr[63:60] != 4'h0) begin
                matched = 1'b1;
                tx_compl_seen = tx_compl_seen + 1;
                if (mw_data[31:0] !== PER_BATCH[31:0]) begin   // batch_size = PER_BATCH(=TX_BATCH)
                    if (errors < 5) $display("[FAIL] TX compl data %0d (exp %0d) @%h",
                                             mw_data[31:0], PER_BATCH, mw_vaddr);
                    errors=errors+1;
                end
            end
            if (!matched) begin
                if (errors < 5) $display("[FAIL] stray mem_wr va=%h", mw_vaddr);
                errors=errors+1;
            end
        end
    end

    // Egress counter on the merged port
    integer cyc=0, pay_flits=0, first_pay=-1, last_pay=0;
    always @(posedge clk) if (rst_n) begin : egc
        integer kk;
        reg is_pay;
        cyc = cyc + 1;
        if (mw_valid && mw_ready) begin
            is_pay = 1'b0;
            for (kk=0; kk<NC; kk=kk+1)
                if (mw_vaddr >= pbase(kk) && mw_vaddr < pbase(kk)+PER_CORE*64'h1000) is_pay = 1'b1;
            if (is_pay) begin
                pay_flits = pay_flits + 1;
                if (first_pay < 0) first_pay = cyc;
                last_pay = cyc;
            end
        end
    end

    // PAD records consumed by the walker / PRI reads in CXL.cache mode
    integer wk_pad=0, pri_rd_cc=0;
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at
    always @(posedge clk) if (rst_n) begin
        if (dut.u_rx.u_walk.c_fire && dut.u_rx.u_walk.c_pad) wk_pad = wk_pad + 1;
        if (cc_mode && pri_req_v) pri_rd_cc = pri_rd_cc + 1;
    end
`endif

    // +CCMON=N : print CXL.cache path state every N cycles (+STOPAT=M ends at cycle M)
    integer ccmon_n, stop_at, mon_c=0;
    initial begin
        if (!$value$plusargs("CCMON=%d", ccmon_n)) ccmon_n = 0;
        if (!$value$plusargs("STOPAT=%d", stop_at)) stop_at = 0;
    end
    always @(posedge clk) if (rst_n) begin
        mon_c = mon_c + 1;
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at
        if (ccmon_n > 0 && (mon_c % ccmon_n) == 0)
            $display("[CCMON] c=%0d mw_r=%b used=%0d room=%b rec=%0d | alloc=%0d cf=%0d held=%0d commit=%0d wk_word=%0d pf=%0d | nic: gq=%0d out=%0d seq=%0d ci=%0d done=%b gap=%0d pl=%0d | pay=%0d compl=%0d",
                mon_c, mw_ready, dut.u_rx.u_ring.used_chunks, dut.u_rx.u_ring.room, dut.u_rx.u_ring.rec_cnt,
                dut.u_rx.u_cc.alloc_ptr, dut.u_rx.u_cc.cf_ptr, dut.u_rx.u_cc.held, dut.u_rx.u_ring.commit_word,
                dut.u_rx.u_walk.cur_word, dut.u_rx.u_walk.pf_addr,
                u_ccnic.gq_t - u_ccnic.gq_h, u_ccnic.outstanding, u_ccnic.seq, u_ccnic.cur_ci, u_ccnic.done,
                u_ccnic.gap_cnt, u_ccnic.pl_n, pay0_seen, compl_seen);
`endif
        if (stop_at > 0 && mon_c >= stop_at) $finish;
    end

    // +MWSTALL=N : block host writes for N cycles to fill the ring (hold -> induce GO-ERR)
    integer mw_stall_n;
    initial begin : mwst
        if (!$value$plusargs("MWSTALL=%d", mw_stall_n)) mw_stall_n = 0;
        if (mw_stall_n > 0) begin
            wait (cfg_enable === 1'b1);
            repeat (2000) @(posedge clk);
            @(negedge clk); mw_ready = 1'b0;
            repeat (mw_stall_n) @(posedge clk);
            @(negedge clk); mw_ready = 1'b1;
        end
    end

    // NTX-internal GO-ERR timing: accept (d2h_req_fire) -> timeout GO-ERR decision
    integer cc_acc_ts [0:4095];
    integer cc_tcyc = 0, cc_ed_n = 0, cc_ed_min = 32'h7fffffff, cc_ed_max = 0, cc_ed_early = 0;
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at
    always @(posedge clk) if (rst_n) begin : cc_ed
        integer a, te;
        cc_tcyc = cc_tcyc + 1;
        if (dut.u_rx.u_cc.d2h_req_fire) cc_acc_ts[dut.u_rx.u_cc.d2h_req_cqid] = cc_tcyc;
        if (dut.u_rx.u_cc.hd_err_to) begin
            te = (cc_T < 16) ? 16 : cc_T;
            a  = cc_tcyc - cc_acc_ts[dut.u_rx.u_cc.hd_cqid];
            cc_ed_n = cc_ed_n + 1;
            if (a < cc_ed_min) cc_ed_min = a;
            if (a > cc_ed_max) cc_ed_max = a;
            if (a < te) begin
                cc_ed_early = cc_ed_early + 1;
                if (cc_ed_early <= 3) $display("[CC] ERROR timeout GO-ERR decided %0d cycles after accept (< T=%0d) @%0t", a, te, $time);
            end
        end
    end
`endif

    // +MWLOMAX=b : random host-write stalls until RX completes (random NTX-side hold).
    // Repeats: ready for rand[0, MWHIMAX], stalled for rand[MWLOMIN, MWLOMAX].
    reg mw_rand_stop = 1'b0;
    initial begin : mwrand
        integer lo_min, lo_max, hi_max, rs, r;
        if (!$value$plusargs("MWLOMAX=%d", lo_max)) lo_max = 0;
        if (!$value$plusargs("MWLOMIN=%d", lo_min)) lo_min = 0;
        if (!$value$plusargs("MWHIMAX=%d", hi_max)) hi_max = 0;
        if (!$value$plusargs("SEED=%d", rs)) rs = 1;
        rs = rs + 7;
        if (lo_max > 0) begin
            wait (cfg_enable === 1'b1);
            while (!mw_rand_stop) begin
                r = $random(rs); r = (r < 0) ? -r : r;
                repeat (hi_max > 0 ? r % (hi_max + 1) : 0) @(posedge clk);
                @(negedge clk); mw_ready = 1'b0;
                r = $random(rs); r = (r < 0) ? -r : r;
                repeat (lo_min + r % (lo_max - lo_min + 1)) @(posedge clk);
                @(negedge clk); mw_ready = 1'b1;
            end
        end
    end

    // Per-core command feeders
    // +FAST_PUSH: the flits of one command are pushed back to back (one per cycle), so the
    // command-queue input does not limit the measurement (used by E5).
    // Without it, valid drops for one cycle after every flit.
    reg fast_push;
    initial fast_push = $test$plusargs("FAST_PUSH");
    task automatic push_flit(input integer cc, input [FLIT_W-1:0] d, input lst);
    begin
        @(negedge clk);
        cq_in_valid[cc]=1'b1; cq_in_last[cc]=lst; cq_in_data[cc*FLIT_W +: FLIT_W]=d;
        @(posedge clk);
        while (!cq_in_ready[cc]) @(posedge clk);
        if (lst || !fast_push) begin @(negedge clk); cq_in_valid[cc]=1'b0; cq_in_last[cc]=1'b0; end
    end endtask

    task automatic send_cmd(input integer cc, input integer bb);
        reg [FLIT_W-1:0] h, d;
        integer nd, j, a;
    begin
        nd = (PER_BATCH + 7) / 8;
        h = {FLIT_W{1'b0}};
        h[31:0]    = PER_BATCH[31:0];
        h[47:32]   = (nd + 1);
        h[127:64]  = cbase(cc,bb);
        h[191:128] = mbase(cc,bb);
        h[192]     = 1'b1;                  // is_rx=1 (unified queue: RX descriptor)
        push_flit(cc, h, (nd==0));
        for (j=0; j<nd; j=j+1) begin
            d = {FLIT_W{1'b0}};
            for (a=0; a<8; a=a+1)
                if (j*8+a < PER_BATCH)
                    d[a*64 +: 64] = pbase(cc) + (bb*PER_BATCH + j*8 + a)*64'h1000;
            push_flit(cc, d, (j==nd-1));
        end
    end endtask

    reg feed_go;   // unified feeder (RX+TX serialized on one cq_in port) is defined after the TX tasks

    // TX stimulus (scenario: +DO_TX / +NO_RX / +SEQ)
    //   Protocol: head_flit + per group (4 pkts) [1 META flit + np IMM flits].
    //   All packets 1518 B, imm_len=64 -> 1 imm + 23 suffix = 24 flits/pkt.
    //   Mem model: suffix read -> make_mem_data tagged response; completions go to mem_wr.
    localparam integer TX_BATCH = PER_BATCH;     // packets per command
    localparam integer TX_NCMD  = NBATCH;         // number of commands
    localparam integer TX_TOTAL_PKTS = TX_BATCH * TX_NCMD;   // per-core
    localparam integer TX_ALL_PKTS   = NCU * TX_TOTAL_PKTS;   // sum over fed cores (shared egress)
    localparam integer TX_IMM_LEN = 64;
    localparam integer TX_SUFFIX_FLITS = (PKT_LEN - TX_IMM_LEN + 63) / 64;  // 23 @1518
    localparam integer TX_FLITS_PER_PKT = 1 + TX_SUFFIX_FLITS;              // 24 (type1)

    // Type0 mode (+TX0): imm-only, no host read. Sent as metadata-data flit + extra flits.
    // pkt_size = PKT_LEN (1518 B): first flit (56 B) + 23 extra = 24 flits/pkt.
    localparam integer TX0_PKT_BYTES     = PKT_LEN;                              // 1518B
    localparam integer TX0_EXTRA         = (TX0_PKT_BYTES - 56 + 63) / 64;       // 23 @1518
    localparam integer TX0_FLITS_PER_PKT = 1 + TX0_EXTRA;                        // 24 @1518
    localparam [31:0]  TX0_PAT           = 32'h5A5A_0000;
    reg do_rx, do_tx, seq_mode, ilv_mode, tx_type0;
    // Every type0 packet carries a unique id in [511:480] of each flit, so a packet that is
    // overwritten or duplicated in the command queue is caught (identical packets hide it).
    // metadata-data (first) flit: pattern + [15:0]=pkt_len + id; egress must echo it.
    function [FLIT_W-1:0] make_type0_flit;
        input integer pkt_bytes;
        input [31:0]  id;
        begin
            make_type0_flit = {16{TX0_PAT}};
            make_type0_flit[15:0] = pkt_bytes[15:0];
            make_type0_flit[511:480] = id;
        end
    endfunction
    // extra imm flit j (j=1..TX0_EXTRA): {16{TX0_PAT + j}} + id (shared by send and check)
    function [FLIT_W-1:0] make_type0_extra;
        input integer j;
        input [31:0]  id;
        begin
            make_type0_extra = {16{TX0_PAT + j[31:0]}};
            make_type0_extra[511:480] = id;
        end
    endfunction
    // Command-size contract: a command's data flits must fit the command queue (CMD_MAXDAT).
    localparam integer CMD_MAXDAT_TB  = CMD_MAXDAT;
    localparam integer TX0_CMD_DATA   = TX_BATCH * TX0_FLITS_PER_PKT;           // type0
    localparam integer TX1_CMD_DATA   = ((TX_BATCH + 3) / 4) * 5;              // type1: META + 4 IMM per 4 pkts
    integer tx0_cmd_n [0:63];                                                  // type0 commands sent per core
    integer tx0_seen  [0:65535];                                               // egress count per packet id
    integer tx0_cur_id, tx0_id_bad;
    integer t0i;
    initial begin
        for (t0i = 0; t0i < 64; t0i = t0i + 1) tx0_cmd_n[t0i] = 0;
        for (t0i = 0; t0i < 65536; t0i = t0i + 1) tx0_seen[t0i] = 0;
        tx0_cur_id = 0; tx0_id_bad = 0;
    end
    // Expected egress flits/pkt (24 for 1518 B); shared by scoreboard and final check.
    wire [31:0] exp_fpp = tx_type0 ? TX0_FLITS_PER_PKT[31:0] : TX_FLITS_PER_PKT[31:0];
    reg tx_go, tx_stim_done;

    // Deterministic 64 B payload for a given address
    function [FLIT_W-1:0] make_mem_data;
        input [VADDR_W-1:0] addr;
        begin
            make_mem_data = {addr + 64'h0707_0707_0707_0707, addr + 64'h0606_0606_0606_0606,
                             addr + 64'h0505_0505_0505_0505, addr + 64'h0404_0404_0404_0404,
                             addr + 64'h0303_0303_0303_0303, addr + 64'h0202_0202_0202_0202,
                             addr + 64'h0101_0101_0101_0101, addr + 64'h0000_0000_0000_0000};
        end
    endfunction

    // TX mem model: suffix read -> tagged response queue. Depth scales with NC (in-flight
    // bursts expand to 64 B x N per core) and overflow is detected.
    localparam integer TXQ_N = (NC*64 < 4096) ? 4096 : NC*64;   // deep: requests keep flowing during response stalls
    reg [FLIT_W-1:0]     txq_data [0:TXQ_N-1];
    reg [TX_TAG_W-1:0]   txq_tag  [0:TXQ_N-1];
    integer txq_h, txq_t;
    integer txq_ovf, txq_occ_max;       // response-queue overflow count / max occupancy
    integer txq_rdy [0:TXQ_N-1];        // cycle at which each response may leave (RD_LAT model)
    integer htime = 0;
    integer tx_bad_len;                 // suffix requests that are not 64 B
    integer bi_t;
    integer burst_nt;
    // +TXOOO : return TX read responses out of order; each response is picked at random
    //          among the oldest +TXOOOWIN=n queued ones (default 16). TX matches them by tag.
    //          Reordering stays within one packet (same {core, buf_id}); +TXOOOXPKT also
    //          allows reordering across packets.
    reg     txooo, txooo_xpkt; integer txooo_win, txooo_seed, txooo_n, txooo_r, txooo_occ;
    reg [FLIT_W-1:0]   txooo_d; reg [TX_TAG_W-1:0] txooo_t;
    initial begin
        txooo = $test$plusargs("TXOOO");
        txooo_xpkt = $test$plusargs("TXOOOXPKT");
        if (!$value$plusargs("TXOOOWIN=%d", txooo_win)) txooo_win = 16;
        if (!$value$plusargs("SEED=%d", txooo_seed)) txooo_seed = 1;
        txooo_seed = txooo_seed + 13; txooo_n = 0;
    end
    // +TXRSPSTALLMAX=n : memory stops returning TX read responses for rand[1,n] cycles,
    //                    then runs for rand[0,+TXRSPRUNMAX=m] cycles (fills the TX packet buffer)
    reg txrsp_hold = 1'b0;
    initial begin : txrsp_stall
        integer smax, rmax, rs2, r2;
        if (!$value$plusargs("TXRSPSTALLMAX=%d", smax)) smax = 0;
        if (!$value$plusargs("TXRSPRUNMAX=%d", rmax)) rmax = 200;
        if (!$value$plusargs("SEED=%d", rs2)) rs2 = 1;
        rs2 = rs2 + 29;
        if (smax > 0) begin
            wait (tx_go === 1'b1);
            forever begin
                r2 = $random(rs2); r2 = (r2 < 0) ? -r2 : r2;
                repeat (r2 % (rmax + 1)) @(posedge clk);
                @(negedge clk); txrsp_hold = 1'b1;
                r2 = $random(rs2); r2 = (r2 < 0) ? -r2 : r2;
                repeat (1 + r2 % smax) @(posedge clk);
                @(negedge clk); txrsp_hold = 1'b0;
            end
        end
    end
    // TX packet buffer occupancy (u_txbuf.fsp = free slots)
    integer txb_full_cyc = 0, txb_wait_cyc = 0, txb_bad_alloc = 0, txb_min_free = 1 << 30;
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at
    always @(posedge clk) if (rst_n && do_tx) begin
        if (dut.u_txbuf.fsp < txb_min_free) txb_min_free = dut.u_txbuf.fsp;
        if (dut.u_txbuf.fsp == 0) txb_full_cyc = txb_full_cyc + 1;
        if (dut.u_txbuf.fsp == 0 && dut.txb_alloc_req) txb_wait_cyc = txb_wait_cyc + 1;
        if (dut.txb_alloc_req && dut.txb_alloc_ack && dut.u_txbuf.fsp_r == 0) txb_bad_alloc = txb_bad_alloc + 1;
    end
`endif
    always @(posedge clk) begin
        if (!rst_n) begin
            txq_h<=0; txq_t<=0; tx_mem_resp_valid<=0; tx_mem_resp_tag<=0; tx_mem_resp_data<=0;
            tx_bad_len<=0; txq_ovf<=0; txq_occ_max<=0;
        end else begin
            htime = htime + 1;
            // Enqueue: expand each accepted read request into burst_n 64 B responses
            if (tx_mem_req_valid && tx_mem_req_ready) begin
                if (tx_mem_req_len != 16'd64) tx_bad_len <= tx_bad_len + 1;
                burst_nt = (tx_mem_req_len + 63) / 64; if (burst_nt < 1) burst_nt = 1;
                if ((txq_t - txq_h) + burst_nt > TXQ_N) txq_ovf <= txq_ovf + 1;
                if ((txq_t - txq_h) + burst_nt > txq_occ_max) txq_occ_max <= (txq_t - txq_h) + burst_nt;
                for (bi_t=0; bi_t<burst_nt; bi_t=bi_t+1) begin
                    // keep core_id+buf_id, offset +bi (host echoes the tag)
                    txq_tag [txq_t % TXQ_N] = {tx_mem_req_tag[TX_TAG_W-1:5],
                                               (tx_mem_req_tag[4:0] + bi_t[4:0])};
                    txq_data[txq_t % TXQ_N] = make_mem_data(tx_mem_req_vaddr + bi_t*64);
                    txq_rdy [txq_t % TXQ_N] = htime + RD_LAT;
                    txq_t = txq_t + 1;
                end
            end
            // Backpressure TX read requests when the response queue is nearly full.
            tx_mem_req_ready <= ((txq_t - txq_h) < TXQ_N - 64);
            // Out of order: swap a random entry of the oldest window into the head slot
            txooo_occ = txq_t - txq_h;
            if (txooo && txooo_occ > 1 && (!tx_mem_resp_valid || tx_mem_resp_ready)) begin
                txooo_r = {$random(txooo_seed)} % ((txooo_occ < txooo_win) ? txooo_occ : txooo_win);
                if (txooo_r != 0 && (txooo_xpkt ||
                    txq_tag[(txq_h + txooo_r) % TXQ_N][TX_TAG_W-1:5] == txq_tag[txq_h % TXQ_N][TX_TAG_W-1:5])) begin
                    txooo_d = txq_data[(txq_h + txooo_r) % TXQ_N]; txooo_t = txq_tag[(txq_h + txooo_r) % TXQ_N];
                    txq_data[(txq_h + txooo_r) % TXQ_N] = txq_data[txq_h % TXQ_N];
`ifndef MUT_TXOOO_DATAONLY   // mutation: move the data but not its tag (response lands in the wrong place)
                    txq_tag [(txq_h + txooo_r) % TXQ_N] = txq_tag [txq_h % TXQ_N];
                    txq_tag [txq_h % TXQ_N] = txooo_t;
`endif
                    txq_data[txq_h % TXQ_N] = txooo_d;
                    txooo_n = txooo_n + 1;
                end
            end
            // Dequeue -> response (advance on accept, else hold)
            if (tx_mem_resp_valid && tx_mem_resp_ready) begin
                if (txq_h != txq_t && !txrsp_hold && htime >= txq_rdy[txq_h % TXQ_N]) begin
                    tx_mem_resp_tag  <= txq_tag [txq_h % TXQ_N];
                    tx_mem_resp_data <= txq_data[txq_h % TXQ_N];
                    tx_mem_resp_valid<= 1'b1; txq_h = txq_h + 1;
                end else tx_mem_resp_valid <= 1'b0;
            end else if (!tx_mem_resp_valid && (txq_h != txq_t) && !txrsp_hold && htime >= txq_rdy[txq_h % TXQ_N]) begin
                tx_mem_resp_tag  <= txq_tag [txq_h % TXQ_N];
                tx_mem_resp_data <= txq_data[txq_h % TXQ_N];
                tx_mem_resp_valid<= 1'b1; txq_h = txq_h + 1;
            end
        end
    end

    // TX egress scoreboard: unpack the packed record stream.
    // Egress emits 64 B lines of 8 B words. Records = header word ([15:0] PktLen, [63:32] meta)
    // + ceil(PktLen/8) data words, back to back. A header word with PktLen = 0 is PAD: the rest
    // of that line is skipped. Each record is checked word by word:
    //   type0: record = the command's metadata-data flit + extra flits (id in word 7 of each flit)
    //   type1: header meta = {2'b11, suffix_base[29:0]} (set by the command), data = imm pattern
    //          then suffix bytes make_mem_data(base + 64*j); base taken from the first suffix word.
    // Per-core packet order (type1) is checked using the core / index in the suffix base.
    integer tx_eg_pkts, tx_eg_flits, tx_cur_flits, tx_flit_bad;
    integer tx_first_eg, tx_last_eg;
    integer tx_data_bad, tx_imm_bad, tx_base_bad, tx_data_ok, tx_meta_bad, tx_pad_words, tx_pad_bad;
    reg [VADDR_W-1:0] tx_exp_addr, tx_base_addr;
    localparam [FLIT_W-1:0] TX_IMM_PATTERN = {16{32'hABCD_0001}};
    integer up_rw, up_R, up_len; reg up_skip; reg [31:0] up_meta; reg [31:0] up_id; reg up_base_ok;
    integer om_prev [0:63]; integer om_bad=0, om_pk=0, om_xcore=0, om_lastc=-1, omi;
    initial for (omi=0; omi<64; omi=omi+1) om_prev[omi] = -1;
    always @(posedge clk) begin : up_blk
        integer w, f, ww, oc, ok, oe, d;
        reg [63:0] wd, ex; reg [FLIT_W-1:0] fl;
        if (!rst_n) begin
            tx_eg_pkts=0; tx_eg_flits=0; tx_cur_flits=0; tx_flit_bad=0; tx_first_eg=-1; tx_last_eg=0;
            tx_data_bad=0; tx_imm_bad=0; tx_base_bad=0; tx_data_ok=0; tx_meta_bad=0; tx_pad_words=0; tx_pad_bad=0;
            up_rw=0; up_R=0; up_len=0; up_skip=0; up_base_ok=0;
        end else if (tx_eg_valid) begin
            tx_eg_flits = tx_eg_flits + 1;
            if (tx_first_eg < 0) tx_first_eg = cyc;
            tx_last_eg = cyc;
            up_skip = 0;
            for (w = 0; w < 8; w = w + 1) begin
                wd = tx_eg_data[64*w +: 64];
                if (up_skip) begin
                    tx_pad_words = tx_pad_words + 1;
                    if (wd !== 64'd0) tx_pad_bad = tx_pad_bad + 1;
                end else if (up_rw == 0) begin
                    // Header
                    up_len = wd[15:0];
                    if (up_len == 0) begin
                        up_skip = 1; tx_pad_words = tx_pad_words + 1;
                        if (wd !== 64'd0) tx_pad_bad = tx_pad_bad + 1;
                    end else begin
                        up_R = 1 + (up_len + 7) / 8; up_rw = 1; up_meta = wd[63:32]; up_base_ok = 0;
                        if (up_len != PKT_LEN) begin
                            if (tx_flit_bad < 8) $display("[FAIL] TX record PktLen %0d (exp %0d)", up_len, PKT_LEN);
                            tx_flit_bad = tx_flit_bad + 1;
                        end
                        if (tx_type0) begin
                            fl = make_type0_flit(TX0_PKT_BYTES, 0);
                            fl[31:16] = 16'd0;   // the header leaves through the metadata path, [31:16] = 0
                            if (wd !== fl[63:0]) begin
                                if (tx_data_bad < 8) $display("[FAIL] TX0 header %h", wd);
                                tx_data_bad = tx_data_bad + 1;
                            end else tx_data_ok = tx_data_ok + 1;
                        end else if (up_meta[31:30] != 2'b11) begin
                            if (tx_meta_bad < 8) $display("[FAIL] TX1 header meta %h (no 2'b11 tag)", up_meta);
                            tx_meta_bad = tx_meta_bad + 1;
                        end
                    end
                end else begin
                    // Data word d (0-based) of the record
                    d = up_rw - 1;
                    if (tx_type0) begin
                        f = up_rw / 8; ww = up_rw % 8;     // record word -> command flit / word
                        if (ww == 7 && f == 0) begin
                            up_id = wd[63:32];
                            if (up_id < TX_ALL_PKTS) tx0_seen[up_id] = tx0_seen[up_id] + 1;
                            else tx0_id_bad = tx0_id_bad + 1;
                        end
                        fl = (f == 0) ? make_type0_flit(TX0_PKT_BYTES, up_id) : make_type0_extra(f, up_id);
                        ex = fl[64*ww +: 64];
                        if (ww == 7 && f == 0) ex = wd;  // id word itself is the reference
                        if (wd !== ex) begin
                            if (tx_data_bad < 8) $display("[FAIL] TX0 record word %0d got=%h exp=%h", up_rw, wd, ex);
                            tx_data_bad = tx_data_bad + 1;
                        end else tx_data_ok = tx_data_ok + 1;
                    end else if (8*d < TX_IMM_LEN) begin
                        if (wd !== TX_IMM_PATTERN[63:0]) begin
                            if (tx_imm_bad < 8) $display("[FAIL] TX1 imm word %0d got=%h", d, wd);
                            tx_imm_bad = tx_imm_bad + 1;
                        end else tx_data_ok = tx_data_ok + 1;
                    end else begin
                        f = (8*d - TX_IMM_LEN) / 64; ww = ((8*d - TX_IMM_LEN) % 64) / 8;
                        if (f == 0 && ww == 0) begin
                            tx_base_addr = wd; up_base_ok = 1;
                            if (wd[63:60] !== 4'h1) begin
                                if (tx_base_bad < 8) $display("[FAIL] TX1 suffix base %h", wd);
                                tx_base_bad = tx_base_bad + 1;
                            end
                            if (up_meta[29:0] != wd[29:0]) begin
                                if (tx_meta_bad < 8) $display("[FAIL] TX1 header meta %h does not match suffix base %h", up_meta, wd);
                                tx_meta_bad = tx_meta_bad + 1;
                            end
                            // per-core order: base = .. + core*0x100_0000 + (q<<16) + g
                            oc = (wd[31:0] >> 24) & 255;
                            ok = ((wd[31:0] >> 16) & 255) + (wd[31:0] & 32'hFFFF);
                            if (om_prev[oc] >= 0) begin
                                oe = (om_prev[oc] + 1) % TX_BATCH;
                                if (ok != oe) begin
                                    om_bad = om_bad + 1;
                                    if (om_bad <= 5) $display("  [TX-ORD] core%0d: pkt %0d after pkt %0d (expected %0d) @%0t", oc, ok, om_prev[oc], oe, $time);
                                end
                            end
                            om_prev[oc] = ok; om_pk = om_pk + 1;
                            if (om_lastc >= 0 && oc != om_lastc) om_xcore = om_xcore + 1;
                            om_lastc = oc;
                        end
                        fl = make_mem_data(tx_base_addr + 64*f);
                        ex = fl[64*ww +: 64];
                        if (!up_base_ok || wd !== ex) begin
                            if (tx_data_bad < 8) $display("[FAIL] TX1 suffix word f%0d w%0d got=%h exp=%h", f, ww, wd, ex);
                            tx_data_bad = tx_data_bad + 1;
                        end else tx_data_ok = tx_data_ok + 1;
                    end
                    up_rw = up_rw + 1;
                    if (up_rw == up_R) begin up_rw = 0; tx_eg_pkts = tx_eg_pkts + 1; end
                end
            end
        end
    end

    // Progress monitor (deadlock diagnosis)
    integer obs_req_cnt=0, obs_resp_cnt=0, mon_cyc=0, mon_last=-1;
    integer dk;
    always @(posedge clk) if (rst_n) begin
        if (tx_mem_req_valid && tx_mem_req_ready) obs_req_cnt = obs_req_cnt + 1;
        if (tx_mem_resp_valid && tx_mem_resp_ready) obs_resp_cnt = obs_resp_cnt + 1;
    end
    always @(posedge clk) if (rst_n && do_tx) begin
        mon_cyc = mon_cyc + 1;
        if (mon_cyc % 50000 == 0) begin
            $display("[MON] cyc=%0d tx_eg_pkts=%0d (last=%0d) req=%0d resp=%0d",
                     mon_cyc, tx_eg_pkts, mon_last, obs_req_cnt, obs_resp_cnt);
            if (tx_eg_pkts == mon_last) begin
                $display("[DEADLOCK?] egress stalled @cyc=%0d (eg=%0d req=%0d resp=%0d)",
                         mon_cyc, tx_eg_pkts, obs_req_cnt, obs_resp_cnt);
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at
                $display("  resp bus: valid=%b ready=%b skid_core=%0d tag=%h",
                         tx_mem_resp_valid, tx_mem_resp_ready, dut.rs_ocore, tx_mem_resp_tag);
                $display("  c_buf_req=%b isalloc=%b  alloc_gnt=%b imm_gnt=%b  c_busy=%b",
                         dut.c_buf_req, dut.c_buf_isalloc, dut.alloc_gnt, dut.imm_gnt, dut.c_busy);
                $display("  resp_wr_gnt=%b  txq_h=%0d txq_t=%0d (%0d resp blocked)",
                         dut.resp_wr_gnt, txq_h, txq_t, txq_t-txq_h);
                $display("  [vb0] state=%b rsp_pkt_cnt=%0d batch_n=%0d wait_done2=%b req_pkt_sent=%0d",
                         dut.tx_core[0].u_tx.u_vburst4.req_state,
                         dut.tx_core[0].u_tx.u_vburst4.rsp_pkt_count,
                         dut.tx_core[0].u_tx.u_vburst4.batch_n,
                         dut.tx_core[0].u_tx.u_vburst4.wait_done2,
                         dut.tx_core[0].u_tx.u_vburst4.req_pkt_sent);
                for (dk=0; dk<64; dk=dk+1)
                    if (dut.cc_rem[dk] != 0)
                        $display("   remaining[%0d]=%0d", dk,
                                 dut.cc_rem[dk]);
`endif
                $finish;
            end
            mon_last = tx_eg_pkts;
        end
    end

    // TX type1 command driver: push head + META/IMM flits on cq_in (last on the final flit).
    // head[192]=0 (TX) falls in the upper zero region of the head.
    task automatic tx_send_command_push(input integer cc, input [31:0] bsz);
        integer g, ip, np, q, total, idx;
        reg [FLIT_W-1:0] head, mflit;
        reg [127:0] mqx; reg [63:0] sbase;
        begin
            total = 1;                                          // head
            for (g=0; g<bsz; g=g+4) begin
                np = (bsz-g >= 4) ? 4 : (bsz-g); total = total + 1 + np;   // META + np IMM
            end
            idx = 0;
            head = {{(FLIT_W-128){1'b0}}, 64'h5000_0000_0000_0000, 16'd1, 16'd0, bsz};
            idx = idx + 1; push_flit(cc, head, (idx==total));
            for (g=0; g<bsz; g=g+4) begin
                np = (bsz-g >= 4) ? 4 : (bsz-g);
                mflit = {FLIT_W{1'b0}};
                for (q=0; q<4; q=q+1) begin
                    sbase = 64'h1000_0000_0000_0000 + (cc*64'h100_0000) + (q<<16) + g;
                    mqx = {sbase, {2'b11, sbase[29:0]},          // NIC-specific metadata (checked at egress)
                           ((g+q)<bsz)?TX_IMM_LEN[15:0]:16'd0,
                           ((g+q)<bsz)?PKT_LEN[15:0]:16'd0};
                    mflit[q*128 +: 128] = mqx;
                end
                idx = idx + 1; push_flit(cc, mflit, (idx==total));            // META flit
                for (ip=0; ip<np; ip=ip+1) begin
                    idx = idx + 1; push_flit(cc, {16{32'hABCD_0001}}, (idx==total));  // IMM flit
                end
            end
        end
    endtask

    // TX type0 command (imm-only, no host read): head + metadata-data and extra flits per packet.
    // head[63:48]=0 (type0), head[192]=0 (TX).
    task automatic tx_send_command_type0_push(input integer cc, input [31:0] bsz);
        integer p, j, total, idx, pid;
        reg [FLIT_W-1:0] head;
        begin
            total = 1 + bsz*(1 + TX0_EXTRA);                    // head + per packet (1 metadata-data + extra)
            idx = 0;
            head = {FLIT_W{1'b0}};
            head[31:0]   = bsz;                                 // BatchSz
            head[47:32]  = total[15:0];                         // CmdLen (total flits)
            head[63:48]  = 16'd0;                               // TX type = 0
            head[127:64] = 64'h1000_0000_0000_0000 | bsz;       // compl_addr
            idx = idx + 1; push_flit(cc, head, (idx==total));
            for (p=0; p<bsz; p=p+1) begin
                pid = (cc * TX_NCMD + tx0_cmd_n[cc]) * TX_BATCH + p;       // unique packet id
                idx = idx + 1; push_flit(cc, make_type0_flit(TX0_PKT_BYTES, pid), (idx==total));  // metadata-data
                for (j=1; j<=TX0_EXTRA; j=j+1) begin
                    idx = idx + 1; push_flit(cc, make_type0_extra(j, pid), (idx==total));         // extra imm
                end
            end
            tx0_cmd_n[cc] = tx0_cmd_n[cc] + 1;
        end
    endtask

    // Unified feeder: per core, issue RX commands then (after tx_go) TX commands on one cq_in port.
    // RX/TX of a core share one queue (in order); different cores run in parallel.
    reg [NC-1:0] tx_core_done;
    genvar fc;
    generate for (fc=0; fc<NC; fc=fc+1) begin : g_feeder
        initial begin : fdr
            integer b, c, k, kmax;
            tx_core_done[fc] = 1'b0;
            wait (feed_go);
            if (ilv_mode && do_rx && do_tx && (fc < NCU)) begin
                // Interleave RX,TX,RX,TX... on the same core to test repeated type switching on one port.
                wait (tx_go);
                kmax = (NBATCH > TX_NCMD) ? NBATCH : TX_NCMD;
                for (k=0; k<kmax; k=k+1) begin
                    if (k < NBATCH)  send_cmd(fc, k);                       // RX
                    if (k < TX_NCMD) tx_send_command_push(fc, TX_BATCH[31:0]); // TX
                end
            end else begin
                if (do_rx && (fc < NCU))
                    for (b=0; b<NBATCH; b=b+1) send_cmd(fc, b);        // RX commands
                if (do_tx && (fc < NCU)) begin
                    wait (tx_go);                                       // concurrent: immediate, seq: after RX done
                    for (c=0; c<TX_NCMD; c=c+1)
                        if (tx_type0) tx_send_command_type0_push(fc, TX_BATCH[31:0]);
                        else          tx_send_command_push(fc, TX_BATCH[31:0]);
                end
            end
            tx_core_done[fc] = 1'b1;
        end
    end endgenerate
    always @(*) tx_stim_done = &tx_core_done;

    integer i, cr;
    initial begin
        mw_ready = 1'b1;
        tx_go=0;
        // Scenario plusargs
        do_tx   = $test$plusargs("DO_TX");
        do_rx   = !$test$plusargs("NO_RX");
        seq_mode= $test$plusargs("SEQ");
        ilv_mode= $test$plusargs("ILV");     // RX,TX,RX,TX interleave (repeated type switching on one port)
        tx_type0= $test$plusargs("TX0");     // issue TX as type0 (imm-only, no host read)
        // CXL.cache mode
        cc_mode    = $test$plusargs("CC");
        ro_shuf    = $test$plusargs("OOO");
        ro_hold    = $test$plusargs("OOOHOLD");
        if (!$value$plusargs("OOOPOOL=%d", ro_pool)) ro_pool = 1;
        cc_shuffle = $test$plusargs("SHUF");
        cc_rsp_bp  = $test$plusargs("RSPBP");
        if (!$value$plusargs("CCT=%d",   cc_T))          cc_T = 0;
        if (!$value$plusargs("BURST=%d", cc_burst_pkts)) cc_burst_pkts = 0;
        if (!$value$plusargs("BGAP=%d",  cc_burst_gap))  cc_burst_gap = 0;
        if (!$value$plusargs("BGAPMAX=%d", cc_bgap_max)) cc_bgap_max = 0;
        // TX mem response model idle
        tx_mem_req_ready=1'b1; tx_mem_resp_valid=0; tx_mem_resp_data=0; tx_mem_resp_tag=0;
        max_inflight=64; cfg_enable=0; cfg_len_mode=0; cfg_len_fixed=PKT_LEN[15:0];
        cfg_hash_mode=1; cfg_hash_fixed=0; cfg_hash_ncores=NCU[6:0];
        // +GAP : NIC pauses between packets, letting the engine catch up with writes
        //        (exercises the ring read guard).
        cfg_gap = $test$plusargs("GAP") ? 16'd12 : 16'd0;
`ifdef NIC_TO
        if (!$value$plusargs("TOT=%d", to_T)) to_T = 0;
        if ($value$plusargs("GAPMIN=%d", cfg_gap)) ;
        if (!$value$plusargs("GAPMAX=%d", gap_max)) gap_max = 0;
        if ($value$plusargs("INFL=%d", max_inflight)) ;
        if (!$value$plusargs("TAIL=%d", to_tail)) to_tail = 0;
        if (!$value$plusargs("LSLACK=%d", to_slack)) to_slack = 400;
        to_expect = $test$plusargs("EXPTO");
        $display("[SCEN-TO] CXL.mem NIC timeout: T=%0d gap=[%0d,%0d] inflight=%0d tail=%0d",
                 to_T, cfg_gap, (gap_max > cfg_gap) ? gap_max : cfg_gap, max_inflight, to_tail);
`endif
        cfg_max_packets=TOTAL_PKTS[31:0];
        cfg_reta_wr_en=0; cfg_reta_wr_idx=0; cfg_reta_wr_data=0;
        cq_in_valid=0; cq_in_last=0; cq_in_data=0; feed_go=0;
        for (i=0;i<MAX_SEQ;i=i+1) seq_seen[i]=0;

        // +NOCMDCHK skips this check (only to show what a contract violation does)
        if (do_tx && !$test$plusargs("NOCMDCHK") && (tx_type0 ? TX0_CMD_DATA : TX1_CMD_DATA) > CMD_MAXDAT_TB) begin
            $display("[CONFIG-FAIL] TX %0s command has %0d data flits > CMD_MAXDAT %0d (command-size contract; split the batch)",
                     tx_type0 ? "type0" : "type1", tx_type0 ? TX0_CMD_DATA : TX1_CMD_DATA, CMD_MAXDAT_TB);
            $finish;
        end
        if (NCU != cfg_hash_ncores) begin
            $display("[CONFIG-FAIL] cfg_hash_ncores=%0d != NCU=%0d", cfg_hash_ncores, NCU); $finish;
        end

        repeat (4) @(posedge clk); rst_n=1; repeat (2) @(posedge clk);
        for (cr=0; cr<NCU; cr=cr+1) begin
            @(negedge clk); cfg_reta_wr_en=1;
            cfg_reta_wr_idx=cr[RETA_IDX_W-1:0]; cfg_reta_wr_data=cr[CORE_ID_W-1:0];
            @(posedge clk); @(negedge clk); cfg_reta_wr_en=0;
        end
        $display("[SCEN] do_rx=%0d do_tx=%0d seq=%0d | RX %0dcmd x %0dpkt  TX %0dcmd x %0dpkt",
                 do_rx, do_tx, seq_mode, NBATCH, PER_BATCH, TX_NCMD, TX_BATCH);
        if (cc_mode)
            $display("[SCEN-CC] CXL.cache: T=%0d burst=%0d gap=%0d shuffle=%0d rsp_bp=%0d dup=%0d bad=%0d mwstall=%0d",
                     cc_T, cc_burst_pkts, cc_burst_gap, cc_shuffle, cc_rsp_bp, CC_DUP, CC_BAD, mw_stall_n);

        // Start feeder (RX commands first; TX after tx_go)
        feed_go=1;
        // RX NIC enable
        if (do_rx) begin
            repeat (20) @(posedge clk);
            @(posedge clk); cfg_enable=1;
        end
        // Start TX (now if concurrent, after RX if sequential)
        if (do_tx && !(seq_mode && do_rx)) tx_go=1;

        // Wait for RX completion
        if (do_rx) begin : rx_wait
            integer g, rx_lim; g=0;
            if (!$value$plusargs("RXLIM=%d", rx_lim)) rx_lim = 3000000;
            while ((pay0_seen < TOTAL_PKTS || compl_seen < NCU*NBATCH) && g < rx_lim) begin
                @(posedge clk); g=g+1;
            end
            if (g>=rx_lim) begin
                $display("[TIMEOUT-RX] pay0=%0d/%0d compl=%0d/%0d", pay0_seen, TOTAL_PKTS, compl_seen, NCU*NBATCH);
                errors=errors+1;
            end else
                $display("[SEQ] RX done (pkts=%0d)", pay0_seen);
            mw_rand_stop = 1'b1;
        end
        // Sequential mode: start TX after RX finishes
        if (do_tx && seq_mode && do_rx) tx_go=1;

        // Wait for TX completion
        if (do_tx) begin : tx_wait
            integer g2; g2=0;
            while ((!tx_stim_done || tx_eg_pkts < TX_ALL_PKTS) && g2 < 6000000) begin
                @(posedge clk); g2=g2+1;
            end
            if (g2>=6000000) begin
                $display("[TIMEOUT-TX] stim_done=%0d eg_pkts=%0d/%0d (mem_bad_len=%0d)",
                         tx_stim_done, tx_eg_pkts, TX_ALL_PKTS, tx_bad_len);
                errors=errors+1;
            end
        end
        repeat (50) @(posedge clk);
`ifndef GL_SIM   // gate-level power run: the netlist has no internal names to peek at

`ifdef NIC_TO
        // CXL.mem PRI timeout checks
        if (!cc_mode) begin : to_chk
            integer c0, age_snap, k, tot;
            if (to_tail > 0) begin
                c0 = to_cnt;
                repeat (to_tail) @(posedge clk);
                $display("  [TO-TAIL] %0d idle cycles: %0d PAD closures (%0.3f /cycle)",
                         to_tail, to_cnt - c0, (to_cnt - c0) * 1.0 / to_tail);
            end
            // Snapshot ages before stopping (held reads keep aging after the NIC stops),
            // then stop the NIC and drain in-flight PADs so the counts can be compared exactly.
            age_snap = to_age;
            @(negedge clk); cfg_enable = 0;
            repeat (400) @(posedge clk);
            $display("  [TO] reads accepted=%0d closed=%0d (data %0d, PAD %0d) held=%0d | walker PAD=%0d tail PAD=%0d",
                     u_nic.st_req, u_nic.st_close, u_nic.st_close - u_nic.st_close_pad, u_nic.st_close_pad,
                     to_held, wk_pad, to_tailpad);
            $display("  [TO] hold time: data [%0d..%0d]  PAD [%0d..%0d]  (T=%0d)",
                     (u_nic.st_close == u_nic.st_close_pad) ? 0 : u_nic.d_min, u_nic.d_max,
                     (u_nic.st_close_pad == 0) ? 0 : u_nic.p_min, u_nic.p_max, to_T);
            $display("  [TO] closures at age T-2..T+2: data %0d %0d %0d %0d %0d | PAD %0d %0d %0d %0d %0d",
                     u_nic.b_data[0], u_nic.b_data[1], u_nic.b_data[2], u_nic.b_data[3], u_nic.b_data[4],
                     u_nic.b_pad[0], u_nic.b_pad[1], u_nic.b_pad[2], u_nic.b_pad[3], u_nic.b_pad[4]);
            $write("  [TO-HIST] age/T  data|PAD :");
            for (k = 0; k < 21; k = k + 1)
                if (u_nic.h_data[k] + u_nic.h_pad[k] != 0)
                    $write(" %0s%0d.%0d:%0d|%0d", (k == 20) ? ">=" : "", k/10, k%10, u_nic.h_data[k], u_nic.h_pad[k]);
            $write("\n");
            // 1) every accepted read is closed exactly once (data or PAD) or still held
            if (u_nic.st_req != u_nic.st_close + to_held) begin
                $display("[FAIL][TO-ACC] accepted %0d != closed %0d + held %0d", u_nic.st_req, u_nic.st_close, to_held);
                errors = errors + 1;
            end
            // 2) PAD sent by the NIC == PAD consumed by the NTX walker
            if (wk_pad != to_cnt + to_tailpad) begin
                $display("[FAIL][TO-PAD] walker PAD %0d != NIC timeout PAD %0d + tail PAD %0d", wk_pad, to_cnt, to_tailpad);
                errors = errors + 1;
            end
            // 3) a read is closed by PAD only after T
            if (u_nic.pad_early != 0) begin
                $display("[FAIL][TO-EARLY] %0d PAD closures before T", u_nic.pad_early); errors = errors + 1;
            end
            // 4) no read is held much beyond T (PAD waits at most for the current record boundary)
            if (to_T != 0 && age_snap > to_T + to_slack) begin
                $display("[FAIL][TO-LIVE] max hold %0d > T+slack %0d", age_snap, to_T + to_slack); errors = errors + 1;
            end else if (to_T != 0)
                $display("  [TO-LIVE] max hold %0d <= T+slack %0d", age_snap, to_T + to_slack);
            // 5) the scenario actually expired reads
            if (to_expect && to_cnt == 0) begin
                $display("[FAIL][TO-HIT] no timeout occurred (scenario invalid)"); errors = errors + 1;
            end
        end
`endif

        // CXL.mem out-of-order checks
`ifdef CXLM
        begin : cxlm_chk
            $display("  [CXL] Req MemRd %0d | DRS %0d (out of order %0d, max displacement %0d) | RwD MemWr %0d | NDR Cmp %0d",
                     u_hp.st_rd, u_hp.st_drs, u_fe.st_ooo, u_fe.st_maxdisp, u_hp.st_wr, u_hp.st_ndr);
            $display("  [CXL] Tags: max in flight %0d, oldest-entry max age %0d cyc (limit %0d) | stalls: Req credit %0d, Tag %0d, DRS credit %0d | min credit Req %0d RwD %0d",
                     u_hp.st_max_tags, u_hp.st_max_age, CXL_TMO, u_hp.st_req_crd_stall, u_hp.st_tag_stall,
                     u_fe.st_drs_crd_stall, u_hp.st_req_crd_min, u_hp.st_rwd_crd_min);
            if (u_hp.st_err != 0 || u_fe.st_err != 0) begin
                $display("[FAIL][CXL] checker errors: host %0d, NIC front-end %0d", u_hp.st_err, u_fe.st_err);
                errors = errors + u_hp.st_err + u_fe.st_err; end
            // A2 at end: every MemWr completed; every MemRd answered or still held at the NIC
            if (u_hp.st_wr_out != 0) begin
                $display("[FAIL][CXL-A2] %0d MemWr without Cmp", u_hp.st_wr_out); errors = errors + 1; end
            if (u_hp.st_rd_out != u_fe.st_req_in - u_fe.st_drs_out) begin
                $display("[FAIL][CXL-A2] reads in flight %0d != MemRd at NIC %0d - DRS sent %0d",
                         u_hp.st_rd_out, u_fe.st_req_in, u_fe.st_drs_out); errors = errors + 1; end
            if (u_hp.st_drs != dut.u_rx.u_rxq.st_rsp + dut.u_rx.u_rxq.st_drop || dut.u_rx.u_rxq.st_drop != 0) begin
                $display("[FAIL][CXL] DRS forwarded %0d vs queue accepted %0d dropped %0d",
                         u_hp.st_drs, dut.u_rx.u_rxq.st_rsp, dut.u_rx.u_rxq.st_drop); errors = errors + 1; end
            if (dut.u_rx.u_rxq.st_win_max > max_inflight) begin
                $display("[FAIL] reads outstanding %0d > PRI max in-flight %0d", dut.u_rx.u_rxq.st_win_max, max_inflight);
                errors = errors + 1; end
            if (ro_nack != 0) begin
                $display("[FAIL] %0d CXL.mem responses not accepted (NTX must always accept)", ro_nack); errors = errors + 1; end
            if (ro_shuf && do_rx && !cc_mode && u_fe.st_ooo == 0) begin
                $display("[FAIL] +OOO but no DRS left out of order (scenario invalid)"); errors = errors + 1; end
            if (cx_tx_bad != 0 || cx_qh != cx_qt) begin
                $display("[FAIL][CXL-TX] NIC TX queue: %0d bad, %0d of %0d egress flits arrived", cx_tx_bad, cx_qh, cx_qt);
                errors = errors + 1;
            end else if (cx_qt != 0)
                $display("  [CXL-TX] %0d egress flits -> MemWr -> NIC TX queue, all matched", cx_qt);
        end
`else
        if (do_rx && !cc_mode) begin : ooo_chk
            $display("  [OOO] responses %0d delivered (out of order %0d, max displacement %0d) dup %0d bad %0d | queue: accepted %0d dropped %0d max window %0d",
                     u_ro.st_out, u_ro.st_ooo, u_ro.st_maxdisp, u_ro.st_dup, u_ro.st_bad,
                     dut.u_rx.u_rxq.st_rsp, dut.u_rx.u_rxq.st_drop, dut.u_rx.u_rxq.st_win_max);
            if (dut.u_rx.u_rxq.st_drop != u_ro.st_dup + u_ro.st_bad) begin
                $display("[FAIL] queue dropped %0d != injected dup %0d + bad %0d", dut.u_rx.u_rxq.st_drop, u_ro.st_dup, u_ro.st_bad);
                errors = errors + 1; end
            if (dut.u_rx.u_rxq.st_rsp != u_ro.st_out) begin
                $display("[FAIL] queue accepted %0d != responses delivered %0d", dut.u_rx.u_rxq.st_rsp, u_ro.st_out);
                errors = errors + 1; end
            if (dut.u_rx.u_rxq.st_win_max > max_inflight) begin
                $display("[FAIL] reads outstanding %0d > PRI max in-flight %0d", dut.u_rx.u_rxq.st_win_max, max_inflight);
                errors = errors + 1; end
            if (ro_nack != 0) begin
                $display("[FAIL] %0d CXL.mem responses not accepted (NTX must always accept)", ro_nack); errors = errors + 1; end
            if (ro_shuf && u_ro.st_ooo == 0) begin
                $display("[FAIL] +OOO but no response arrived out of order (scenario invalid)"); errors = errors + 1; end
        end

`endif

        // RX checks
        if (do_rx) begin
            for (i=0;i<TOTAL_PKTS;i=i+1)
                if (seq_seen[i]!=1) begin
                    if (errors<5) $display("[FAIL] seq %0d seen %0d", i, seq_seen[i]);
                    errors=errors+1;
                end
            if (meta_seen != NCU*NBATCH*(PER_BATCH/4)) begin
                $display("[FAIL] meta writes seen %0d (exp %0d)", meta_seen, NCU*NBATCH*(PER_BATCH/4));
                errors=errors+1;
            end else
                $display("  [RX] meta lines checked = %0d, body flit = %0d", meta_seen, body_ok);
        end

        // CXL.cache checks
        if (cc_mode) begin : cc_chk
            // Stop the NIC (no new WrCur/timeout), let in-flight Data/PAD drain, then compare
            cfg_enable = 0;
            repeat (DUP_WAIT) @(posedge clk);
            $display("  [CC] NIC : WrCur=%0d GO=%0d GO-ERR=%0d (out-of-range %0d) Data=%0d emptyData=%0d wordPAD=%0d delayedDup=%0d maxLife=%0d",
                     u_ccnic.st_wrcur, u_ccnic.st_go, u_ccnic.st_goerr, u_ccnic.st_bad, u_ccnic.st_data,
                     u_ccnic.st_empty, u_ccnic.st_close_pad, u_ccnic.st_dup, u_ccnic.st_max_life);
            $display("  [CC] NTX : GO=%0d GO-ERR(timeout)=%0d GO-ERR(range)=%0d PADlines=%0d dropped=%0d maxHold=%0d | walker PAD=%0d PRI read=%0d",
                     dut.u_rx.u_cc.st_go, dut.u_rx.u_cc.st_err_to, dut.u_rx.u_cc.st_err_rng,
                     dut.u_rx.u_cc.st_pad, dut.u_rx.u_cc.st_drop, dut.u_rx.u_cc.st_held_max, wk_pad, pri_rd_cc);
            if (u_ccnic.st_go != dut.u_rx.u_cc.st_go) begin
                $display("[FAIL-CC] GO count mismatch NIC=%0d NTX=%0d", u_ccnic.st_go, dut.u_rx.u_cc.st_go); errors=errors+1; end
            if (u_ccnic.st_goerr != dut.u_rx.u_cc.st_err_to + dut.u_rx.u_cc.st_err_rng) begin
                $display("[FAIL-CC] GO-ERR count mismatch"); errors=errors+1; end
            if (u_ccnic.st_bad != dut.u_rx.u_cc.st_err_rng) begin
                $display("[FAIL-CC] out-of-range WrCur %0d but range GO-ERR %0d", u_ccnic.st_bad, dut.u_rx.u_cc.st_err_rng); errors=errors+1; end
            if (u_ccnic.st_empty != dut.u_rx.u_cc.st_pad) begin
                $display("[FAIL-CC] empty Data %0d != NTX PAD lines %0d", u_ccnic.st_empty, dut.u_rx.u_cc.st_pad); errors=errors+1; end
            if (u_ccnic.st_dup != dut.u_rx.u_cc.st_drop) begin
                $display("[FAIL-CC] delayed duplicates %0d != NTX dropped %0d", u_ccnic.st_dup, dut.u_rx.u_cc.st_drop); errors=errors+1; end
            if (wk_pad != u_ccnic.st_empty + u_ccnic.st_close_pad) begin
                $display("[FAIL-CC] walker PAD %0d != emptyData %0d + wordPAD %0d", wk_pad, u_ccnic.st_empty, u_ccnic.st_close_pad);
                errors=errors+1; end
            if (pri_rd_cc != 0) begin
                $display("[FAIL-CC] %0d PRI reads in CXL.cache mode", pri_rd_cc); errors=errors+1; end
            // PRI timeout checks (lifetimes measured from WrCur issue at the NIC)
            begin : cc_to
                integer k, kk;
                reg [8*12-1:0] nm;
                $display("  [CC-TO] WrCur=%0d = GO %0d + GO-ERR %0d (timeout %0d, range %0d) | GO=%0d -> Data %0d (empty %0d) + still held %0d",
                         u_ccnic.st_wrcur, u_ccnic.st_go, u_ccnic.st_goerr, u_ccnic.st_goerr_to, u_ccnic.st_bad,
                         u_ccnic.st_go, u_ccnic.st_data, u_ccnic.st_empty, (u_ccnic.gq_t - u_ccnic.gq_h) + u_ccnic.pl_n);
                for (kk = 0; kk < 4; kk = kk + 1) begin
                    nm = (kk == 0) ? "GO-ERR(T)" : (kk == 1) ? "GO" : (kk == 2) ? "Data" : "empty Data";
                    if (u_ccnic.n_k[kk] != 0) begin
                        $write("  [CC-HIST] %0s n=%0d age [%0d..%0d] T-2..T+2: %0d %0d %0d %0d %0d | age/T:", nm,
                               u_ccnic.n_k[kk], u_ccnic.mn_k[kk], u_ccnic.mx_k[kk],
                               u_ccnic.b_k[kk*5+0], u_ccnic.b_k[kk*5+1], u_ccnic.b_k[kk*5+2], u_ccnic.b_k[kk*5+3], u_ccnic.b_k[kk*5+4]);
                        for (k = 0; k < 21; k = k + 1)
                            if (u_ccnic.h_k[kk*21+k] != 0)
                                $write(" %0s%0d.%0d:%0d", (k == 20) ? ">=" : "", k/10, k%10, u_ccnic.h_k[kk*21+k]);
                        $write("\n");
                    end
                end
                // every WrCur answered exactly once or still held by NTX (with T=0 a WrCur may
                // stay held when the NIC stops while holding GOs); every GO closed by one Data or still held
                if (u_ccnic.st_wrcur != u_ccnic.st_go + u_ccnic.st_goerr + dut.u_rx.u_cc.held) begin
                    $display("[FAIL-CC] WrCur %0d != GO %0d + GO-ERR %0d + held in NTX %0d",
                             u_ccnic.st_wrcur, u_ccnic.st_go, u_ccnic.st_goerr, dut.u_rx.u_cc.held);
                    errors = errors + 1; end
                if (cc_T != 0 && dut.u_rx.u_cc.held != 0) begin
                    $display("[FAIL-CC] %0d WrCur still held in NTX with timeout on", dut.u_rx.u_cc.held);
                    errors = errors + 1; end
                if (u_ccnic.st_go != u_ccnic.st_data + (u_ccnic.gq_t - u_ccnic.gq_h) + u_ccnic.pl_n) begin
                    $display("[FAIL-CC] GO %0d != Data %0d + held", u_ccnic.st_go, u_ccnic.st_data);
                    errors = errors + 1; end
                // NTX answers GO-ERR by timeout only after T
                if (cc_ed_n != 0)
                    $display("  [CC-TO] NTX accept -> timeout GO-ERR decision: n=%0d [%0d..%0d] cycles (T=%0d)",
                             cc_ed_n, cc_ed_min, cc_ed_max, cc_T);
                if (cc_ed_early != 0) begin
                    $display("[FAIL-CC] %0d timeout GO-ERR decided before T", cc_ed_early); errors = errors + 1; end
                if (u_ccnic.st_err_early != 0) begin
                    $display("[FAIL-CC] %0d GO-ERR before T", u_ccnic.st_err_early); errors = errors + 1; end
                if ($test$plusargs("EXPERR") && u_ccnic.st_goerr_to == 0) begin
                    $display("[FAIL-CC] no timeout GO-ERR occurred (scenario invalid)"); errors = errors + 1; end
                if ($test$plusargs("EXPEMP") && u_ccnic.st_empty == 0) begin
                    $display("[FAIL-CC] no empty Data occurred (scenario invalid)"); errors = errors + 1; end
            end
            if (cc_T != 0 && u_ccnic.st_max_life > cc_T + LIFE_SLACK) begin
                $display("[FAIL-CC] WrCur lifetime %0d > T(%0d)+%0d (CXL timeout budget exceeded)", u_ccnic.st_max_life, cc_T, LIFE_SLACK);
                errors=errors+1; end
        end

        // TX checks
        if (do_tx) begin
            if (tx_eg_pkts != TX_ALL_PKTS) begin
                $display("[FAIL] TX egress packets %0d (exp %0d)", tx_eg_pkts, TX_ALL_PKTS);
                errors=errors+1;
            end
            // Packed stream: every word is a record word or PAD (zero)
            if (tx_eg_flits*8 != TX_ALL_PKTS*(1 + (PKT_LEN+7)/8) + tx_pad_words) begin
                $display("[FAIL] TX egress words %0d != records %0d x %0d + PAD %0d", tx_eg_flits*8,
                         TX_ALL_PKTS, 1 + (PKT_LEN+7)/8, tx_pad_words);
                errors=errors+1;
            end
            if (tx_flit_bad != 0) begin
                $display("[FAIL] TX record PktLen mismatch %0d", tx_flit_bad); errors=errors+1; end
            if (tx_pad_bad != 0) begin
                $display("[FAIL] TX PAD words not zero %0d", tx_pad_bad); errors=errors+1; end
            if (tx_meta_bad != 0) begin
                $display("[FAIL] TX type1 header metadata mismatch %0d", tx_meta_bad); errors=errors+1; end
            $display("  [TX-PACK] %0d lines = %0d records x %0d words + %0d PAD words (%.3f lines/packet)",
                     tx_eg_flits, tx_eg_pkts, 1 + (PKT_LEN+7)/8, tx_pad_words, tx_eg_flits*1.0/(tx_eg_pkts>0?tx_eg_pkts:1));
            // TX completions (shared mem_wr): one per command -> (fed cores) x TX_NCMD.
            begin : txcompl_chk
                integer exp_txc;
                exp_txc = NCU * TX_NCMD;   // TX also issued only by NCU cores (fc < NCU)
                if (tx_compl_seen != exp_txc) begin
                    $display("[FAIL] TX completions %0d (exp %0d): missing on mem_wr",
                             tx_compl_seen, exp_txc);
                    errors=errors+1;
                end else
                    $display("  [TX] %0d completions seen on the shared mem_wr (data=batch_size)", tx_compl_seen);
            end
            if (tx_type0) begin
                // type0 key check: imm-only, so host reads must be 0 (response-queue enqueue = read).
                if (txq_t != 0) begin
                    $display("[FAIL] type-0 TX issued %0d host reads (type 0 is imm-only)", txq_t);
                    errors=errors+1;
                end else
                    $display("  [TX0] no host reads (imm-only), egress %0d pkt x %0d flit = %0d flit",
                             tx_eg_pkts, exp_fpp, tx_eg_flits);
                if (tx_data_bad != 0) begin
                    $display("[FAIL] type-0 egress imm mismatches %0d (ok=%0d)", tx_data_bad, tx_data_ok);
                    errors=errors+1;
                end else
                    $display("  [TX0] egress imm flits checked = %0d", tx_data_ok);
                begin : t0ids
                    integer q, nbad;
                    nbad = tx0_id_bad;
                    for (q = 0; q < TX_ALL_PKTS; q = q + 1) if (tx0_seen[q] != 1) nbad = nbad + 1;
                    if (nbad != 0) begin
                        $display("[FAIL] TX0 packet ids: %0d missing/duplicated/invalid of %0d", nbad, TX_ALL_PKTS);
                        errors = errors + 1;
                    end else
                        $display("  [TX0] every packet id seen exactly once (%0d)", TX_ALL_PKTS);
                end
            end else begin
                if (tx_bad_len != 0) begin
                    $display("[FAIL] %0d TX suffix requests not 64 B", tx_bad_len);
                    errors=errors+1;
                end
                if (tx_imm_bad != 0 || tx_data_bad != 0 || tx_base_bad != 0) begin
                    $display("[FAIL] TX egress data mismatch: imm=%0d suffix=%0d base=%0d (ok=%0d)",
                             tx_imm_bad, tx_data_bad, tx_base_bad, tx_data_ok);
                    errors=errors+1;
                end else
                    $display("  [TX] egress flits checked (imm pattern + contiguous suffix) = %0d", tx_data_ok);
                $display("  [TX-ORD] packets %0d: per-core order violations %0d, core switches between consecutive packets %0d", om_pk, om_bad, om_xcore);
                if (om_bad != 0 && !txooo_xpkt) begin
                    $display("[FAIL][TX-ORD] %0d packets left a core out of command order", om_bad); errors = errors + 1; end
                if (txq_ovf != 0) begin
                    $display("[FAIL] TB memory response queue overflowed %0d times (depth %0d, max %0d): result invalid",
                             txq_ovf, TXQ_N, txq_occ_max);
                    errors=errors+1;
                end else
                    $display("  [TX] TB response queue max occupancy %0d / %0d (no overflow)", txq_occ_max, TXQ_N);
                $display("  [TX-BUF] packet buffer: full %0d cycles, alloc waited %0d cycles while full, min free %0d / %0d",
                         txb_full_cyc, txb_wait_cyc, txb_min_free, dut.TX_PKT_BUF_ENTRIES);
                if (txb_bad_alloc != 0) begin
                    $display("[FAIL] TX buffer granted %0d allocations with no free slot", txb_bad_alloc); errors = errors + 1; end
                if ($test$plusargs("EXPTXFULL") && txb_full_cyc == 0) begin
                    $display("[FAIL] +EXPTXFULL but the TX packet buffer never filled (scenario invalid)"); errors = errors + 1; end
                if (txooo) begin
                    $display("  [TX-OOO] responses returned out of order: %0d (window %0d)", txooo_n, txooo_win);
                    if (txooo_n == 0) begin $display("[FAIL] +TXOOO but no response was reordered"); errors = errors + 1; end
                end

            end
        end
`endif

        // Result
        begin : rpt
            real span, eg, gbps, tspan, tfpc;
            if (do_rx) begin
                span = last_pay - first_pay + 1;
                eg   = pay_flits / span; gbps = eg * 2.0 * 512;
            end else begin span=0; eg=0; gbps=0; end
            if (do_tx && tx_first_eg >= 0) begin
                tspan = tx_last_eg - tx_first_eg + 1;
                tfpc  = tx_eg_flits / tspan;
            end else begin tspan=0; tfpc=0; end
            $display("RESULT NC=%0d | RX(pkts=%0d flits=%0d gbps=%0.1f) TX(pkts=%0d flits=%0d) | %s errors=%0d",
                     NC, do_rx?TOTAL_PKTS:0, do_rx?pay_flits:0, gbps,
                     do_tx?tx_eg_pkts:0, do_tx?tx_eg_flits:0,
                     (errors==0)?"PASS":"FAIL", errors);
            $display("ACTIVE rx_first=%0d rx_last=%0d tx_first=%0d tx_last=%0d", first_pay, last_pay, tx_first_eg, tx_last_eg);
            if (do_tx)
                $display("TXTPUT NC=%0d flits=%0d span=%0.0f cyc  flit/cycle=%0.4f  pkts=%0d pkt/cycle=%0.4f data_gbps=%0.1f",
                         NC, tx_eg_flits, tspan, tfpc, tx_eg_pkts, tx_eg_pkts/tspan, tx_eg_pkts*PKT_LEN*8.0*2.0/tspan);
        end
        $finish;
    end
endmodule
