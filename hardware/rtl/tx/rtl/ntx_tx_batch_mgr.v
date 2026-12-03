// ntx_tx_batch_mgr.v - per-core TX batch manager FSM
//
// Consumes one command batch, allocates a TX buffer slot per packet, writes the
// immediate flits from the command stream, issues one burst read per type1 packet
// suffix, and writes a completion record when every packet of the batch is ready.
// Type1 metadata is read in groups of 4 packets, so type1 batches must be a multiple of 4.

module ntx_tx_batch_mgr_v12 #(
    parameter CORE_ID                   = 0,
    parameter BUF_ID_W                  = 6,
    parameter VADDR_W                   = 64,
    parameter FLIT_W                    = 512,
    parameter META_W                    = 128,
    parameter BATCH_SIZE_W              = 32,
    parameter CMD_LEN_W                 = 16,
    parameter PKT_LEN_W                 = 16,
    parameter TX_TYPE_W                 = 16,
    parameter TX_PKT_BUF_ENTRIES        = 64,
    parameter BCNT_W                    = 7    // batch counter width (batch <= 64)
) (
    input  wire                     clk,
    input  wire                     rst_n,

    input  wire                     cmd_valid,
    output wire                     cmd_ready,
    // Pre-decoded command fields from tx_cmd_decode (latched only).
    input  wire [BATCH_SIZE_W-1:0]  cmd_batch_size_d,
    input  wire [BCNT_W-1:0]        cmd_batch_n_d,
    input  wire [TX_TYPE_W-1:0]     cmd_tx_type_d,
    input  wire                     cmd_is_type0_d,
    input  wire [VADDR_W-1:0]       cmd_compl_addr_d,
    input  wire [BCNT_W-1:0]        cmd_batch_m1_d,
    input  wire [BCNT_W-1:0]        cmd_batch_m2_d,
    input  wire                     cmd_last_d,

    input  wire                     data_flit_valid,
    output wire                     data_flit_ready,
    input  wire [FLIT_W-1:0]        data_flit_data,
    // Fields precomputed by cmd_queue when the flit is written into its prefetch FIFO:
    // {t0_drop, t0_wr[5:0], t1_imm_is0, t1_rem[5:0], sfx_is0, sfx[4:0]}
    input  wire [19:0]              data_flit_aux,

    output wire                     tx_buf_req,
    input  wire                     tx_buf_alloc_grant,   // used in ALLOC states; imm grant in write states
    input  wire                     tx_buf_imm_grant,
    output wire                     tx_buf_is_alloc,
    output wire                     tx_buf_imm_req,    // imm-write request alone (= tx_buf_req & ~is_alloc)
    // State-only write-want, used by the top to re-check the imm grant. Independent of
    // data_flit_valid, so there is no valid -> grant -> data_flit_ready combinational loop.
    output wire                     tx_buf_wr_want_s,
    // Registered look-ahead for the imm-write arbiter: this core is in a type0 write
    // state and, if it writes this cycle, still has another flit of the same packet to
    // write next cycle. The top ANDs it with the command queue's next-valid flag.
    output wire                     tx_buf_wr_cont,
    // Batch type (registered): the top rotates this core's imm write data by 8 B when 1
    output wire                     tx_buf_is_t0,
    input  wire [BUF_ID_W-1:0]      tx_buf_alloc_id,
    output wire [BUF_ID_W-1:0]      tx_buf_wr_id,
    output wire [4:0]               tx_buf_wr_offset,
    // Write control only; the data mux is in the top write stage.
    output wire                     tx_buf_wr_src,   // 1 = mem_resp_data, 0 = data_flit_data (immediate)
    output wire                     tx_buf_set_ready,
    output wire [BUF_ID_W-1:0]      tx_buf_set_ready_id,
    // Per-packet header for the NIC (stored per slot by the top/egress), valid with an
    // imm-write grant: {Metadata[63:32], 15'b0, bit16, PktLen[15:0]}, the same layout as the
    // first 8 B of a type0 metadata-data flit.
    output wire                     tx_buf_wr_md,
    output wire [63:0]              tx_buf_md,
    output wire                     tx_buf_md_t0,

    output wire                     mem_req_valid,
    input  wire                     mem_req_ready,
    output wire                     mem_req_op,
    output wire [VADDR_W-1:0]       mem_req_vaddr,
    output wire [15:0]              mem_req_len,
    output wire [FLIT_W-1:0]        mem_req_data,
    output wire [BUF_ID_W+4:0]      mem_req_tag,
    // Response counting is centralized in the top (remaining[] lives there). This core
    // hands suffix setup to the top (sfx_setup_*) and consumes its slot-done pulse
    // (resp_last/id) to update srf and rsp_pkt_count.
    input  wire                     resp_last,      // last response for a slot owned by this core
    input  wire [BUF_ID_W-1:0]      resp_last_id,   // buf_id of that completed slot
    output wire                     sfx_setup_valid,// sets remaining[id] = val in the top
    output wire [BUF_ID_W-1:0]      sfx_setup_id,
    output wire [4:0]               sfx_setup_val,
    input  wire                     sfx_setup_ready,// accepted by the top's RR arbiter

    output wire                     busy
);

    localparam MEM_TAG_W = BUF_ID_W + 5;

    localparam [TX_TYPE_W-1:0] TX_TYPE_0 = {TX_TYPE_W{1'b0}};
    localparam [TX_TYPE_W-1:0] TX_TYPE_1 = {{(TX_TYPE_W-1){1'b0}}, 1'b1};

    localparam S_IDLE       = 0,
               S_ALLOC_T0   = 1,
               S_T0_META    = 2,
               S_T0_IMM     = 3,
               S_T0_DONE    = 4,
               S_T0_COMPL   = 5,
               S_T1_META    = 6,
               S_T1_IMM     = 7,
               S_T1_SUFFIX  = 8,
               S_WAIT       = 9,
               S_T1_COMPL   = 10,
               S_ALLOC_T1   = 11,
               S_T1_MDO     = 12;   // header-only write for a type1 packet with 0 B imm
    localparam STATE_W = 13;

    localparam [STATE_W-1:0]
        REQ_IDLE     = 13'b0000000000001,
        REQ_ALLOC_T0 = 13'b0000000000010,
        REQ_T0_META  = 13'b0000000000100,
        REQ_T0_IMM   = 13'b0000000001000,
        REQ_T0_DONE  = 13'b0000000010000,
        REQ_T0_COMPL = 13'b0000000100000,
        REQ_T1_META  = 13'b0000001000000,
        REQ_T1_IMM   = 13'b0000010000000,
        REQ_T1_SUFFIX= 13'b0000100000000,
        REQ_WAIT     = 13'b0001000000000,
        REQ_T1_COMPL = 13'b0010000000000,
        REQ_ALLOC_T1 = 13'b0100000000000,
        REQ_T1_MDO   = 13'b1000000000000;

    reg [STATE_W-1:0]       req_state;

    reg [BATCH_SIZE_W-1:0]  batch_size;
    reg [BCNT_W-1:0]        batch_n;
    reg [TX_TYPE_W-1:0]     tx_type;
    reg [VADDR_W-1:0]       compl_addr;

    reg [BUF_ID_W-1:0]      req_cur_buf_id;
    reg [4:0]               req_wr_offset;
    reg [BCNT_W-1:0]        req_pkt_count;
    reg [5:0]               t0_rem_flits;
    reg [5:0]               t1_rem_flits;
    // Companion flag (= t1_rem_flits != 0), loaded wherever t1_rem_flits is, so
    // req_wr_want_s avoids a 6-bit compare.
    reg                     t1_rem_nz;
    reg [PKT_LEN_W-1:0]     cur_imm_len;
    reg [VADDR_W-1:0]       cur_suffix_addr;
    reg [VADDR_W-1:0]       suffix_vaddr;
    reg [4:0]               cur_suffix_flits;
    reg                     md_pend;        // header not yet handed to the top
    reg  [63:0]             md_t0_hdr;      // type0 header of the current packet
    reg                     is_t0_r;        // batch type, stable for the whole batch
    reg                     cur_sfx_is0;    // companion flag = (cur_suffix_flits == 0),
                                            //   loaded at every write of cur_suffix_flits
    reg [4:0]               suffix_rd_cnt;

    // Carry-select per-packet counters: _p1/_p2 hold value+1/+2, so an advance is a
    // register shift (mux only) instead of an increment on the advance path.
    // group_pkt_idx wraps 0..3.
    reg [1:0]               group_pkt_idx;
    reg [1:0]               group_pkt_idx_p1;
    reg [1:0]               group_pkt_idx_p2;   // = group_pkt_idx + 2

    // req_pkt_sent counts 0..64
    reg [BCNT_W-1:0]        req_pkt_sent;
    reg [BCNT_W-1:0]        req_pkt_sent_p1;
    reg [BCNT_W-1:0]        req_pkt_sent_p2;    // = req_pkt_sent + 2

    reg [META_W-1:0]        group_meta [0:3];
    reg [4:0]               grp_sfx_flits [0:3];
    reg                     grp_sfx_is0 [0:3];  // companion: (grp_sfx_flits[k]==0) <=> pkt==imm
    // Retimed metadata arithmetic: raw 12b fields are registered at T1_META and flit
    // counts are computed one cycle later (first read is >= 2 cycles after META).
    localparam SFX_AW = 12;   // pkt_len/imm_len <= 4095 by design (flit counters 5b/6b)
    reg [SFX_AW-1:0]        grp_pkt_lo [0:3];
    reg [SFX_AW-1:0]        grp_imm_lo [0:3];
    // ceil(d/64) for d = pkt - imm (12-bit), computed as d[11:6] + |d[5:0]
    wire [SFX_AW-1:0] grp_sfx_d [0:3];
    genvar gsd;
    generate for (gsd = 0; gsd < 4; gsd = gsd + 1) begin : g_sfxd
        assign grp_sfx_d[gsd] = grp_pkt_lo[gsd] - grp_imm_lo[gsd];
    end endgenerate
    reg [5:0]               grp_imm_flits [0:3];
    reg                     grp_imm_is0 [0:3];
    reg                     mc_ld_d;
    reg [BUF_ID_W-1:0]      srf [0:7];
    reg [3:0]               srf_head, srf_tail;
    reg [7:0]               srf_t_oh;       // one-hot of srf_tail[2:0] (registered, for write en)
    integer si;

    // Per-slot response counts live in the top; only batch-completion tracking stays here.
    reg [BCNT_W-1:0]        rsp_pkt_count;
    reg                     wait_done2;
    reg                     t0_last_r;
    reg                     t1_last_r;
    reg [BCNT_W-1:0]        batch_m1;
    reg [BCNT_W-1:0]        batch_m2;

    // Suffix setup (sets remaining[id] = val in the top) is accepted before the burst
    // read is issued, so remaining[id] is always written before any response arrives.
    reg                     rl_pending;   // setup request pending
    reg [BUF_ID_W-1:0]      rl_id;
    reg [4:0]               rl_val;
    reg                     sfx_armed;    // setup accepted (remaining written) -> burst read allowed
    assign sfx_setup_valid = rl_pending;
    assign sfx_setup_id    = rl_id;
    assign sfx_setup_val   = rl_val;

    wire [PKT_LEN_W-1:0] t0_pkt_len  = data_flit_data[PKT_LEN_W-1:0];

    // ceil((pkt-56)/64) == (pkt+7)>>6 when pkt > 56
    wire [11:0] t0_pl12 = data_flit_data[0 +: 12];
    // Type0 fields precomputed by cmd_queue (data_flit_aux) describe the packet whose
    // header is in this entry's d[63:0].
    wire        aux_t0_drop  = data_flit_aux[19];      // a header-only entry follows its writes
    wire [5:0]  aux_t0_wr    = data_flit_aux[18:13];   // staging writes = ceil(PktLen/64)
    wire        aux_imm_is0  = data_flit_aux[12];
    wire [5:0]  aux_t1_rem   = data_flit_aux[11:6];
    wire        aux_sfx_is0  = data_flit_aux[5];
    wire [4:0]  aux_sfx      = data_flit_aux[4:0];

    wire st_t0_meta = req_state[S_T0_META];
    wire st_t0_imm  = req_state[S_T0_IMM];
    wire st_t1_imm  = req_state[S_T1_IMM];
    wire st_t1_meta = req_state[S_T1_META];

    // Write-want is split into state-only (req_wr_want_s) and valid-gated (req_wr_want)
    // forms; data_flit_ready uses only the state-only form, so ready does not depend on valid.
    wire st_t1_mdo  = req_state[S_T1_MDO];
    // The header-only write (S_T1_MDO) consumes no command flit, so it is not valid-gated
    // and stays out of data_flit_ready.
    // wds_q is a registered companion of the state decode st_t0_imm | (st_t1_imm & t1_rem_nz),
    // loaded one cycle early in every branch that changes req_state or t1_rem_nz, so
    // want_data_s starts at a flop output.
    reg  wds_q;
    reg  wcont_q;     // == st_t0_imm & (t0_rem_flits >= 2)
    assign tx_buf_wr_cont = wcont_q;
    assign tx_buf_is_t0   = is_t0_r;
    // Type0 realigned stream. The command queue delivers entries {F_k[511:64],
    //   F_{k+1}[63:0]} (top rotates them to 64 B-aligned packet data). A packet is t0_rem_flits
    //   staging writes (T0_IMM); its 8 B header was taken from d[63:0] of an earlier entry:
    //   either the packet's own header-only entry (T0_META, popped without a write) or the last
    //   write entry of the previous packet. t0_hp = the next type0 packet starts with a
    //   header-only entry (set for packet 0 and after a packet whose aux_t0_drop was 1).
    reg  t0_hp;
    wire [63:0] t0_hdr_d = {data_flit_data[63:32], 15'd0, 1'b1, data_flit_data[15:0]};   // bit16 = 1: header inserted by the egress
    wire want_data_s   = wds_q;
    wire req_wr_want_s = want_data_s || st_t1_mdo;
    wire req_wr_want   = st_t1_mdo || (want_data_s && data_flit_valid);   // actual write/advance
    wire req_alloc_want = req_state[S_ALLOC_T0] || req_state[S_ALLOC_T1];

    // Response completion comes from the top
    wire resp_last_flit = resp_last;

    // This core only does imm writes (response writes are done in the top).
    wire req_wr_grant = req_wr_want;

    wire alloc_active = req_alloc_want;
    // No grant mux: ALLOC states use alloc_grant and write states use imm_grant; both
    // are registered arbiter outputs from the top.
    assign tx_buf_req      = alloc_active || req_wr_want;
    assign tx_buf_is_alloc = alloc_active;
    assign tx_buf_imm_req  = req_wr_want;   // one-hot state: alloc and imm-write are exclusive
    assign tx_buf_wr_want_s = req_wr_want_s;   // independent of valid

    assign tx_buf_wr_id     = req_cur_buf_id;   // imm-write only
    assign tx_buf_wr_offset = req_wr_offset;
    assign tx_buf_wr_src    = 1'b0;             // always imm

    wire req_set_ready = req_state[S_T0_DONE];
    wire t1_set_ready_nosuffix = req_state[S_T1_SUFFIX] && cur_sfx_is0;
    wire srf_ev_resp = resp_last_flit;
    wire srf_ev_req  = req_set_ready || t1_set_ready_nosuffix;
    wire srf_empty   = (srf_head == srf_tail);
    // Registered one-hot tail write pointer: binary srf_tail is kept only for the empty
    // compare; rotating a one-hot is pure wiring.
    wire [7:0] srf_t_oh_r1 = {srf_t_oh[6:0], srf_t_oh[7]};
    wire [7:0] srf_t_oh_r2 = {srf_t_oh[5:0], srf_t_oh[7:6]};
    wire [7:0] srf_t_oh_req = srf_ev_resp ? srf_t_oh_r1 : srf_t_oh;
    assign tx_buf_set_ready    = !srf_empty;
    assign tx_buf_set_ready_id = srf[srf_head[2:0]];

    wire mem_src_suffix  = req_state[S_T1_SUFFIX] && !cur_sfx_is0;
    wire mem_src_t0compl = req_state[S_T0_COMPL] && !t0_hp;   // after the trailing header-only pop
    wire mem_src_t1compl = req_state[S_T1_COMPL];

    // Issue the suffix burst read only after setup is accepted by the top (sfx_armed).
    assign mem_req_valid = (mem_src_suffix && sfx_armed) || mem_src_t0compl || mem_src_t1compl;
    assign mem_req_op    = mem_src_suffix ? 1'b0 : 1'b1;
    assign mem_req_vaddr = suffix_vaddr;
    assign mem_req_len   = mem_src_suffix ? {cur_suffix_flits, 6'd0} : 16'd64;
    assign mem_req_data  = mem_src_suffix ? {FLIT_W{1'b0}} :
                           {{(FLIT_W-BATCH_SIZE_W){1'b0}}, batch_size};
    assign mem_req_tag   = mem_src_suffix ? {req_cur_buf_id, req_wr_offset}
                                          : {MEM_TAG_W{1'b0}};

    wire t1_pkt_done_nosuffix = req_state[S_T1_SUFFIX] && cur_sfx_is0;

    // Ready uses the state-only want, so it is independent of data_flit_valid.
    // T0_META pops a header-only entry; T0_COMPL pops the trailing one (t0_hp).
    assign data_flit_ready = (st_t1_meta || st_t0_meta || (req_state[S_T0_COMPL] && t0_hp)) ? 1'b1 :
                             (want_data_s && tx_buf_imm_grant) ? 1'b1 : 1'b0;

    assign cmd_ready = (req_state == REQ_IDLE);
    assign busy      = (req_state != REQ_IDLE);

    wire [VADDR_W-1:0]   grp_suffix_addr = group_meta[group_pkt_idx][META_W-1 -: VADDR_W];
    wire [PKT_LEN_W-1:0] grp_imm_len    = group_meta[group_pkt_idx][2*PKT_LEN_W-1 -: PKT_LEN_W];
    wire [PKT_LEN_W-1:0] grp_pkt_len    = group_meta[group_pkt_idx][PKT_LEN_W-1 : 0];

    wire rem_load_suffix = req_state[S_T1_SUFFIX] && !cur_sfx_is0;   // = want_suffix

    // The header goes out with the packet's first write: the first imm flit, or the
    // header-only write when imm is 0 B.
    wire [META_W-1:0] cur_gmeta = group_meta[group_pkt_idx];
    // Type1 fields come from the command metadata slot; type0 reports the PktLen of its
    // header, so the egress knows every record length at write time. Bit 16 = 1 marks a
    // header inserted by the egress; it is internal and never sent to the NIC. The type0
    // header is registered (md_t0_hdr) and handed over with the packet's first T0_IMM write.
    assign tx_buf_wr_md = ((st_t0_imm || st_t1_imm) && md_pend) || st_t1_mdo;
    // Selected by the batch type (not the FSM state), so the value stays valid in the
    // cycle after the write, when the top reads it.
    assign tx_buf_md    = is_t0_r ? md_t0_hdr : {cur_gmeta[63:32], 15'd0, 1'b1, cur_gmeta[15:0]};
    assign tx_buf_md_t0 = 1'b0;

    (* keep *) wire mc_ld0 = st_t1_meta & data_flit_valid;
    (* keep *) wire mc_ld1 = st_t1_meta & data_flit_valid;
    (* keep *) wire mc_ld2 = st_t1_meta & data_flit_valid;
    (* keep *) wire mc_ld3 = st_t1_meta & data_flit_valid;

    // Suffix setup handshake: request setup on S_T1_SUFFIX entry (rl_pending); on accept
    // set sfx_armed; issue the burst read only when armed and clear armed on issue.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rl_pending <= 1'b0;
            sfx_armed  <= 1'b0;
        end else begin
            if (rem_load_suffix && !rl_pending && !sfx_armed) begin
                rl_pending <= 1'b1;                 // start setup request
                rl_id      <= req_cur_buf_id;
                rl_val     <= cur_suffix_flits;
            end else if (rl_pending && sfx_setup_ready) begin
                rl_pending <= 1'b0;                 // accepted by the top
                sfx_armed  <= 1'b1;
            end
            if (sfx_armed && rem_load_suffix && mem_req_ready) begin
                sfx_armed  <= 1'b0;                 // burst read issued
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            group_meta[0] <= {META_W{1'b0}};
            group_meta[1] <= {META_W{1'b0}};
            group_meta[2] <= {META_W{1'b0}};
            group_meta[3] <= {META_W{1'b0}};
            grp_sfx_flits[0] <= 5'd0; grp_sfx_flits[1] <= 5'd0;
            grp_sfx_flits[2] <= 5'd0; grp_sfx_flits[3] <= 5'd0;
            grp_sfx_is0[0] <= 1'b1; grp_sfx_is0[1] <= 1'b1;
            grp_sfx_is0[2] <= 1'b1; grp_sfx_is0[3] <= 1'b1;
            grp_pkt_lo[0] <= 0; grp_pkt_lo[1] <= 0; grp_pkt_lo[2] <= 0; grp_pkt_lo[3] <= 0;
            grp_imm_lo[0] <= 0; grp_imm_lo[1] <= 0; grp_imm_lo[2] <= 0; grp_imm_lo[3] <= 0;
            grp_imm_flits[0] <= 0; grp_imm_flits[1] <= 0; grp_imm_flits[2] <= 0; grp_imm_flits[3] <= 0;
            grp_imm_is0[0] <= 1'b0; grp_imm_is0[1] <= 1'b0; grp_imm_is0[2] <= 1'b0; grp_imm_is0[3] <= 1'b0;
            mc_ld_d <= 1'b0;
        end else begin
            mc_ld_d <= st_t1_meta & data_flit_valid;
            if (mc_ld0) begin group_meta[0] <= data_flit_data[1*META_W-1 -: META_W];
                grp_pkt_lo[0] <= data_flit_data[0*META_W +: SFX_AW];
                grp_imm_lo[0] <= data_flit_data[0*META_W + PKT_LEN_W +: SFX_AW]; end
            if (mc_ld1) begin group_meta[1] <= data_flit_data[2*META_W-1 -: META_W];
                grp_pkt_lo[1] <= data_flit_data[1*META_W +: SFX_AW];
                grp_imm_lo[1] <= data_flit_data[1*META_W + PKT_LEN_W +: SFX_AW]; end
            if (mc_ld2) begin group_meta[2] <= data_flit_data[3*META_W-1 -: META_W];
                grp_pkt_lo[2] <= data_flit_data[2*META_W +: SFX_AW];
                grp_imm_lo[2] <= data_flit_data[2*META_W + PKT_LEN_W +: SFX_AW]; end
            if (mc_ld3) begin group_meta[3] <= data_flit_data[4*META_W-1 -: META_W];
                grp_pkt_lo[3] <= data_flit_data[3*META_W +: SFX_AW];
                grp_imm_lo[3] <= data_flit_data[3*META_W + PKT_LEN_W +: SFX_AW]; end
            if (mc_ld_d) begin
                grp_sfx_flits[0] <= grp_sfx_d[0][11:6] + {5'd0, |grp_sfx_d[0][5:0]};
                grp_sfx_flits[1] <= grp_sfx_d[1][11:6] + {5'd0, |grp_sfx_d[1][5:0]};
                grp_sfx_flits[2] <= grp_sfx_d[2][11:6] + {5'd0, |grp_sfx_d[2][5:0]};
                grp_sfx_flits[3] <= grp_sfx_d[3][11:6] + {5'd0, |grp_sfx_d[3][5:0]};
                grp_sfx_is0[0]   <= (grp_pkt_lo[0] == grp_imm_lo[0]);
                grp_sfx_is0[1]   <= (grp_pkt_lo[1] == grp_imm_lo[1]);
                grp_sfx_is0[2]   <= (grp_pkt_lo[2] == grp_imm_lo[2]);
                grp_sfx_is0[3]   <= (grp_pkt_lo[3] == grp_imm_lo[3]);
                grp_imm_flits[0] <= grp_imm_lo[0][11:6] + {5'd0, |grp_imm_lo[0][5:0]};
                grp_imm_flits[1] <= grp_imm_lo[1][11:6] + {5'd0, |grp_imm_lo[1][5:0]};
                grp_imm_flits[2] <= grp_imm_lo[2][11:6] + {5'd0, |grp_imm_lo[2][5:0]};
                grp_imm_flits[3] <= grp_imm_lo[3][11:6] + {5'd0, |grp_imm_lo[3][5:0]};
                grp_imm_is0[0] <= (grp_imm_lo[0] == 0);
                grp_imm_is0[1] <= (grp_imm_lo[1] == 0);
                grp_imm_is0[2] <= (grp_imm_lo[2] == 0);
                grp_imm_is0[3] <= (grp_imm_lo[3] == 0);
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rsp_pkt_count <= 0;
        else begin
            if (req_state[S_IDLE] && cmd_valid)
                rsp_pkt_count <= 0;
            else if (resp_last_flit && t1_pkt_done_nosuffix)
                rsp_pkt_count <= rsp_pkt_count + 2;
            else if (resp_last_flit || t1_pkt_done_nosuffix)
                rsp_pkt_count <= rsp_pkt_count + 1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            wait_done2 <= 1'b0;
        else
            wait_done2 <= (rsp_pkt_count == batch_n) && !(req_state[S_IDLE] && cmd_valid);
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_state       <= REQ_IDLE;
            batch_size      <= 0;
            batch_n         <= 0;
            tx_type         <= 0;
            compl_addr      <= 0;
            req_cur_buf_id  <= 0;
            req_wr_offset   <= 0;
            req_pkt_count   <= 0;
            t0_rem_flits    <= 0;
            t1_rem_flits    <= 0;
            t1_rem_nz       <= 1'b0;
            wds_q           <= 1'b0;
            wcont_q         <= 1'b0;
            t0_hp           <= 1'b0;
            srf_head <= 4'b0;
            srf_tail <= 4'b0;
            srf_t_oh <= 8'b1;
            req_pkt_sent    <= 0;
            cur_imm_len     <= 0;
            cur_suffix_addr <= 0;
            suffix_vaddr    <= 0;
            cur_suffix_flits<= 0;
            cur_sfx_is0     <= 1'b1;
            md_pend         <= 1'b0;
            md_t0_hdr       <= 64'd0;
            is_t0_r         <= 1'b0;
            suffix_rd_cnt   <= 0;
            group_pkt_idx   <= 0;
            group_pkt_idx_p1<= 2'd1;
            group_pkt_idx_p2<= 2'd2;
            req_pkt_sent    <= 0;
            req_pkt_sent_p1 <= {{(BCNT_W-1){1'b0}}, 1'b1};
            req_pkt_sent_p2 <= {{(BCNT_W-1){1'b0}}, 2'd2};
            t0_last_r       <= 1'b0;
            t1_last_r       <= 1'b0;
            batch_m1        <= 0;
            batch_m2        <= 0;
        end else begin
            for (si = 0; si < 8; si = si + 1) begin
                if (srf_ev_resp && srf_t_oh[si])
                    srf[si] <= resp_last_id;  // completed slot from the top
                else if (srf_ev_req && srf_t_oh_req[si])
                    srf[si] <= req_cur_buf_id;
            end
            srf_tail <= srf_tail + {3'b0, srf_ev_resp} + {3'b0, srf_ev_req};
            srf_t_oh <= (srf_ev_resp && srf_ev_req) ? srf_t_oh_r2 :
                        (srf_ev_resp || srf_ev_req) ? srf_t_oh_r1 : srf_t_oh;
            if (!srf_empty)
                srf_head <= srf_head + 4'd1;

            case (1'b1)
                req_state[S_IDLE]: begin
                    if (cmd_valid) begin
                        // Latch pre-decoded fields only. Counters are zeroed at batch end
                        // (COMPL states), not here.
                        batch_size    <= cmd_batch_size_d;
                        batch_n       <= cmd_batch_n_d;
                        tx_type       <= cmd_tx_type_d;
                        compl_addr    <= cmd_compl_addr_d;
                        batch_m1      <= cmd_batch_m1_d;
                        batch_m2      <= cmd_batch_m2_d;
                        t0_last_r     <= cmd_last_d;
                        t1_last_r     <= cmd_last_d;
                        req_state     <= cmd_is_type0_d ? REQ_ALLOC_T0 : REQ_ALLOC_T1;
                        is_t0_r       <= cmd_is_type0_d;
                        t0_hp         <= cmd_is_type0_d;   // packet 0 starts with a header-only entry
                    end
                end

                req_state[S_ALLOC_T0]: begin
                    if (tx_buf_alloc_grant && alloc_active) begin
                        req_cur_buf_id <= tx_buf_alloc_id;
                        req_wr_offset  <= 0;
                        suffix_rd_cnt  <= 0;
                        t1_rem_flits   <= 0;
                        t1_rem_nz      <= 1'b0;
                        // header-only entry first (T0_META), else write at once
                        req_state      <= t0_hp ? REQ_T0_META : REQ_T0_IMM;
                        wds_q          <= ~t0_hp;
                        wcont_q        <= ~t0_hp & (|t0_rem_flits[5:1]);
                    end
                end

                req_state[S_ALLOC_T1]: begin
                    if (tx_buf_alloc_grant && alloc_active) begin
                        req_cur_buf_id <= tx_buf_alloc_id;
                        req_wr_offset  <= 0;
                        suffix_rd_cnt  <= 0;
                        t1_rem_flits   <= 0;
                        t1_rem_nz      <= 1'b0;
                        begin
                            if (group_pkt_idx == 0)
                                req_state <= REQ_T1_META;
                            else begin
                                wds_q            <= ~grp_imm_is0[group_pkt_idx];   // T1_IMM with nz=1, or T1_MDO
                                cur_imm_len      <= grp_imm_len;
                                cur_suffix_addr  <= grp_suffix_addr;
                                suffix_vaddr     <= grp_suffix_addr;
                                cur_suffix_flits <= grp_sfx_flits[group_pkt_idx];
                                cur_sfx_is0      <= grp_sfx_is0[group_pkt_idx];
                                t1_rem_flits     <= grp_imm_flits[group_pkt_idx];
                                t1_rem_nz        <= ~grp_imm_is0[group_pkt_idx];
                                md_pend          <= 1'b1;
                                req_state        <= grp_imm_is0[group_pkt_idx] ? REQ_T1_MDO : REQ_T1_IMM;
                            end
                        end
                    end
                end

                // Header-only entry (no staging write): take this packet's header
                req_state[S_T0_META]: begin
                    if (data_flit_valid) begin
                        t0_rem_flits  <= aux_t0_wr;
                        t0_hp         <= aux_t0_drop;
                        md_t0_hdr     <= t0_hdr_d;
                        md_pend       <= 1'b1;
                        wds_q         <= 1'b1;
                        wcont_q       <= |aux_t0_wr[5:1];
                        req_state     <= REQ_T0_IMM;
                    end
                end

                // One realigned 64 B staging write per entry; the header goes on the md
                // path with the first write (md_pend), like type1.
                req_state[S_T0_IMM]: begin
                    if (data_flit_valid && tx_buf_imm_grant && req_wr_grant) begin
                        req_wr_offset <= req_wr_offset + 1;
                        md_pend       <= 1'b0;
                        wds_q         <= (t0_rem_flits != 6'd1);      // stay T0_IMM : T0_DONE
                        wcont_q       <= (t0_rem_flits > 6'd2);       // rem-1 >= 2
                        t0_rem_flits  <= t0_rem_flits - 1'b1;
                        if (t0_rem_flits == 6'd1) begin
                            req_state <= REQ_T0_DONE;
                            // last write entry carries the next packet's header (unless that
                            //   comes as a header-only entry, or this is the batch's last packet)
                            if (!t0_hp && !t0_last_r) begin
                                t0_rem_flits <= aux_t0_wr;
                                t0_hp        <= aux_t0_drop;
                                md_t0_hdr    <= t0_hdr_d;
                                md_pend      <= 1'b1;
                            end
                        end
                    end
                end

                req_state[S_T0_DONE]: begin
                    req_pkt_count <= req_pkt_count + 1;
                    if (t0_last_r) begin
                        req_state    <= REQ_T0_COMPL;
                        suffix_vaddr <= compl_addr;
                    end else
                        req_state <= REQ_ALLOC_T0;
                    t0_last_r <= (req_pkt_count == batch_m2);
                end

                req_state[S_T0_COMPL]: begin
                    if (t0_hp && data_flit_valid) t0_hp <= 1'b0;   // trailing header-only entry
                    if (mem_req_ready && !t0_hp) begin
                        req_state <= REQ_IDLE;
                        req_pkt_count <= 0;
                        req_pkt_sent  <= 0;
                        req_pkt_sent_p1 <= {{(BCNT_W-1){1'b0}}, 1'b1};
                        req_pkt_sent_p2 <= {{(BCNT_W-1){1'b0}}, 2'd2};
                        group_pkt_idx <= 0;
                        group_pkt_idx_p1 <= 2'd1;
                        group_pkt_idx_p2 <= 2'd2;
                    end
                end

                req_state[S_T1_META]: begin
                    if (data_flit_valid) begin
                        group_pkt_idx <= 0;
                        group_pkt_idx_p1 <= 2'd1;
                        group_pkt_idx_p2 <= 2'd2;
                        cur_imm_len      <= data_flit_data[2*PKT_LEN_W-1 -: PKT_LEN_W];
                        cur_suffix_addr  <= data_flit_data[META_W-1 -: VADDR_W];
                        suffix_vaddr     <= data_flit_data[META_W-1 -: VADDR_W];
                        // Exact only when imm == 0 (the only case consumed next cycle);
                        // otherwise corrected one cycle later in S_T1_IMM (mc_ld_d).
                        // Values are precomputed by cmd_queue (data_flit_aux).
                        cur_suffix_flits <= aux_sfx;
                        cur_sfx_is0      <= aux_sfx_is0;
                        t1_rem_flits     <= aux_t1_rem;
                        t1_rem_nz        <= ~aux_imm_is0;
                        wds_q            <= ~aux_imm_is0;              // T1_IMM(nz=1) : T1_MDO
                        md_pend          <= 1'b1;
                        if (aux_imm_is0)
                            req_state <= REQ_T1_MDO;
                        else
                            req_state <= REQ_T1_IMM;
                    end
                end

                req_state[S_T1_IMM]: begin
                    // Packet-0 suffix count correction (imm != 0) from registered fields;
                    // cur_suffix_flits is first consumed at least one cycle later.
                    if (mc_ld_d) begin
                        cur_suffix_flits <= grp_sfx_d[0][10:6] + {4'd0, |grp_sfx_d[0][5:0]};
                        cur_sfx_is0      <= (grp_pkt_lo[0] == grp_imm_lo[0]);
                    end
                    if (data_flit_valid && tx_buf_imm_grant && req_wr_grant) begin
                        req_wr_offset <= req_wr_offset + 1;
                        md_pend       <= 1'b0;
                        if (t1_rem_flits == 6'd1)
                            req_state <= REQ_T1_SUFFIX;
                        t1_rem_flits <= t1_rem_flits - 1'b1;
                        t1_rem_nz    <= (t1_rem_flits != 6'd1);   // != 0 after decrement
                        wds_q        <= (t1_rem_flits != 6'd1);   // stays in T1_IMM with nz=1
                    end
                end

                // Header-only write (imm = 0 B). The SRAM also gets a dummy write at offset 0,
                // which the first suffix response overwrites (the suffix read is issued only
                // after this state). The offset is not advanced.
                req_state[S_T1_MDO]: begin
                    if (mc_ld_d) begin
                        cur_suffix_flits <= grp_sfx_d[0][10:6] + {4'd0, |grp_sfx_d[0][5:0]};
                        cur_sfx_is0      <= (grp_pkt_lo[0] == grp_imm_lo[0]);
                    end
                    if (tx_buf_imm_grant && req_wr_grant) begin
                        md_pend   <= 1'b0;
                        req_state <= REQ_T1_SUFFIX;
                    end
                end

                req_state[S_T1_SUFFIX]: begin
                    if (cur_sfx_is0 || (mem_req_ready && sfx_armed)) begin
                        // carry-select advance: shift the precomputed shadows
                        group_pkt_idx    <= group_pkt_idx_p1;
                        group_pkt_idx_p1 <= group_pkt_idx_p2;
                        group_pkt_idx_p2 <= (group_pkt_idx_p2 == 2'd3) ? 2'd0 : (group_pkt_idx_p2 + 1'b1);

                        req_pkt_sent     <= req_pkt_sent_p1;
                        req_pkt_sent_p1  <= req_pkt_sent_p2;
                        req_pkt_sent_p2  <= req_pkt_sent_p2 + 1'b1;

                        if (group_pkt_idx == 2'd3) begin
                            if (t1_last_r)
                                req_state <= REQ_WAIT;
                            else
                                req_state <= REQ_ALLOC_T1;
                        end else
                            req_state <= REQ_ALLOC_T1;
                        t1_last_r <= (req_pkt_sent == batch_m2);
                    end
                end

                req_state[S_WAIT]: begin
                    if (wait_done2) begin
                        req_state    <= REQ_T1_COMPL;
                        suffix_vaddr <= compl_addr;
                    end
                end

                req_state[S_T1_COMPL]: begin
                    if (mem_req_ready) begin
                        req_state <= REQ_IDLE;
                        req_pkt_count <= 0;
                        req_pkt_sent  <= 0;
                        req_pkt_sent_p1 <= {{(BCNT_W-1){1'b0}}, 1'b1};
                        req_pkt_sent_p2 <= {{(BCNT_W-1){1'b0}}, 2'd2};
                        group_pkt_idx <= 0;
                        group_pkt_idx_p1 <= 2'd1;
                        group_pkt_idx_p2 <= 2'd2;
                    end
                end

                default: begin req_state <= REQ_IDLE; wds_q <= 1'b0; wcont_q <= 1'b0; end
            endcase
        end
    end

`ifndef SYNTHESIS
    // Companion check: wds_q must match the state decode every cycle.
    always @(posedge clk) if (rst_n) begin
        if (wds_q !== (st_t0_imm || (st_t1_imm && t1_rem_nz))) begin
            $display("[FAIL] wds_q companion mismatch core %0d @%0t", CORE_ID, $time); $finish;
        end
        // Type0 PktLen must exceed 56 B (Ethernet >= 64 B), so a header taken from a
        // last write entry never belongs to a 1-write packet (its md would be overwritten).
        if (is_t0_r && (st_t0_meta || (st_t0_imm && (t0_rem_flits == 6'd1) && !t0_hp && !t0_last_r))
            && data_flit_valid && data_flit_ready && (data_flit_data[15:0] <= 16'd56)) begin
            $display("[FAIL] type0 PktLen %0d <= 56 core %0d @%0t", data_flit_data[15:0], CORE_ID, $time); $finish;
        end
        if (st_t0_imm && md_pend && data_flit_valid && tx_buf_imm_grant && (req_wr_offset != 5'd0)) begin
            $display("[FAIL] type0 header not on the first write core %0d @%0t", CORE_ID, $time); $finish;
        end
        if (wcont_q !== (st_t0_imm && (t0_rem_flits >= 6'd2))) begin
            $display("[FAIL] wcont_q companion mismatch core %0d @%0t", CORE_ID, $time); $finish;
        end
        if (req_wr_want && alloc_active) begin
            $display("[FAIL] imm_req/alloc overlap core %0d @%0t", CORE_ID, $time); $finish;
        end
    end
`endif
endmodule
