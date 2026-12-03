// rx_deliv_engine.v - RX delivery engine, the single 512 b datapath
//
// Pulls each record from the ring as a 128 B window, rotates the payload so every
// mbuf write is one 64 B-aligned beat, accumulates 16 B metadata quadrants per
// core into 64 B lines, and drives the NoC write port. The batch managers
// upstream carry control only.
//
// Rotate offset is constant per record: payload beat k covers absolute chunks
// c0+4k .. c0+4k+3 with c0 = 4*rw+coff+1, so the offset inside the window is
// coff+1 for every beat and the window base is rw+k. The select is latched once
// per record, consecutive bases alternate bank parity (no bank conflict), and the
// largest chunk touched (4*rw+coff+4) always lies inside {rw+k, rw+k+1}.
//
// Every output beat comes from exactly one issue (ring pull, metadata RF read, or
// synthesized completion), so the RD_LAT pipe, skid credit and NoC port are shared.
// Metadata: 64 cores x META_PP=4 lines x 64 B, one 128 b quadrant written per
// packet with no read-modify-write; a line is flushed every 4 packets. With only
// 2 lines per core, large batches would overwrite a group before it drains.
module rx_deliv_engine #(
    parameter NC        = 64,
    parameter FLIT_W    = 512,
    parameter AW        = 9,        // ring word address
    parameter RID_W     = 7,
    parameter VADDR_W   = 64,
    parameter DESC_W    = 107,
    parameter RD_LAT    = 2,
    parameter FD        = 4,        // skid depth, must be >= RD_LAT+1
    parameter OAW       = 2         // log2(FD)
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // descriptor in (from the 8:1 tree)
    input  wire                  desc_valid,
    output wire                  desc_ready,
    input  wire [DESC_W-1:0]     desc_payload,
    input  wire [5:0]            desc_core,     // arbiter winner index = core
    // Registered factored one-hot of desc_core from the arbiter (RADIX 8 tree):
    // [15:8] = one-hot of core[5:3] (join grant), [7:0] = one-hot of core[2:0] (leaf index)
    input  wire [15:0]           desc_core_oh,

    // ring copy A: 128 B window
    output wire                  en_rd_en,
    output wire [AW-1:0]         en_rd_word,
    input  wire [2*FLIT_W-1:0]   en_rd_win,

    // ring record retire
    output wire                  rec_done_valid,
    output wire [RID_W-1:0]      rec_done_id,

    // NoC write port (the only wide output)
    output wire                  mem_wr_valid,
    input  wire                  mem_wr_ready,
    output wire [VADDR_W-1:0]    mem_wr_vaddr,
    output wire [15:0]           mem_wr_len,
    output wire [FLIT_W-1:0]     mem_wr_data
);
    localparam MPPW = 2;                       // log2(META_PP), META_PP=4
    localparam MAW  = 6 + MPPW;                // meta RF address = {core, line}

    // Descriptor unpack: {typ[2], rid[7], ring_word[9], coff[2], len[16], dest[64]}
    // = 100 b. The core comes from the arbiter index, not the payload.
    wire [VADDR_W-1:0] d_dest  = desc_payload[63:0];
    wire [15:0]        d_len   = desc_payload[79:64];
    wire [1:0]         d_coff  = desc_payload[81:80];
    wire [8:0]         d_rw    = desc_payload[90:82];
    wire [RID_W-1:0]   d_rid   = desc_payload[97:91];
    wire [5:0]         d_core  = desc_core;
    wire [1:0]         d_typ   = desc_payload[99:98];
    localparam [1:0] T_PKT=2'd0, T_COMPL=2'd1, T_CFG=2'd2;

    // PKT descriptor: d_len = {meta_seq[3:0], pkt_len[11:0]}
    wire [5:0]  beats_of = d_len[11:6] + {5'd0, |d_len[5:0]};
    wire [15:0] tail_of  = (d_len[5:0] == 6'd0) ? 16'd64 : {10'd0, d_len[5:0]};
    wire [3:0]  mseq_of  = d_len[15:12];

    // Current record registers
    reg [VADDR_W-1:0] cur_dest;
    reg [2:0]         cur_rot;                 // coff+1, constant per record
    reg [1:0]         cur_coff;
    reg [AW-1:0]      cur_rw;
    reg [RID_W-1:0]   cur_rid;
    reg [5:0]         cur_core;
    reg [5:0]         beat_idx, beats_tot;
    reg [15:0]        cur_tail;
    reg [15:0]        cmpl_cnt;
    reg [3:0]         cur_mseq;                // metadata sequence (used on beat 0 only)

    // Metadata bookkeeping. The per-core sequence comes from the batch manager in
    // the descriptor (meta_seq) and travels down the delay pipe:
    //   [1:0] = quadrant within the 64 B group, [3:2] = ping-pong line.
    // Flush requests are queued with their own destination:
    //     {dest[63:0], core[5:0], line[1:0], nq[2:0]}
    localparam MAW_F = VADDR_W + 11;
    reg  [MAW_F-1:0] ma_mem [0:7];
    reg  [2:0]       ma_wp, ma_rp;
    reg  [3:0]       ma_cnt;
    // mv_q is a registered companion of (ma_cnt != 0), updated with ma_cnt
    reg              mv_q;
    wire             ma_valid = mv_q;
    wire [MAW_F-1:0] ma_head  = ma_mem[ma_rp];
    wire [VADDR_W-1:0] ma_dest = ma_head[MAW_F-1 -: VADDR_W];
    wire [5:0]       ma_core   = ma_head[10:5];
    wire [1:0]       ma_line   = ma_head[4:3];
    wire [2:0]       ma_nq     = ma_head[2:0];

    // Per-core metadata destination pointer table (64 x 64 b). It is set once per
    // batch by a CFG descriptor and advanced by 64 after every group flush, so no
    // descriptor is spent per flush. The gd_v delay that covers the metadata RF
    // write latency also covers this table's read latency.
    localparam MDW = VADDR_W + 8;          // {dest, core, line}
    reg  [2:0]     gd_v;                   // group-done, delayed to cover RD_LAT
    reg  [7:0]     gd_s [0:2];             // {core[5:0], line[1:0]}
    // RD_LAT=2: a read issued with grp_done at t returns at t+2, i.e. when
    // gd_v[1] is high, not gd_v[2].
    wire           gd_wb = gd_v[1];        // pointer write-back cycle (table write port busy)

    wire              mp_rd_en;
    wire [5:0]        mp_rd_addr;
    wire [VADDR_W-1:0] mp_rd_data;
    wire              mp_wr_en;
    wire              fetch_cfg;             // forward declaration (used by the mp write enables)
    wire [5:0]        mp_wr_addr;
    wire [VADDR_W-1:0] mp_wr_data;

    // Implemented as flops: 512 B is too small for a useful SRAM macro. The read
    // index (r_core) and write-back index (gd_s[1]) are registers in the return and
    // delay stages, so the 64:1 read mux stays out of the fetch cone. The read is
    // registered twice to match the RD_LAT=2 timing the delay pipe assumes.
    reg [VADDR_W-1:0] mp [0:NC-1];
    // Per-entry CFG write enables come from the arbiter's registered one-hot instead of a
    // decode of d_core. The one-hot passes one gate (& rst_n) before fanning out, and each
    // entry's enable is its own kept net.
    wire [15:0] dco_g = desc_core_oh & {16{rst_n}};
    (* keep *) wire [NC-1:0] mp_cfg_we;
    genvar gmq;
    generate for (gmq = 0; gmq < NC; gmq = gmq + 1) begin : g_mpwe
        assign mp_cfg_we[gmq] = fetch_cfg & dco_g[8 + (gmq>>3)] & dco_g[gmq & 7];
    end endgenerate
    reg [VADDR_W-1:0] mp_rd_q1, mp_rd_q2;
    reg [VADDR_W-1:0] mp_p64_q2;           // mp_rd_q1 + 64, so the write-back has no adder
    assign mp_rd_data = mp_rd_q2;

    // mp_rd_q1 + 64 = bits [63:6] + 1, written as a carry-select over 4 chunks: each chunk
    // is incremented in parallel and selected by the all-ones flags of the lower chunks,
    // instead of one 58-bit carry chain.
    wire [57:0] mp_u  = mp_rd_q1[63:6];
    wire [14:0] mp_c0 = mp_u[14:0],  mp_c1 = mp_u[29:15], mp_c2 = mp_u[44:30];
    wire [12:0] mp_c3 = mp_u[57:45];
    wire        mp_a0 = &mp_c0, mp_a1 = &mp_c1, mp_a2 = &mp_c2;
    wire [57:0] mp_inc = { (mp_a0 & mp_a1 & mp_a2) ? (mp_c3 + 13'd1) : mp_c3,
                           (mp_a0 & mp_a1)         ? (mp_c2 + 15'd1) : mp_c2,
                           mp_a0                   ? (mp_c1 + 15'd1) : mp_c1,
                                                      mp_c0 + 15'd1 };
    wire [VADDR_W-1:0] mp_p64_cs = {mp_inc, mp_rd_q1[5:0]};

    integer mq;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (mq=0; mq<NC; mq=mq+1) mp[mq] <= {VADDR_W{1'b0}};
            mp_rd_q1 <= {VADDR_W{1'b0}}; mp_rd_q2 <= {VADDR_W{1'b0}}; mp_p64_q2 <= 64;
        end else begin
            if (mp_rd_en) mp_rd_q1 <= mp[mp_rd_addr];
            mp_rd_q2 <= mp_rd_q1;
            mp_p64_q2 <= mp_p64_cs;   // == mp_rd_q1 + 64
            for (mq=0; mq<NC; mq=mq+1)
                // gd_wb and fetch_cfg are exclusive (fetch_ok blocks CFG while gd_wb), so AND-OR
                if ((gd_wb & (gd_s[1][7:2] == mq[5:0])) | mp_cfg_we[mq])
                    mp[mq] <= mp_wr_data;
        end
    end

    // Cycles since the last metadata RF write (drain indicator only; flush timing
    // is guaranteed by the gd_v delay).
    reg [2:0] meta_quiet;

    // Issue FSM
    localparam [4:0] E_FETCH=5'b00001, E_PAY=5'b00010,
                     E_CWAIT=5'b01000, E_CMPL=5'b10000;
    reg [4:0] est;
    reg [2:0] credit;                          // output skid credit

    wire out_fire;
    wire pipe_busy = (credit != FD[2:0]);      // anything issued but not yet on the wire

    // hc_q is a registered companion of (credit != 0), updated with credit
    reg  hc_q;
    wire has_cred = hc_q;
    wire ma_ready = has_cred;                    // delay pipe already guaranteed timing
    wire ma_go    = ma_valid && ma_ready;

    // desc_ready does not depend on desc_valid (fire is unchanged), so arbiter
    // outputs do not loop back into arbiter control. Fetch requires an empty flush
    // queue and a skid credit; CFG additionally waits out a pointer write-back
    // (gd_wb), since both use the pointer table write port. Queued flushes drain
    // via iss_meta_fq and credits return via mem_wr_ready, so this cannot deadlock.
    wire fetch_base = (est==E_FETCH) && !ma_valid && has_cred;
    wire fetch_ok   = fetch_base && (!(d_typ==T_CFG) || !gd_wb);
    assign fetch_cfg = fetch_ok && desc_valid && (d_typ==T_CFG);   // (declared above)
    wire iss_meta_fq= ((est==E_FETCH) || (est==E_CWAIT)) && ma_go;     // from queue
    wire ma_push    = gd_v[1];        // group-done + RD_LAT -> address ready
    wire fetch_pkt  = fetch_ok && desc_valid && (d_typ==T_PKT);
    wire fetch_cmpl = fetch_ok && desc_valid && (d_typ==T_COMPL);
    assign desc_ready = fetch_ok;

    // The first payload beat is issued in the fetch cycle itself, so a 1-beat
    // (64 B) packet costs exactly one engine cycle.
    wire iss_p0     = fetch_pkt;                       // beat 0, straight off the descriptor
    wire iss_pn     = (est==E_PAY) && has_cred;    // whole record proved safe at fetch
    wire iss_pay    = iss_p0 || iss_pn;
    // Flushes are also served from E_CWAIT: a flush request can enter the queue
    // after a COMPL descriptor was fetched, and E_CWAIT must drain it to avoid a
    // circular wait.
    wire iss_meta   = iss_meta_fq;
    wire iss_cmpl   = (est==E_CMPL) && has_cred;
    wire iss_any    = iss_pay || iss_meta || iss_cmpl;

    // Beat source select: beat 0 reads the descriptor directly, later beats
    // read the registers latched from it.
    wire [1:0]         sc_coff = iss_p0 ? d_coff   : cur_coff;
    wire [2:0]         sc_rot  = iss_p0 ? ({1'b0, d_coff} + 3'd1) : cur_rot;
    wire [5:0]         sc_core = iss_p0 ? d_core   : cur_core;
    wire [RID_W-1:0]   sc_rid  = iss_p0 ? d_rid    : cur_rid;
    wire [15:0]        sc_tail = iss_p0 ? tail_of  : cur_tail;
    wire [AW-1:0]      sc_rw   = iss_p0 ? d_rw     : cur_rw;

    // Ring read (payload). On beat 0 the beat offset is 0, so d_rw is used
    // directly and the adder sits only on the register-fed iss_pn side.
    wire [AW-1:0] win_base = iss_p0 ? sc_rw
                                    : (cur_rw + {{(AW-6){1'b0}}, beat_idx});
    // beats_of == 1  <=>  d_len[11:6]==0 && |d_len[5:0]  ||  d_len[11:6]==1 && !|d_len[5:0]
    // (decoded directly from d_len bits, no adder)
    wire bo_is1  = (d_len[11:6] == 6'd0) ? (|d_len[5:0])
                                         : ((d_len[11:6] == 6'd1) && ~(|d_len[5:0]));
    wire pn_last = ((beat_idx + 6'd1) == beats_tot);
    wire s_last  = iss_p0 ? bo_is1 : pn_last;
    assign en_rd_en   = iss_pay;
    assign en_rd_word = win_base;

    // Metadata RF
    wire [5:0]         m_core = ma_core;
    wire [1:0]         m_line = ma_line;
    wire [2:0]         m_nq   = ma_nq;
    wire [VADDR_W-1:0] m_dest = ma_dest;

    wire              mrf_wr_en;
    wire [MAW-1:0]    mrf_wr_addr;
    wire [FLIT_W-1:0] mrf_wr_data;
    wire [3:0]        mrf_wr_mask;
    wire [FLIT_W-1:0] mrf_rd_data;

    rx_pkt_sram #(.AW(MAW), .DW(FLIT_W), .WORD_W(128), .RD_LAT(RD_LAT), .WR_LAT(2))
    u_meta_rf (.clk(clk),
        .wr_en(mrf_wr_en), .wr_addr(mrf_wr_addr), .wr_data(mrf_wr_data), .wr_wmask(mrf_wr_mask),
        .rd_en(iss_meta),  .rd_addr({m_core, m_line}), .rd_data(mrf_rd_data));

    // Issue -> return side channel, delayed by RD_LAT to meet the SRAM data:
    //   {cnt[15:0], sel[1:0], rot[2:0], coff[1:0], mseq[3:0], dest, len[15:0],
    //    core[5:0], rid, beat0, retire}
    localparam SBW = 16+4+2+3+2+VADDR_W+16+6+RID_W+1+1;

    wire [1:0] s_sel = iss_pay ? 2'd0 : iss_meta ? 2'd1 : 2'd2;
    // beat 0 uses d_dest as-is; the adder serves iss_pn only
    wire [VADDR_W-1:0] pay_dest = iss_p0 ? d_dest
                                         : (cur_dest + {{(VADDR_W-12){1'b0}}, beat_idx, 6'd0});
    wire [VADDR_W-1:0] s_dest = iss_pay  ? pay_dest :
                                iss_meta ? m_dest : cur_dest;
    wire [15:0] s_len = iss_pay  ? (s_last ? sc_tail : 16'd64) :
                        iss_meta ? {9'd0, m_nq, 4'd0}        // nquad * 16 B
                                 : 16'd64;
    wire s_beat0  = iss_pay && (iss_p0 || (beat_idx == 6'd0));
    wire s_retire = iss_pay && s_last;

    wire [3:0] sc_mseq = iss_p0 ? mseq_of : cur_mseq;
    wire [SBW-1:0] s_in = {cmpl_cnt, s_sel, sc_rot, sc_coff, sc_mseq, s_dest, s_len,
                           sc_core, sc_rid, s_beat0, s_retire};

    reg  [SBW-1:0]   sb [0:RD_LAT-1];
    reg  [RD_LAT-1:0] sv;

    wire             r_v    = sv[RD_LAT-1];
    wire [SBW-1:0]   r_s    = sb[RD_LAT-1];
    wire [15:0]      r_cnt  = r_s[SBW-1  -: 16];
    wire [1:0]       r_sel  = r_s[SBW-17 -: 2];
    wire [2:0]       r_rot  = r_s[SBW-19 -: 3];
    wire [1:0]       r_coff = r_s[SBW-22 -: 2];
    wire [VADDR_W-1:0] r_dest = r_s[(16+6+RID_W+2) +: VADDR_W];
    wire [15:0]      r_len  = r_s[(6+RID_W+2) +: 16];
    wire [5:0]       r_core = r_s[(RID_W+2) +: 6];
    wire [RID_W-1:0] r_rid  = r_s[2 +: RID_W];
    wire             r_beat0  = r_s[1];
    wire             r_retire = r_s[0];

    // rotate: 4 consecutive chunks at offset rot
    wire [FLIT_W-1:0] rot_pay = (r_rot == 3'd1) ? en_rd_win[1*128 +: 512] :
                                (r_rot == 3'd2) ? en_rd_win[2*128 +: 512] :
                                (r_rot == 3'd3) ? en_rd_win[3*128 +: 512] :
                                                  en_rd_win[4*128 +: 512];
    // split: chunk coff of the window is the metadata
    wire [127:0] meta_chunk = (r_coff == 2'd0) ? en_rd_win[0*128 +: 128] :
                              (r_coff == 2'd1) ? en_rd_win[1*128 +: 128] :
                              (r_coff == 2'd2) ? en_rd_win[2*128 +: 128] :
                                                 en_rd_win[3*128 +: 128];

    wire [3:0] r_mc = r_s[SBW-24 -: 4];      // metadata sequence from the pipe
    wire       grp_done = mrf_wr_en && (r_mc[1:0] == 2'd3);
    // read the pointer as soon as the group completes; RD_LAT lines up with the
    // same 3-cycle delay that guarantees the metadata RF write has landed
    assign mp_rd_en   = grp_done;
    assign mp_rd_addr = r_core;
    assign mp_wr_en   = gd_wb || fetch_cfg;
    assign mp_wr_addr = gd_wb ? gd_s[1][7:2] : d_core;
    assign mp_wr_data = gd_wb ? mp_p64_q2 : d_dest;
    assign mrf_wr_en   = r_v && (r_sel == 2'd0) && r_beat0;
    assign mrf_wr_addr = {r_core, r_mc[3:2]};
    assign mrf_wr_data = {4{meta_chunk}};                    // the lane mask picks one
    assign mrf_wr_mask = (r_mc[1:0] == 2'd0) ? 4'b0001 :
                         (r_mc[1:0] == 2'd1) ? 4'b0010 :
                         (r_mc[1:0] == 2'd2) ? 4'b0100 : 4'b1000;

    // Per-core completion barrier. A completion for core c only has to be ordered
    // behind core c's own writes. The output path is strictly in order, so any beat
    // issued before the completion leaves mem_wr first; the only hazard is a
    // metadata flush that is detected but not yet issued. Two disjoint windows:
    //     pipe_b0_core : iss_pay(beat0) -> grp_done   (still inside the RD_LAT pipe)
    //     cpend[c]     : grp_done       -> iss_meta   (flush owed, not yet issued)
    // All indices are registers (r_core / ma_core / cur_core). cpend[cur_core] is
    // read as a per-core nonzero flag ANDed with a registered one-hot and OR-reduced,
    // instead of a 64:1 mux.
    reg  [3:0]    cpend    [0:NC-1];
    reg  [NC-1:0] cpend_nz;              // per-core (cpend != 0)
    reg  [NC-1:0] cur_core_oh;           // one-hot of cur_core, registered at fetch_cmpl
    wire          cpend_cur_nz = |(cpend_nz & cur_core_oh);

    integer pk;
    reg pipe_b0_core;
    always @* begin
        pipe_b0_core = 1'b0;
        for (pk = 0; pk < RD_LAT; pk = pk + 1)
            if (sv[pk] && sb[pk][1] && (sb[pk][SBW-17 -: 2] == 2'd0)
                       && (sb[pk][(RID_W+2) +: 6] == cur_core))
                pipe_b0_core = 1'b1;
    end
    wire cmpl_clear = !pipe_b0_core && !cpend_cur_nz;

    assign rec_done_valid = r_v && (r_sel == 2'd0) && r_retire;
    assign rec_done_id    = r_rid;

    // Output skid: depth >= RD_LAT+1 so reads already in flight survive a
    // mem_wr_ready deassertion.
    localparam OW = FLIT_W + VADDR_W + 16;
    reg [OW-1:0]  o_mem [0:FD-1];
    reg [OAW-1:0] o_wp, o_rp;
    reg [OAW:0]   o_cnt;

    wire [FLIT_W-1:0] r_data = (r_sel == 2'd0) ? rot_pay :
                               (r_sel == 2'd1) ? mrf_rd_data :
                                                 {{(FLIT_W-16){1'b0}}, r_cnt};
    wire o_push = r_v;
    wire [OW-1:0] o_head = o_mem[o_rp];

    assign mem_wr_valid = (o_cnt != 0);
    assign mem_wr_data  = o_head[OW-1 -: FLIT_W];
    assign mem_wr_vaddr = o_head[16 +: VADDR_W];
    assign mem_wr_len   = o_head[15:0];
    assign out_fire     = mem_wr_valid && mem_wr_ready;

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            est <= E_FETCH; credit <= FD[2:0]; hc_q <= (FD != 0); mv_q <= 1'b0;
            for (i=0; i<NC; i=i+1) cpend[i] <= 4'd0;
            cpend_nz <= {NC{1'b0}}; cur_core_oh <= {NC{1'b0}};
            cur_dest<=0; cur_rot<=0; cur_coff<=0; cur_rw<=0;
            cur_rid<=0; cur_core<=0; beat_idx<=0; beats_tot<=0; cur_tail<=0; cmpl_cnt<=0;
            cur_mseq<=4'd0;
            sv <= 0; meta_quiet <= 0;
            ma_wp<=0; ma_rp<=0; ma_cnt<=0; gd_v<=3'd0;
            for (i=0;i<3;i=i+1) gd_s[i] <= 8'd0;
            o_wp<=0; o_rp<=0; o_cnt<=0;
            for (i=0;i<RD_LAT;i=i+1) sb[i] <= {SBW{1'b0}};
        end else begin
            // issue side channel
            sv    <= {sv[RD_LAT-2:0], iss_any};
            sb[0] <= s_in;
            for (i=1;i<RD_LAT;i=i+1) sb[i] <= sb[i-1];

            // skid credit
            case ({iss_any, out_fire})
                2'b10: begin credit <= credit - 1'b1; hc_q <= (credit != 3'd1); end
                2'b01: begin credit <= credit + 1'b1; hc_q <= 1'b1; end
                default: ;
            endcase

            // metadata write bookkeeping
            if (mrf_wr_en) begin
                meta_quiet   <= 3'd4;
            end else if (meta_quiet != 0) begin
                meta_quiet   <= meta_quiet - 3'd1;
            end

            // group-done delay (covers meta RF write + pointer table read)
            gd_v    <= {gd_v[1:0], grp_done};
            gd_s[0] <= {r_core, r_mc[3:2]};
            gd_s[1] <= gd_s[0];
            gd_s[2] <= gd_s[1];

            // flush address FIFO
            if (ma_push) begin
                ma_mem[ma_wp] <= {mp_rd_data, gd_s[1][7:2], gd_s[1][1:0], 3'd4};
                ma_wp <= ma_wp + 3'd1;
            end
            if (iss_meta_fq) ma_rp <= ma_rp + 3'd1;
            case ({ma_push, iss_meta_fq})
                2'b10: begin ma_cnt <= ma_cnt + 4'd1; mv_q <= 1'b1; end
                2'b01: begin ma_cnt <= ma_cnt - 4'd1; mv_q <= (ma_cnt != 4'd1); end
                default: ;
            endcase

            // per-core flush-owed counter, Shannon-split on the decrement enable
            // (iss_meta & head core): both outcomes are formed without iss_meta,
            // which only drives the final select.
            for (i = 0; i < NC; i = i + 1) begin
                if (iss_meta && (ma_core == i[5:0])) begin
                    cpend[i]    <= (grp_done && (r_core == i[5:0])) ? cpend[i] : (cpend[i] - 4'd1);
                    cpend_nz[i] <= (grp_done && (r_core == i[5:0])) ? cpend_nz[i] : (cpend[i] != 4'd1);
                end else if (grp_done && (r_core == i[5:0])) begin
                    cpend[i]    <= cpend[i] + 4'd1;
                    cpend_nz[i] <= 1'b1;
                end
            end

            // output skid
            if (o_push) begin o_mem[o_wp] <= {r_data, r_dest, r_len}; o_wp <= o_wp + 1'b1; end
            if (out_fire) o_rp <= o_rp + 1'b1;
            case ({o_push, out_fire})
                2'b10: o_cnt <= o_cnt + 1'b1;
                2'b01: o_cnt <= o_cnt - 1'b1;
                default: ;
            endcase

            // FSM
            case (est)
                E_FETCH: begin
                    if (fetch_cfg) begin
                        // pointer table write is wired above; nothing else to do
                    end else if (fetch_pkt) begin
                        cur_dest  <= d_dest;
                        cur_rot   <= {1'b0, d_coff} + 3'd1;
                        cur_coff  <= d_coff;   cur_rw   <= d_rw;
                        cur_rid   <= d_rid;    cur_core <= d_core;
                        beats_tot <= beats_of; cur_tail <= tail_of;
                        cur_mseq  <= mseq_of;
                        // beat 0 was just issued by iss_p0, so a single-beat
                        // packet is already done and E_FETCH stays open for the
                        // next descriptor in the very next cycle.
                        beat_idx  <= 6'd1;
                        if (!bo_is1) est <= E_PAY;
                    end else if (fetch_cmpl) begin
                        cur_dest <= d_dest; cmpl_cnt <= d_len; cur_core <= d_core;
                        for (i = 0; i < NC; i = i + 1)        // == 1 << d_core
                            cur_core_oh[i] <= dco_g[8 + (i>>3)] & dco_g[i & 7];
                        est      <= E_CWAIT;
                    end
                end

                E_PAY: if (iss_pn) begin
                    if (pn_last) est <= E_FETCH;
                    else                              beat_idx <= beat_idx + 6'd1;
                end

                // Wait until this core has no metadata flush in flight or owed,
                // then issue the completion. mem_wr is fire-and-forget on ready,
                // so the drain is a few cycles. With batch_size = 0 (mod 4) no
                // partial metadata group is left; a slack timeout mid-group would
                // leave one unflushed.
                E_CWAIT: if (cmpl_clear) est <= E_CMPL;

                E_CMPL: if (iss_cmpl) est <= E_FETCH;

                default: est <= E_FETCH;
            endcase
        end
    end
`ifndef SYNTHESIS
    // companion checks: mv_q and hc_q must match their counters
    always @(posedge clk) if (rst_n && ((mv_q !== (ma_cnt != 0)) || (hc_q !== (credit != 0)))) begin
        $display("[FAIL] engine mv_q/hc_q companion mismatch @%0t", $time); $finish;
    end
    // reference model of the per-core flush-owed counter in plain case form
    reg [3:0] cpend_ref [0:NC-1];
    integer ci;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) for (ci=0; ci<NC; ci=ci+1) cpend_ref[ci] <= 4'd0;
        else for (ci=0; ci<NC; ci=ci+1)
            case ({(grp_done && (r_core == ci[5:0])), (iss_meta && (ma_core == ci[5:0]))})
                2'b10: cpend_ref[ci] <= cpend_ref[ci] + 4'd1;
                2'b01: cpend_ref[ci] <= cpend_ref[ci] - 4'd1;
                default: ;
            endcase
    always @(posedge clk) if (rst_n) for (ci=0; ci<NC; ci=ci+1)
        if ((cpend[ci] !== cpend_ref[ci]) || (cpend_nz[ci] !== (cpend_ref[ci] != 0))) begin
            $display("[FAIL] engine cpend Shannon mismatch core %0d @%0t", ci, $time); $finish;
        end
`endif
`ifndef SYNTHESIS
    // The arbiter one-hot must equal the decoded index whenever it is used
    always @(posedge clk) if (rst_n && desc_valid && (desc_core_oh !== {(8'd1 << d_core[5:3]), (8'd1 << d_core[2:0])})) begin
        $display("[FAIL] desc_core_oh mismatch @%0t", $time); $finish;
    end
`endif
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && (mp_p64_cs !== mp_rd_q1 + 64)) begin
        $display("[FAIL] mp_p64 carry-select mismatch @%0t", $time); $finish;
    end
`endif
endmodule
