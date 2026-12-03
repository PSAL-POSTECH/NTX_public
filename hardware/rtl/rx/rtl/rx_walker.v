// rx_walker.v - record boundary decoder and RETA lookup for the RX ring
//
// Streams ring copy B sequentially into a small prefetch FIFO, walks record
// boundaries from each record's metadata chunk, looks up the target core in the
// RETA and pushes a descriptor into that core's FIFO. The input is never stalled.
// Three stages: A decode/advance (the only feedback loop), B RETA lookup and
// one-hot pre-decode, C FIFO-room check and registered handoff to the ring.
//
// Metadata chunk layout:
//   [15:0]  pkt_len (payload bytes)       [63:32] seq
//   [31:16] rss_hash                      [70:64] len_chunks (incl. meta chunk)
//   [71]    is_pad (skip to end of current word)
module rx_walker #(
    parameter NC          = 64,
    parameter FLIT_W      = 512,
    parameter AW          = 9,
    parameter RID_W       = 7,
    parameter LCH_W       = 7,
    parameter CORE_ID_W   = 6,
    parameter RETA_IDX_W  = 7,
    parameter RD_LAT      = 2,
    parameter PFD         = 4,     // prefetch FIFO depth (words)
    parameter NFD         = 4      // per-core descriptor FIFO depth
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // ring copy B read
    output wire                     wk_rd_en,
    output wire [AW-1:0]            wk_rd_addr,
    input  wire [FLIT_W-1:0]        wk_rd_data,
    input  wire [AW-1:0]            commit_word,

    // ring record accounting (registered handoff)
    input  wire                     rec_alloc_ok,
    output reg                      rec_alloc,
    output reg  [LCH_W-1:0]         rec_alloc_len,
    output reg                      rec_alloc_done,   // PAD retires at allocation
    input  wire [RID_W-1:0]         rec_alloc_id,     // unused: walker tracks its own id

    // per-core descriptor output (to RX batch managers)
    output wire [NC-1:0]            wd_valid,
    input  wire [NC-1:0]            wd_ready,
    output wire [NC*34-1:0]         wd_data_flat,     // {rid,ring_word,coff,pkt_len}

    // RETA config
    input  wire                     cfg_reta_wr_en,
    input  wire [RETA_IDX_W-1:0]    cfg_reta_wr_idx,
    input  wire [CORE_ID_W-1:0]     cfg_reta_wr_data
);
    localparam NFW    = 34;
    localparam SLW    = 40;   // per-chunk slot the walker reads: {pad,lch,hash,len}
    localparam W0W    = 4*SLW;
    localparam PFAW   = (PFD <= 2) ? 1 : (PFD <= 4) ? 2 : 3;
    localparam NFAW   = (NFD <= 2) ? 1 : (NFD <= 4) ? 2 : 3;

    // Prefetch: stream copy B sequentially, 1 word/cycle, so SRAM read latency
    // stays outside the boundary loop.
    reg  [AW-1:0]     pf_addr;
    reg  [PFAW:0]     pf_outst;
    reg  [FLIT_W-1:0] pf_mem [0:PFD-1];
    reg  [PFAW-1:0]   pf_wp, pf_rp;
    reg  [PFAW:0]     pf_cnt;

    wire pf_space = ((pf_cnt + pf_outst) < PFD[PFAW:0]);
    wire pf_issue = pf_space && (pf_addr != commit_word);
    assign wk_rd_en   = pf_issue;
    assign wk_rd_addr = pf_addr;

    reg [RD_LAT-1:0] pf_v_d;
    wire pf_push = pf_v_d[RD_LAT-1];

    wire [FLIT_W-1:0] pf_w0 = pf_mem[pf_rp];
    wire [FLIT_W-1:0] pf_w1 = pf_mem[pf_rp + 1'b1];

    // squeeze a 512 b flit down to the four 40 b slots the walker actually reads
    function [W0W-1:0] squeeze;
        input [FLIT_W-1:0] f;
        integer q;
        begin
            for (q=0; q<4; q=q+1)
                squeeze[q*SLW +: SLW] = { f[q*128+71], f[q*128+70 -: 7],
                                          f[q*128+31 -: 16], f[q*128+15 -: 16] };
        end
    endfunction
    wire [W0W-1:0] pf_q0 = squeeze(pf_w0);
    wire [W0W-1:0] pf_q1 = squeeze(pf_w1);

    // Per-core descriptor FIFOs (declared early: stage C reads nf_full)
    reg  [NFW-1:0]  nf_mem [0:NC*NFD-1];
    reg  [NFAW-1:0] nf_wp  [0:NC-1];
    reg  [NFAW-1:0] nf_rp  [0:NC-1];
    reg  [NFAW:0]   nf_cnt [0:NC-1];

    // nf_full is registered and conservative by one slot: a push registered
    // last cycle is still in flight and not yet counted.
    reg  [NC-1:0] nf_full;
    genvar gc;

    // Stage A - decode and advance. This is the only feedback loop in the
    // walker, so nothing else lives here.
    // w0 holds only the 40 b per chunk slot the decode reads, not the payload,
    // to keep the kstep select fanout small.
    reg  [W0W-1:0]    w0;
    reg               w0_valid;
    reg  [AW-1:0]     cur_word;                // ring word index of w0
    reg  [1:0]        coff;                    // chunk offset of the record start
    reg  [LCH_W:0]    pend;                    // words still to step over
    // coff is also kept as a registered one-hot (two copies) for the per-slot selects; each
    // copy is gated with rst_n once before fanning out.
    reg  [3:0]        coff_oh_q, coff_ohd_q;
    wire [3:0]        coff_oh  = coff_oh_q  & {4{rst_n}};
    wire [3:0]        coff_ohd = coff_ohd_q & {4{rst_n}};

    // 4:1 chunk mux off a registered word (one-hot select)
    wire [SLW-1:0] mslot = ({SLW{coff_ohd[0]}} & w0[0*SLW +: SLW]) |
                           ({SLW{coff_ohd[1]}} & w0[1*SLW +: SLW]) |
                           ({SLW{coff_ohd[2]}} & w0[2*SLW +: SLW]) |
                           ({SLW{coff_ohd[3]}} & w0[3*SLW +: SLW]);
    wire [15:0]      m_len  = mslot[15:0];
    wire [15:0]      m_hash = mslot[31:16];
    wire [LCH_W-1:0] m_lch  = mslot[38:32];
    wire             m_pad  = mslot[39];

    // Add before the mux: the add and zero/one tests are done for all four chunk
    // slots in parallel, and coff (a register) only selects the finished result.
    wire [LCH_W-1:0] p_lch [0:3];
    wire             p_pad [0:3];
    wire [LCH_W-1:0] p_efl [0:3];
    wire [LCH_W+2:0] p_nxt [0:3];
    wire             p_sk0 [0:3], p_sk1 [0:3];
    wire [LCH_W:0]   p_skm1[0:3], p_skm2[0:3];
    wire [LCH_W-1:0] p_dl [0:3];
    genvar pq;
    generate for (pq=0; pq<4; pq=pq+1) begin : g_pre
        assign p_lch[pq] = w0[pq*SLW+38 -: 7];
        assign p_pad[pq] = w0[pq*SLW+39];
        assign p_efl[pq] = p_pad[pq] ? (4 - pq) : p_lch[pq];
        assign p_nxt[pq] = pq + {2'b0, p_efl[pq]};
        // sk0/sk1 without an adder (pq is a constant 0..3):
        //   sk0 = (pq + p_efl < 4)      <=> p_efl < 4-pq
        //   sk1 = (4 <= pq + p_efl < 8) <=> 4-pq <= p_efl < 8-pq
        // and PAD fixes sk0=0, sk1=1.
        assign p_sk0[pq] = ~p_pad[pq] &  (p_lch[pq] <  (4 - pq));
        assign p_sk1[pq] =  p_pad[pq] | ((p_lch[pq] >= (4 - pq)) & (p_lch[pq] < (8 - pq)));
        // skip-1 / skip-2 per slot, so the subtract is not serialized after kstep
        assign p_skm1[pq] = p_nxt[pq][LCH_W+2:2] - 1'b1;
        assign p_skm2[pq] = p_nxt[pq][LCH_W+2:2] - 2'd2;
        wire [LCH_W+2:0] p_lp = p_nxt[pq] - 1'b1;      // a_dlast per slot
        assign p_dl[pq] = p_lp[LCH_W+1:2];
    end endgenerate

    // PAD = skip to end of the current word
    wire [LCH_W-1:0] pad_len = ({LCH_W{coff_ohd[0]}} & 7'd4) | ({LCH_W{coff_ohd[1]}} & 7'd3) |
                               ({LCH_W{coff_ohd[2]}} & 7'd2) | ({LCH_W{coff_ohd[3]}} & 7'd1);
    wire [LCH_W-1:0] eff_len = m_pad ? pad_len : m_lch;
    // Commit guard: the walker sees only a record's first chunk, so a descriptor
    // is held until the record's last needed word is committed to the ring.
    // a_dlast = distance in words from the record's first word to that last word.
    wire [LCH_W-1:0] a_dlast  = ({LCH_W{coff_ohd[0]}} & p_dl[0]) | ({LCH_W{coff_ohd[1]}} & p_dl[1]) |
                                ({LCH_W{coff_ohd[2]}} & p_dl[2]) | ({LCH_W{coff_ohd[3]}} & p_dl[3]);

    wire b_ready;                                          // stage B can accept
    wire a_can  = w0_valid && (pend == 0);
    wire a_fire = a_can && b_ready;

    // selected from the pre-added slots (coff is a register, so this mux is the
    // only thing between w0 and the decision)
    wire [LCH_W+2:0] nextc    = ({(LCH_W+3){coff_oh[0]}} & p_nxt[0]) | ({(LCH_W+3){coff_oh[1]}} & p_nxt[1]) |
                                ({(LCH_W+3){coff_oh[2]}} & p_nxt[2]) | ({(LCH_W+3){coff_oh[3]}} & p_nxt[3]);
    wire [LCH_W:0]   skip_new = nextc[LCH_W+2:2];
    // Precomputed per-slot results selected by coff (a register) only.
    wire [LCH_W:0] sn_m1 = ({(LCH_W+1){coff_oh[0]}} & p_skm1[0]) | ({(LCH_W+1){coff_oh[1]}} & p_skm1[1]) |
                           ({(LCH_W+1){coff_oh[2]}} & p_skm1[2]) | ({(LCH_W+1){coff_oh[3]}} & p_skm1[3]);
    wire [LCH_W:0] sn_m2 = ({(LCH_W+1){coff_oh[0]}} & p_skm2[0]) | ({(LCH_W+1){coff_oh[1]}} & p_skm2[1]) |
                           ({(LCH_W+1){coff_oh[2]}} & p_skm2[2]) | ({(LCH_W+1){coff_oh[3]}} & p_skm2[3]);
    wire             sk0      = (coff_oh[0] & p_sk0[0]) | (coff_oh[1] & p_sk0[1]) |
                                (coff_oh[2] & p_sk0[2]) | (coff_oh[3] & p_sk0[3]);
    wire             sk1      = (coff_oh[0] & p_sk1[0]) | (coff_oh[1] & p_sk1[1]) |
                                (coff_oh[2] & p_sk1[2]) | (coff_oh[3] & p_sk1[3]);
    wire [3:0] p_noh [0:3];
    genvar ph;
    generate for (ph=0; ph<4; ph=ph+1) begin : g_noh
        assign p_noh[ph] = 4'b0001 << p_nxt[ph][1:0];
    end endgenerate
    wire [3:0] nxt_oh = ({4{coff_oh[0]}} & p_noh[0]) | ({4{coff_oh[1]}} & p_noh[1]) |
                        ({4{coff_oh[2]}} & p_noh[2]) | ({4{coff_oh[3]}} & p_noh[3]);

    wire [LCH_W:0] need = a_fire ? skip_new : pend;
    // pend -1/-2 and cur_word +1/+2 precomputed from registers
    wire [LCH_W:0] pd_m1 = pend - 1'b1;
    wire [LCH_W:0] pd_m2 = pend - 2'd2;
    wire [AW-1:0]  cw_p1 = cur_word + 1'b1;
    wire [AW-1:0]  cw_p2 = cur_word + 2'd2;
    // kstep = min(2, need, pf_cnt): step over up to two words per cycle. Two is
    // required: 5-chunk records slide 1,1,1,2 words while copy B refills only
    // 1 word/cycle, so the FIFO must be able to give back the burst it absorbed.
    // need==0 / need==1 are precomputed when they come from skip_new; from pend
    // (mid-skip) the compare is on a plain register.
    wire need_is0 = a_fire ? sk0 : (pend == 0);
    wire need_is1 = a_fire ? sk1 : (pend == 1);
    // two-level form of: need_is0 ? 0 : pf0 ? 0 : need_is1 ? 1 : pf1 ? 1 : 2
    wire k0 = need_is0 | (pf_cnt == 0);
    wire k1 = need_is1 | (pf_cnt == 1);
    wire [1:0] kstep = k0 ? 2'd0 : (k1 ? 2'd1 : 2'd2);
    // prime consumes one word without stepping cur_word
    wire [1:0] pf_pop = (!w0_valid) ? ((pf_cnt != 0) ? 2'd1 : 2'd0) : kstep;

    // Stage B - RETA lookup, then pre-decode the core one-hot.
    // Two entries, so b_ready depends only on B's own count and stage C's
    // FIFO-room reduction does not reach back into stage A's advance.
    localparam BW = 16+16+AW+2+LCH_W+LCH_W+1;
    reg  [BW-1:0]    b0, b1;
    reg              b_wsel, b_rsel;
    reg  [1:0]       b_cnt;
    wire             b_full = (b_cnt == 2'd2);
    wire             b_v    = (b_cnt != 2'd0);
    wire [BW-1:0]    b_hd   = b_rsel ? b1 : b0;

    // b_rsel_h: copy of b_rsel used only to pick the RETA index, so the lookup does
    // not start behind b_rsel's BW-wide fanout. Updated with a different expression
    // (XOR) so synthesis keeps it as a separate flop.
    reg              b_rsel_h;
    reg  [7:0]       b0_hi, b1_hi;        // pre-decoded RETA index of b0/b1
    reg  [15:0]      b0_lo, b1_lo;
    wire [15:0]      b_hash  = b_rsel_h ? b1[BW-1 -: 16] : b0[BW-1 -: 16];
    wire [15:0]      b_len   = b_hd[BW-17 -: 16];
    wire [AW-1:0]    b_word  = b_hd[(2+LCH_W+LCH_W+1) +: AW];
    wire [1:0]       b_coff  = b_hd[(LCH_W+LCH_W+1) +: 2];
    wire [LCH_W-1:0] b_lch   = b_hd[(LCH_W+1) +: LCH_W];
    wire [LCH_W-1:0] b_dlast = b_hd[1 +: LCH_W];
    wire             b_pad   = b_hd[0];

    reg [CORE_ID_W-1:0] reta [0:(1<<RETA_IDX_W)-1];
    integer rr;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) for (rr=0; rr<(1<<RETA_IDX_W); rr=rr+1) reta[rr] <= rr[CORE_ID_W-1:0];
        else if (cfg_reta_wr_en) reta[cfg_reta_wr_idx] <= cfg_reta_wr_data;
    end

    // The RETA index is pre-decoded one cycle early, at the b0/b1 write, as one-hot of
    // index[6:4] (8 b) and index[3:0] (16 b). The lookup is then an (hi & lo) AND-OR with
    // no 7->128 decode after b_rsel_h (assumes RETA_IDX_W = 7).
    wire [7:0]  b_hi = b_rsel_h ? b1_hi : b0_hi;
    wire [15:0] b_lo = b_rsel_h ? b1_lo : b0_lo;
    reg  [CORE_ID_W-1:0] b_core_raw;
    integer ri2;
    always @* begin
        b_core_raw = {CORE_ID_W{1'b0}};
        for (ri2 = 0; ri2 < 128; ri2 = ri2 + 1)
            b_core_raw = b_core_raw | ({CORE_ID_W{b_hi[ri2>>4] & b_lo[ri2&15]}} & reta[ri2]);
    end
    // Range guard: a RETA entry outside the built core count would index
    // nf_full out of range. At NC=64 this compare constant-folds away.
    wire [CORE_ID_W-1:0] b_core = (b_core_raw < NC) ? b_core_raw : {CORE_ID_W{1'b0}};
    // The core is kept factored as {one-hot of core[5:3], one-hot of core[2:0]} (8+8 flops
    // instead of a 64b one-hot) and expanded (hi & lo) only where the 64-wide form is used
    // (room, push). Assumes NC = 64.
    wire [7:0] b_core_hi = 8'd1 << b_core[5:3];
    wire [7:0] b_core_lo = 8'd1 << b_core[2:0];

    // Stage C - emit. Room is checked with the pre-decoded one-hot: a 64-wide
    // AND then an OR-reduce, not another 64:1 mux.
    reg           c_v;
    reg  [7:0]    c_core_hi_q, c_core_lo_q;
    wire [7:0]    c_core_hi = c_core_hi_q & {8{rst_n}};    // gate once before fanning out
    wire [7:0]    c_core_lo = c_core_lo_q & {8{rst_n}};
    wire [NC-1:0] c_core_oh;
    genvar gco;
    generate for (gco = 0; gco < NC; gco = gco + 1) begin : g_coh
        assign c_core_oh[gco] = c_core_hi[gco >> 3] & c_core_lo[gco & 7];
    end endgenerate
    reg  [15:0]   c_len;
    reg  [AW-1:0] c_word;
    reg  [1:0]    c_coff;
    reg  [LCH_W-1:0] c_lch, c_dlast;
    reg           c_pad;

    wire room   = !(|(nf_full & c_core_oh));
    wire c_fire = c_v && rec_alloc_ok && (c_pad || room);
    wire c_ready = !c_v || c_fire;
    // The commit guard gates the B->C handoff rather than C's fire condition, so
    // C keeps a registered decision. The distance is bounded by one record
    // length, far below the ring size, so a plain modular compare suffices.
    wire [AW-1:0] b_gdist = commit_word - b_word;
    wire          b_gok   = b_pad || (b_gdist > {{(AW-LCH_W){1'b0}}, b_dlast});
    wire c_load    = b_v && c_ready && b_gok;
    assign b_ready = !b_full;          // depends on B's own count only

    // The ring's rec_wr advances one cycle after our registered rec_alloc, so it
    // cannot be sampled combinationally for back-to-back allocations (both would
    // read the same stale value). The walker keeps its own counter instead; both
    // start at 0 and step on the same events, so they stay in lockstep.
    reg [RID_W-1:0] wk_rid;
    wire [NFW-1:0]  desc_now = {wk_rid, c_word, c_coff, c_len};

    // FIFO write enable is a registered, already-decoded one-hot rather than an
    // index driving a 64-way decode.
    reg  [NC-1:0]   push_oh_q;
    reg  [NFW-1:0]  push_dat_q;

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pf_addr <= {AW{1'b0}}; pf_outst <= 0; pf_wp <= 0; pf_rp <= 0; pf_cnt <= 0;
            pf_v_d  <= {RD_LAT{1'b0}};
            w0 <= {W0W{1'b0}}; w0_valid <= 1'b0; cur_word <= {AW{1'b0}};
            coff <= 2'd0; pend <= 0; coff_oh_q <= 4'b0001; coff_ohd_q <= 4'b0001;
            b0 <= {BW{1'b0}}; b1 <= {BW{1'b0}}; b_wsel <= 1'b0; b_rsel <= 1'b0; b_rsel_h <= 1'b0; b_cnt <= 2'd0;
            b0_hi <= 8'd1; b1_hi <= 8'd1; b0_lo <= 16'd1; b1_lo <= 16'd1;
            c_v <= 1'b0; c_core_hi_q <= 8'd0; c_core_lo_q <= 8'd0; c_len <= 0; c_word <= 0; c_coff <= 0; c_lch <= 0; c_pad <= 0; c_dlast <= 0;
            wk_rid <= {RID_W{1'b0}};
            rec_alloc <= 1'b0; rec_alloc_len <= 0; rec_alloc_done <= 1'b0;
            push_oh_q <= {NC{1'b0}}; push_dat_q <= {NFW{1'b0}};
            for (i=0; i<NC; i=i+1) begin nf_wp[i] <= 0; nf_rp[i] <= 0; nf_cnt[i] <= 0; end
            nf_full <= {NC{1'b0}};
        end else begin
            // prefetch
            pf_v_d <= {pf_v_d[RD_LAT-2:0], pf_issue};
            if (pf_issue) pf_addr <= (pf_addr == ((1<<AW)-1)) ? {AW{1'b0}} : pf_addr + 1'b1;
            case ({pf_issue, pf_push})
                2'b10: pf_outst <= pf_outst + 1'b1;
                2'b01: pf_outst <= pf_outst - 1'b1;
                default: ;
            endcase
            if (pf_push) begin pf_mem[pf_wp] <= wk_rd_data; pf_wp <= pf_wp + 1'b1; end

            // Stage A: window advance.
            // Prime (w0_valid=0) consumes one word without advancing cur_word:
            // that first word is word cur_word(=0). Afterwards every consumed
            // word advances cur_word in lockstep, so w0 is always word cur_word
            // whenever pend==0 (the only time we decode).
            if (!w0_valid) begin
                if (pf_cnt != 0) begin w0 <= pf_q0; w0_valid <= 1'b1; end
            end else begin
                if (kstep == 2'd1)      w0 <= pf_q0;
                else if (kstep == 2'd2) w0 <= pf_q1;
                // add/subtract done in parallel before kstep; k0/k1 only select
                cur_word <= k0 ? cur_word : (k1 ? cw_p1 : cw_p2);
                pend     <= a_fire ? (k0 ? skip_new : (k1 ? sn_m1 : sn_m2))
                                   : (k0 ? pend     : (k1 ? pd_m1 : pd_m2));
                if (a_fire) coff <= nextc[1:0];
                if (a_fire) coff_oh_q  <= nxt_oh;
                if (a_fire) coff_ohd_q <= 4'b0001 << nextc[1:0];
            end
            pf_rp  <= pf_rp  + pf_pop;
            pf_cnt <= pf_cnt + pf_push - pf_pop;

            // Stage B: 2-entry buffer. Separate enables per entry so b_wsel is a
            // clock enable, not a BW-wide write-mux select.
            if (a_fire & ~b_wsel) b0 <= {m_hash, m_len, cur_word, coff, eff_len, a_dlast, m_pad};
            if (a_fire &  b_wsel) b1 <= {m_hash, m_len, cur_word, coff, eff_len, a_dlast, m_pad};
            if (a_fire & ~b_wsel) begin b0_hi <= 8'd1 << m_hash[6:4]; b0_lo <= 16'd1 << m_hash[3:0]; end
            if (a_fire &  b_wsel) begin b1_hi <= 8'd1 << m_hash[6:4]; b1_lo <= 16'd1 << m_hash[3:0]; end
            if (a_fire) b_wsel <= ~b_wsel;
            if (c_load) b_rsel <= ~b_rsel;
            b_rsel_h <= b_rsel_h ^ c_load;
            case ({a_fire, c_load})
                2'b10: b_cnt <= b_cnt + 2'd1;
                2'b01: b_cnt <= b_cnt - 2'd1;
                default: ;
            endcase

            // Stage C latch
            if (c_ready) begin
                c_v       <= c_load;
                c_core_hi_q <= b_core_hi; c_core_lo_q <= b_core_lo;
                c_len     <= b_len;   c_word <= b_word;
                c_coff    <= b_coff;  c_lch  <= b_lch;
                c_pad     <= b_pad;   c_dlast<= b_dlast;
            end

            // Stage C emit: registered handoff to the ring
            rec_alloc      <= c_fire;
            rec_alloc_len  <= c_lch;
            rec_alloc_done <= c_pad;
            if (c_fire) wk_rid <= wk_rid + 1'b1;

            // registered one-hot push; PAD never reaches a core
            push_oh_q  <= (c_fire && !c_pad) ? c_core_oh : {NC{1'b0}};
            push_dat_q <= desc_now;

            // per-core FIFO update
            for (i=0; i<NC; i=i+1) begin
                if (push_oh_q[i]) begin
                    nf_mem[i*NFD + nf_wp[i]] <= push_dat_q;
                    nf_wp[i] <= nf_wp[i] + 1'b1;
                end
                if (wd_valid[i] && wd_ready[i]) nf_rp[i] <= nf_rp[i] + 1'b1;
                case ({push_oh_q[i], (wd_valid[i] && wd_ready[i])})
                    2'b10: begin nf_cnt[i] <= nf_cnt[i] + 1'b1;
                                 nf_full[i] <= ((nf_cnt[i] + 1'b1) >= (NFD-1)); end
                    2'b01: begin nf_cnt[i] <= nf_cnt[i] - 1'b1;
                                 nf_full[i] <= ((nf_cnt[i] - 1'b1) >= (NFD-1)); end
                    default: ;
                endcase
            end
        end
    end

    generate for (gc=0; gc<NC; gc=gc+1) begin : g_out
        assign wd_valid[gc] = (nf_cnt[gc] != 0);
        assign wd_data_flat[gc*NFW +: NFW] = nf_mem[gc*NFD + nf_rp[gc]];
    end endgenerate

endmodule
