// tx_egress_pipe.v - TX egress: reads ready slots, packs them into 64 B lines, frees slots
//
// Snoops buffer writes to track each slot's flit count (high-water offset + 1), takes
// ready slots in order, reads their flits and packs records back to back into 64 B lines.
// Single reader/freer, so the packet buffer stays single-port.
// Record = 8 B header ([15:0] PktLen, [31:16] 0, [63:32] NIC metadata) + data rounded up
// to 8 B. Type0 and type1 are stored the same way: the slot holds 64 B-aligned packet
// data only, and the header (md path) is inserted in front of it.

// Packing: every decision is made at read-issue time from registered per-slot info.
//   n    = words this flit contributes (<= 9: header + 8 data words on a first flit)
//   fill = packer accumulator fill, tracked identically on the issue side (f_pred)
// The issue side skips a cycle when fill + n > 16, so the packer needs no back-pressure.
// When nothing is pending, a partial line is closed with zeros; the zero word after the
// last record reads as PktLen = 0, which the NIC skips to the next line.
module tx_egress #(
    parameter N_SLOTS  = 32,
    parameter BUF_ID_W = 6,
    parameter OFF_W    = 5,
    parameter FLIT_W   = 512,
    parameter RD_LAT   = 2,
    parameter FLUSH_WAIT = 0     // idle cycles before a partial line is closed with zeros
)(
    input  wire                 clk,
    input  wire                 rst_n,

    // write snoop (flit count tracking)
    input  wire                 wr_en,
    input  wire [BUF_ID_W-1:0]  wr_id,
    input  wire [OFF_W-1:0]     wr_offset,

    // per-slot packet info, captured with the packet's first write
    //   md_hdr = {Metadata[63:32], 15'b0, is_type1[16], PktLen[15:0]}
    input  wire                 md_we,
    input  wire [BUF_ID_W-1:0]  md_id,
    input  wire [63:0]          md_hdr,

    // slot ready (from batch manager)
    input  wire                 set_ready,
    input  wire [BUF_ID_W-1:0]  set_ready_id,

    // packet buffer read
    output reg                  rd_req,
    input  wire                 rd_grant,
    output reg  [BUF_ID_W-1:0]  rd_id,
    output reg  [OFF_W-1:0]     rd_offset,
    input  wire [FLIT_W-1:0]    rd_data,

    // packet buffer free
    output reg                  free_req,
    output reg  [BUF_ID_W-1:0]  free_id,

    // egress: packed 64 B lines
    output reg                  eg_valid,
    output reg  [FLIT_W-1:0]    eg_data,
    output reg  [BUF_ID_W-1:0]  eg_pkt_id,     // unused (0)
    output reg                  eg_last        // unused (0)
);
    localparam MAX_FLITS = (1 << OFF_W);

    // Input registers. set_ready is delayed more than the write snoop so the
    // high-water offset reflects all snooped writes before the slot is queued.
    reg                wr_en_q;
    reg [BUF_ID_W-1:0] wr_id_q;
    reg [OFF_W-1:0]    wr_offset_q;
    reg                sr_q, sr_q2, sr_q3;
    reg [BUF_ID_W-1:0] sr_id_q, sr_id_q2;
    reg                md_we_q;
    reg [BUF_ID_W-1:0] md_id_q;
    reg [63:0]         md_hdr_q;
    // Second capture stage; the record-word count is computed between the stages
    // (md arrives with the first write and set_ready after the last, so +1 cycle is safe).
    reg                md_we_q2;
    reg [BUF_ID_W-1:0] md_id_q2;
    reg [31:0]         md_meta_q2;
    reg [15:0]         md_len_q2;
    reg [7:0]          md_rw_q2;
    // Issue parameters of the first two flits, precomputed per packet:
    //   c = ceil(len/8); first flit carries min(1+c, cap) words (cap 9 type1 / 8 type0)
    reg [3:0]          md_n1_q2, md_n2_q2;
    reg [7:0]          md_ra2_q2;
    wire [12:0]        md_c13 = md_hdr_q[15:3] + {12'd0, |md_hdr_q[2:0]};
    wire [7:0]         md_c   = md_c13[7:0];
    // Every record has its header inserted (type0 also sends it on the md path and stores
    // 64 B-aligned data), so there is no per-slot type bit.
    wire               md_t1  = 1'b1;
    wire [7:0]         md_k1  = md_t1 ? 8'd8  : 8'd7;     // words beyond the first flit start at c > k1
    wire [7:0]         md_k2  = md_t1 ? 8'd16 : 8'd15;
    reg                md_t1_q2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin wr_en_q<=0; sr_q<=0; sr_q2<=0; sr_q3<=0; md_we_q<=0; md_we_q2<=0; end
        else begin
            wr_en_q <= wr_en; wr_id_q <= wr_id; wr_offset_q <= wr_offset;
            sr_q    <= set_ready;    sr_id_q  <= set_ready_id;
            sr_q2   <= sr_q;         sr_id_q2 <= sr_id_q;
            sr_q3   <= sr_q2;
            md_we_q <= md_we; md_id_q <= md_id; md_hdr_q <= md_hdr;
            md_we_q2 <= md_we_q; md_id_q2 <= md_id_q;
            md_meta_q2 <= md_hdr_q[63:32]; md_len_q2 <= md_hdr_q[15:0];
            md_rw_q2 <= 8'd1 + ((md_hdr_q[15:0] + 16'd7) >> 3);
            md_t1_q2 <= 1'b1;
            md_n1_q2  <= (md_c >= md_k1) ? (md_t1 ? 4'd9 : 4'd8) : (md_c[3:0] + 4'd1);
            md_n2_q2  <= (md_c >= md_k2) ? 4'd8 : ((md_c >= md_k1) ? (md_c[3:0] - md_k1[3:0]) : 4'd0);
            md_ra2_q2 <= (md_c >= md_k2) ? (md_c - md_k2) : 8'd0;
        end
    end

    // Per-slot state
    reg [OFF_W-1:0] hwm   [0:N_SLOTS-1];       // high-water write offset (nflits-1)
    reg [31:0]      h_meta[0:N_SLOTS-1];       // type1 header metadata
    reg [15:0]      h_len [0:N_SLOTS-1];       // PktLen
    reg [15:0]      h_iss [0:N_SLOTS-1];       // {n1, n2, ra2} first-two-flit issue params

    // Ready FIFO (slot id, nflits, issue params, type, header); depth = N_SLOTS (lossless)
    localparam RFAW = $clog2(N_SLOTS);
    reg [RFAW:0]       rf_head, rf_tail;
    // The first two entries are kept in registers (hd0 = head, hd1 = head+1), so taking a
    // packet is a 2:1 select; the array is read only at registered indices.
    localparam integer EW = BUF_ID_W + (OFF_W+1) + 16 + 1 + 32 + 16;
    reg  [EW-1:0]      rf_e [0:N_SLOTS-1];
    reg  [EW-1:0]      hd0, hd1;
    reg  [RFAW:0]      rf_cnt;
    reg  [RFAW-1:0]    hp1, hp2;
    reg  rf_ne_q;                               // registered (rf_cnt != 0)
    wire rf_empty = !rf_ne_q;
    // rf_full_q is a registered companion of (rf_cnt == N_SLOTS), computed one cycle early
    // with rf_cnt, so the rf_push write enable does not wait on the counter compare.
    reg  rf_full_q;
    wire rf_full  = rf_full_q;
    wire [BUF_ID_W-1:0] rf_hid = hd0[EW-1 -: BUF_ID_W];
    wire [OFF_W:0]   hd0_n    = hd0[EW-BUF_ID_W-1 -: OFF_W+1];
    wire [15:0]      hd0_iss  = hd0[48+1 +: 16];
    wire [3:0]       hd_n1    = hd0_iss[15:12];
    wire [3:0]       hd_n2    = hd0_iss[11:8];
    wire [7:0]       hd_ra2   = hd0_iss[7:0];
    wire             hd0_t1   = hd0[48];
    wire [31:0]      hd0_meta = hd0[16 +: 32];
    wire [15:0]      hd0_len  = hd0[15:0];
    wire             rf_push  = sr_q3 && !rf_full;
    wire [OFF_W:0]   rf_pd_n  = {1'b0, hwm[sr_id_q2]} + {{OFF_W{1'b0}}, 1'b1};   // nflits
    // The slot-array read is registered (rf_pd_q) before it fans out to the FIFO
    reg  [EW-1:0]    rf_pd_q;
    wire [EW-1:0]    rf_pd    = rf_pd_q;
    wire [EW-1:0]    rf_pd_c  = {sr_id_q2, rf_pd_n, h_iss[sr_id_q2], 1'b1,
                                 h_meta[sr_id_q2], h_len[sr_id_q2]};

    // Egress FSM
    localparam S_IDLE = 2'd0, S_READ = 2'd1;
    reg [1:0]          st;
    reg [BUF_ID_W-1:0] cur_id;
    reg [OFF_W:0]      cur_n;        // total flits
    reg [OFF_W:0]      issue_cnt;    // read requests issued
    reg [7:0]          cur_rw;       // record words of the current packet
    reg                cur_t1;
    reg [63:0]         cur_hdr;      // type1 header word
    reg [7:0]          cur_rem;      // record words not yet assigned to issued flits
    reg [4:0]          f_pred;       // packer fill after all issued flits (0..8)
    reg [7:0]          q_idle;

    // Read-return pipe (control travels with each read). From the rd_req cycle:
    // +1 (buffer registers rd_req, grants next cycle) + RD_LAT (SRAM read).
    localparam integer PIPE_D = RD_LAT + 2;
    reg [PIPE_D-1:0]   p_vld, p_last, p_ins, p_flush;
    reg [PIPE_D*BUF_ID_W-1:0] p_id;
    reg [PIPE_D*4-1:0] p_n;
    reg [64*PIPE_D-1:0] p_hdr;
    reg [PIPE_D*5-1:0] p_f;          // packer fill when this slot is processed
    reg [PIPE_D-1:0]   p_em;         // this slot emits a line

    reg [OFF_W-1:0]    rd_off_pend;
    reg [BUF_ID_W-1:0] rd_id_pend;

    // Issue-side packing decision: everything for the next flit is precomputed into
    // registers, so the go decision is an AND of registers.
    //   n_q    : words the current flit contributes     ins_q : header inserted (type1 first)
    //   last_q : current flit is the packet's last
    //   room_q : f_pred + n_q <= 16 (window = 17 words)
    reg  [3:0]  n_q;  reg ins_q, last_q, room_q;
    //   nn_q   : words of the following flit        rr_q  : words left after that
    //   (precomputed per packet, so no subtract after pick)
    reg  [3:0]  nn_q; reg [7:0] rr_q;
    wire        iss_go    = (st == S_READ) && room_q;
    wire [3:0]  iss_n     = n_q;
    wire [4:0]  iss_tot   = f_pred + n_q;
    // next flit's parameters
    wire        pick      = !rf_empty && ((st == S_IDLE) || (iss_go && last_q));
    wire        h_t1_hd   = hd0_t1;
    wire [OFF_W:0] h_n_hd = hd0_n;
    wire [3:0]  rr_n      = (rr_q < 8'd8) ? rr_q[3:0] : 4'd8;
    wire [3:0]  n_nx      = pick ? hd_n1  : (iss_go ? nn_q : n_q);
    wire [3:0]  nn_nx     = pick ? hd_n2  : (iss_go ? rr_n : nn_q);
    wire [7:0]  rr_nx     = pick ? hd_ra2 : (iss_go ? (rr_q - {4'd0, rr_n}) : rr_q);
    wire        last_nx   = pick ? (h_n_hd == 1) : (iss_go ? (issue_cnt + 2'd2 == cur_n) : last_q);
    wire        ins_nx    = pick ? h_t1_hd : (iss_go ? 1'b0 : ins_q);
    // quiet: nothing issued, nothing pending -> close a partial line (PAD)
    wire        q_flush   = !iss_go && (st == S_IDLE) && rf_empty && !sr_q && !sr_q2 && !sr_q3
                            && (f_pred != 5'd0) && (f_pred < 5'd8) && (q_idle >= FLUSH_WAIT);
    wire [4:0]  f_pred_nx = iss_go  ? ((iss_tot >= 5'd8) ? iss_tot - 5'd8 : iss_tot) :
                            q_flush ? 5'd0 :
                            (f_pred >= 5'd8) ? f_pred - 5'd8 : f_pred;     // a bubble drains a full line

    // Packer (one stage, all controls registered)
    localparam integer ACC_W = 17;
    reg [63:0]  acc [0:ACC_W-1];
    // one-hot placement selects (position k <- word j), registered one stage ahead
    reg [8:0]   pk_sel [0:ACC_W-1];
    reg [ACC_W-1:0] pk_keep;
    // Next-acc controls with the emit shift folded in, registered per position so no
    // single emit flop fans out to the whole accumulator:
    //   acc[k] <= c_self ? acc[k] : c_up ? acc[k+8] : OR_j(c_v[j] & word j)
    reg [ACC_W-1:0] c_self, c_up;
    reg [8:0]   c_v [0:ACC_W-1];
    wire        em_pre   = p_em[PIPE_D-2];
    wire        pk_ins   = p_ins[PIPE_D-1];
    wire        pk_emit_r = p_em[PIPE_D-1];
    wire [4:0]  pre_f    = p_f[(PIPE_D-2)*5 +: 5];
    wire [3:0]  pre_n    = p_vld[PIPE_D-2] ? p_n[(PIPE_D-2)*4 +: 4] : 4'd0;
    wire [63:0] pk_hdr   = p_hdr[64*(PIPE_D-1) +: 64];
    reg  [63:0] pk_v   [0:8];
    reg  [63:0] pk_mrg [0:ACC_W-1];
    reg  [63:0] pk_or;
    reg  [63:0] acc_nx [0:ACC_W-1];
    reg  [8:0]  sel_nx [0:ACC_W-1];
    reg  [ACC_W-1:0] keep_nx;
    integer k, j, q;
    always @* begin
        for (q = 0; q < ACC_W; q = q + 1) begin
            for (j = 0; j < 9; j = j + 1)
                sel_nx[q][j] = (q == pre_f + j) && (j < pre_n);
            keep_nx[q] = ~|sel_nx[q];
        end
    end
    always @* begin
        // input words: type1 first flit = {header, data0..7}, otherwise data0..7
        if (pk_ins) begin
            pk_v[0] = pk_hdr;
            for (k = 0; k < 8; k = k + 1) pk_v[k+1] = rd_data[64*k +: 64];
        end else begin
            for (k = 0; k < 8; k = k + 1) pk_v[k] = rd_data[64*k +: 64];
            pk_v[8] = 64'd0;
        end
        // place: AND-OR with the registered one-hot selects
        for (k = 0; k < ACC_W; k = k + 1) begin
            pk_or = 64'd0;
            for (j = 0; j < 9; j = j + 1)
                pk_or = pk_or | ({64{pk_sel[k][j]}} & pk_v[j]);
            pk_mrg[k] = pk_keep[k] ? acc[k] : pk_or;
        end
        for (k = 0; k < ACC_W; k = k + 1) begin
            pk_or = 64'd0;
            for (j = 0; j < 9; j = j + 1)
                pk_or = pk_or | ({64{c_v[k][j]}} & pk_v[j]);
            acc_nx[k] = ({64{c_self[k]}} & acc[k]) | pk_or |
                        ((k + 8 < ACC_W) ? ({64{c_up[k]}} & acc[(k + 8 < ACC_W) ? k + 8 : k]) : 64'd0);
        end
    end

    integer s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rf_head <= 0; rf_tail <= 0; rf_cnt <= 0; hp1 <= 1; hp2 <= 2;
            st <= S_IDLE; issue_cnt <= 0; cur_rem <= 0; f_pred <= 0; q_idle <= 0;
            n_q <= 4'd0; ins_q <= 1'b0; last_q <= 1'b0; room_q <= 1'b0;
            nn_q <= 4'd0; rr_q <= 8'd0; rf_ne_q <= 1'b0; rf_full_q <= 1'b0;
            rd_req <= 1'b0; free_req <= 1'b0; eg_valid <= 1'b0; eg_last <= 1'b0;
            eg_pkt_id <= {BUF_ID_W{1'b0}};
            p_vld <= 0; p_last <= 0; p_ins <= 0; p_flush <= 0;
            rd_off_pend <= {OFF_W{1'b0}}; rd_id_pend <= {BUF_ID_W{1'b0}};
            rd_offset   <= {OFF_W{1'b0}}; rd_id      <= {BUF_ID_W{1'b0}};
            pk_keep <= {ACC_W{1'b1}}; p_em <= 0;
            c_self <= {ACC_W{1'b1}}; c_up <= {ACC_W{1'b0}};
            for (s = 0; s < ACC_W; s = s + 1) c_v[s] <= 9'd0;
            for (s = 0; s < ACC_W; s = s + 1) pk_sel[s] <= 9'd0;
            for (s = 0; s < N_SLOTS; s = s + 1) hwm[s] <= {OFF_W{1'b0}};
            for (s = 0; s < ACC_W; s = s + 1) acc[s] <= 64'd0;
        end else begin
            // write snoop: update per-slot max offset (per-slot local compare)
            for (s = 0; s < N_SLOTS; s = s + 1)
                if (wr_en_q && (wr_id_q == s) && (wr_offset_q > hwm[s])) hwm[s] <= wr_offset_q;
            // packet info capture
            if (md_we_q2) begin
                h_meta[md_id_q2] <= md_meta_q2;
                h_len [md_id_q2] <= md_len_q2;
                h_iss [md_id_q2] <= {md_n1_q2, md_n2_q2, md_ra2_q2};
            end

            rf_pd_q <= rf_pd_c;                      // registered slot-array read
            // ready push (after hwm settles): nflits = hwm+1
            if (rf_push) begin
                rf_e[rf_tail[RFAW-1:0]] <= rf_pd;
                rf_tail <= rf_tail + 1'b1;
            end
            // head registers (pick = take hd0 this cycle)
            rf_cnt <= rf_cnt + rf_push - pick;
            // next (rf_cnt == N_SLOTS): push needs !full, so only N-1+push-!pick or N-!pick reach N
            rf_full_q <= ~pick & ((rf_cnt == N_SLOTS) | ((rf_cnt == N_SLOTS-1) & rf_push));
            rf_ne_q <= rf_push || (rf_cnt >= 2) || ((rf_cnt == 1) && !pick);
            if (pick) begin
                hd0 <= (rf_cnt >= 2) ? hd1 : rf_pd;
                hd1 <= (rf_cnt >= 3) ? rf_e[hp2] : rf_pd;
                hp1 <= hp1 + 1'b1; hp2 <= hp2 + 1'b1;
            end else begin
                if (rf_cnt == 0) hd0 <= rf_pd;
                if (rf_cnt == 1) hd1 <= rf_pd;
            end

            // read address: one cycle after the request, aligned to grant
            rd_id     <= rd_id_pend;
            rd_offset <= rd_off_pend;

            // read-return pipe advance
            for (s = PIPE_D-1; s > 0; s = s - 1) begin
                p_vld[s]   <= p_vld[s-1];
                p_last[s]  <= p_last[s-1];
                p_ins[s]   <= p_ins[s-1];
                p_flush[s] <= p_flush[s-1];
                p_id[s*BUF_ID_W +: BUF_ID_W] <= p_id[(s-1)*BUF_ID_W +: BUF_ID_W];
                p_n[s*4 +: 4]  <= p_n[(s-1)*4 +: 4];
                p_hdr[64*s +: 64] <= p_hdr[64*(s-1) +: 64];
                p_f[s*5 +: 5]  <= p_f[(s-1)*5 +: 5];
                p_em[s]        <= p_em[s-1];
            end

            free_req <= 1'b0;
            rd_req   <= 1'b0;
            p_vld[0] <= 1'b0; p_ins[0] <= 1'b0; p_flush[0] <= 1'b0; p_last[0] <= 1'b0;
            p_n[3:0] <= 4'd0;

            // issue-side fill tracking (mirrors the packer exactly)
            f_pred <= f_pred_nx;
            n_q <= n_nx; ins_q <= ins_nx; last_q <= last_nx;
            nn_q <= nn_nx; rr_q <= rr_nx;
            room_q <= ({1'b0, f_pred_nx} + {2'b0, n_nx} <= 6'd16);
            q_idle <= iss_go ? 8'd0 : ((q_idle == 8'hFF) ? q_idle : q_idle + 8'd1);
            if (q_flush) p_flush[0] <= 1'b1;
            // emit flag and fill for this slot, identical to the packer rule
            p_f[4:0] <= f_pred;
            p_em[0]  <= iss_go ? (iss_tot >= 5'd8) : (q_flush || (f_pred >= 5'd8));
            // selects for the slot entering the packer next cycle
            for (s = 0; s < ACC_W; s = s + 1) pk_sel[s] <= sel_nx[s];
            pk_keep <= keep_nx;
            for (s = 0; s < ACC_W; s = s + 1) begin
                c_self[s] <= !em_pre & keep_nx[s];
                c_up[s]   <= em_pre & ((s + 8 < ACC_W) ? keep_nx[(s + 8 < ACC_W) ? s + 8 : s] : 1'b0);
                c_v[s]    <= em_pre ? ((s + 8 < ACC_W) ? sel_nx[(s + 8 < ACC_W) ? s + 8 : s] : 9'd0) : sel_nx[s];
            end

            case (st)
                S_IDLE: if (!rf_empty) begin
                    cur_id    <= rf_hid;
                    cur_n     <= hd0_n;
                    cur_t1    <= hd0_t1;
                    cur_hdr   <= {hd0_meta, 16'd0, hd0_len};
                    rf_head   <= rf_head + 1'b1;
                    issue_cnt <= 0;
                    st <= S_READ;
                end
                S_READ: begin
                    if (iss_go) begin
                        rd_req      <= 1'b1;
                        rd_id_pend  <= cur_id;
                        rd_off_pend <= issue_cnt[OFF_W-1:0];
                        issue_cnt   <= issue_cnt + 1'b1;
                        p_vld[0]  <= 1'b1;
                        p_last[0] <= last_q;
                        p_id[0 +: BUF_ID_W] <= cur_id;
                        p_n[3:0]  <= iss_n;
                        p_ins[0]  <= ins_q;
                        p_hdr[63:0] <= cur_hdr;
                    end
                    // on the last request, pick up the next packet immediately
                    if (iss_go && last_q) begin
                        if (!rf_empty) begin
                            cur_id    <= rf_hid;
                            cur_n     <= hd0_n;
                            cur_t1    <= hd0_t1;
                            cur_hdr   <= {hd0_meta, 16'd0, hd0_len};
                            rf_head   <= rf_head + 1'b1;
                            issue_cnt <= 0;
                        end else st <= S_IDLE;
                    end
                end
                default: st <= S_IDLE;
            endcase

            // read data returned: free the slot after its last flit
            if (p_vld[PIPE_D-1] && p_last[PIPE_D-1]) begin
                free_req <= 1'b1;
                free_id  <= p_id[(PIPE_D-1)*BUF_ID_W +: BUF_ID_W];
                // clear the slot's high-water offset so the next packet in this slot
                //   counts its own flits (a smaller packet would otherwise inherit the old nflits)
                hwm [p_id[(PIPE_D-1)*BUF_ID_W +: BUF_ID_W]] <= {OFF_W{1'b0}};
            end

            // packer: place, emit a full (or flushed) line, shift;
            // eg_data is captured every cycle (qualified by eg_valid)
            for (s = 0; s < 8; s = s + 1) eg_data[64*s +: 64] <= pk_mrg[s];
            for (s = 0; s < ACC_W; s = s + 1) acc[s] <= acc_nx[s];
            eg_valid <= pk_emit_r;
        end
    end
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && (rf_full_q !== (rf_cnt == N_SLOTS))) begin
        $display("[FAIL] egress rf_full companion mismatch @%0t", $time); $finish;
    end
`endif
endmodule
