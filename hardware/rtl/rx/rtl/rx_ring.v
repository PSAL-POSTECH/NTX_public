// rx_ring.v - densely packed RX staging ring with two physical copies
//
// Records (1 metadata chunk + ceil(P/16) payload chunks) are appended back to
// back with no flit padding. One write port feeds two bit-identical copies:
// copy A (2 word-interleaved banks) serves the delivery engine's 128 B window,
// copy B (single array) serves the walker at 1 word/cycle.
//
// Bank math: word w lives in bank w[0] at row w>>1. The window {i, i+1} always
// covers two consecutive words of opposite parity, so it hits one row of each
// bank and a bank conflict is structurally impossible.
//     i even : bank0 row = i>>1      , bank1 row = i>>1
//     i odd  : bank0 row = (i>>1)+1  , bank1 row = i>>1
//     word0 = i[0] ? bank1_q : bank0_q      (word0 = word i)
//     word1 = i[0] ? bank0_q : bank1_q      (word1 = word i+1)
// i[0] must be delayed by RD_LAT to select the returning data.
//
// Reclamation: the walker hands out record IDs in ring order, so a per-record
// done bit plus a per-record length table gives contiguous-prefix reclaim with
// no barrel shifter: the free count drops by len_tab[head] when done[head] is set.
//
// CXL.cache mode (cc_mode = 1): ntx_cc_rx drives the write port.
//   - write address : cc_wr_line (line in any arrival order), not sequential wr_word
//   - occupancy     : incremented when GO assigns a line (cc_gnt), not on write
//   - commit        : contiguous-fill pointer cc_cf_line, not wr_word
// Retire and walker logic are unchanged. room = one more line can be assigned.
module rx_ring #(
    parameter RING_WORDS = 512,          // 512 x 64 B = 32 KB
    parameter AW         = 9,            // log2(RING_WORDS)
    parameter FLIT_W     = 512,          // word = 64 B
    parameter REC_SLOTS  = 128,          // max outstanding records
    parameter RID_W      = 7,            // log2(REC_SLOTS)
    parameter LCH_W      = 7,            // len_chunks (1518 B record = 96 chunks)
    parameter RD_LAT     = 2,            // must match rx_pkt_sram
    parameter FILL_MARGIN= 8             // words kept free (covers WR_LAT + commit lag)
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // fill side (CXL response stream, 1 word/cycle)
    input  wire                  fill_valid,
    output wire                  fill_ready,
    input  wire [FLIT_W-1:0]     fill_data,

    // CXL.cache write path (ntx_cc_rx)
    input  wire                  cc_mode,
    output reg                   room,          // one more line can be assigned (registered)
    input  wire                  cc_gnt,        // GO assigned a line (+4 chunks)
    input  wire                  cc_wr_en,
    input  wire [AW-1:0]         cc_wr_line,
    input  wire [FLIT_W-1:0]     cc_wr_data,
    input  wire [AW-1:0]         cc_cf_line,    // contiguous-fill pointer

    // commit pointer: words the walker may safely read
    output wire [AW-1:0]         commit_word,

    // copy B read: walker, 1 word/cycle
    input  wire                  wk_rd_en,
    input  wire [AW-1:0]         wk_rd_addr,
    output wire [FLIT_W-1:0]     wk_rd_data,

    // copy A read: delivery engine, 128 B window {word i, word i+1}
    input  wire                  en_rd_en,
    input  wire [AW-1:0]         en_rd_word,
    output wire [2*FLIT_W-1:0]   en_rd_win,     // {word i+1, word i}

    // record accounting (walker allocates in ring order, engine retires)
    output wire                  rec_alloc_ok,  // a slot is free
    input  wire                  rec_alloc,
    input  wire [LCH_W-1:0]      rec_alloc_len,
    input  wire                  rec_alloc_done,// PAD record: retire at allocation
    output wire [RID_W-1:0]      rec_alloc_id,
    input  wire                  rec_done_valid,
    input  wire [RID_W-1:0]      rec_done_id
);
    localparam BANK_ROWS  = RING_WORDS/2;
    localparam BAW        = AW-1;
    localparam TOT_CHUNKS = RING_WORDS*4;
    localparam CCW        = AW+3;             // chunk counter width (4 chunks/word)

    // Fill pointer and occupancy
    reg [AW-1:0]  wr_word;
    reg [CCW:0]   used_chunks;                // +4 per fill, -len per retire

    wire room_c       = (used_chunks <= (TOT_CHUNKS - FILL_MARGIN*4 - 4));
    assign fill_ready = room_c & ~cc_mode;      // informational; fills are not backpressured
    // room is registered: ntx_cc_rx grants lines and cxl_rx_queue drains words only
    // while room is 1, so the few-cycle lag stays within FILL_MARGIN.
    // Fills are therefore always accepted.
    always @(posedge clk or negedge rst_n)
        if (!rst_n) room <= 1'b0;
        else        room <= room_c;
    wire fill_fire = fill_valid & ~cc_mode;

    // Shared write port / occupancy increment (mode select)
    wire              wr_en_any   = cc_mode ? cc_wr_en   : fill_fire;
    wire [AW-1:0]     wr_addr_any = cc_mode ? cc_wr_line : wr_word;
    wire [FLIT_W-1:0] wr_data_any = cc_mode ? cc_wr_data : fill_data;
    wire              occ_inc     = cc_mode ? cc_gnt     : fill_fire;

    // Commit pointer. A word written at cycle t is visible to a read at
    // t+WR_LAT. The write pointer is delayed by RD_LAT+1 cycles so the walker
    // never decodes a boundary from bytes that have not landed yet.
    reg [AW-1:0] wr_word_d1, wr_word_d2, wr_word_d3;
    assign commit_word = wr_word_d3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_word <= {AW{1'b0}};
            wr_word_d1 <= {AW{1'b0}}; wr_word_d2 <= {AW{1'b0}}; wr_word_d3 <= {AW{1'b0}};
        end else begin
            if (fill_fire) wr_word <= (wr_word == RING_WORDS-1) ? {AW{1'b0}} : wr_word + 1'b1;
            wr_word_d1 <= cc_mode ? cc_cf_line : wr_word; wr_word_d2 <= wr_word_d1; wr_word_d3 <= wr_word_d2;
        end
    end

    // Copy A - 2 banks, word interleaved
    wire            wr_bank_sel = wr_addr_any[0];
    wire [BAW-1:0]  wr_row      = wr_addr_any[AW-1:1];

    // engine read address per bank. The +1 on bank0 when i is odd is the
    // only asymmetry; it wraps within the bank's own row space.
    wire [BAW-1:0]  en_row_odd  = en_rd_word[AW-1:1];
    wire [BAW-1:0]  en_row_even = en_rd_word[0]
                                ? ((en_rd_word[AW-1:1] == BANK_ROWS-1) ? {BAW{1'b0}}
                                                                       : en_rd_word[AW-1:1] + 1'b1)
                                : en_rd_word[AW-1:1];

    wire [FLIT_W-1:0] a0_q, a1_q;

    rx_pkt_sram #(.AW(BAW), .DW(FLIT_W), .WORD_W(FLIT_W), .RD_LAT(RD_LAT), .WR_LAT(2))
    u_ringA_b0 (.clk(clk),
        .wr_en(wr_en_any & ~wr_bank_sel), .wr_addr(wr_row), .wr_data(wr_data_any), .wr_wmask(1'b1),
        .rd_en(en_rd_en), .rd_addr(en_row_even), .rd_data(a0_q));

    rx_pkt_sram #(.AW(BAW), .DW(FLIT_W), .WORD_W(FLIT_W), .RD_LAT(RD_LAT), .WR_LAT(2))
    u_ringA_b1 (.clk(clk),
        .wr_en(wr_en_any &  wr_bank_sel), .wr_addr(wr_row), .wr_data(wr_data_any), .wr_wmask(1'b1),
        .rd_en(en_rd_en), .rd_addr(en_row_odd),  .rd_data(a1_q));

    // parity of the window base, delayed to meet the returning read data
    reg [RD_LAT-1:0] en_par_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) en_par_d <= {RD_LAT{1'b0}};
        else        en_par_d <= {en_par_d[RD_LAT-2:0], en_rd_word[0]};
    end
    wire en_par_q = en_par_d[RD_LAT-1];

    // The parity bit selects 2 x 512 b, so its last delay stage is replicated
    // (rep_ff instances), one copy per slice, to split the fanout.
    localparam integer PREP = 32, PSL = FLIT_W / PREP;
    wire [FLIT_W-1:0] win_w0, win_w1;
    genvar gp;
    generate for (gp = 0; gp < PREP; gp = gp + 1) begin : g_par
        wire par_r;
        rep_ff u_rep (.clk(clk), .rst_n(rst_n), .d(en_par_d[RD_LAT-2]), .q(par_r));
        assign win_w0[gp*PSL +: PSL] = par_r ? a1_q[gp*PSL +: PSL] : a0_q[gp*PSL +: PSL];  // word i
        assign win_w1[gp*PSL +: PSL] = par_r ? a0_q[gp*PSL +: PSL] : a1_q[gp*PSL +: PSL];  // word i+1
    end endgenerate
    assign en_rd_win = {win_w1, win_w0};

    // Copy B - single 64 B array for the walker
    rx_pkt_sram #(.AW(AW), .DW(FLIT_W), .WORD_W(FLIT_W), .RD_LAT(RD_LAT), .WR_LAT(2))
    u_ringB (.clk(clk),
        .wr_en(wr_en_any), .wr_addr(wr_addr_any), .wr_data(wr_data_any), .wr_wmask(1'b1),
        .rd_en(wk_rd_en), .rd_addr(wk_rd_addr), .rd_data(wk_rd_data));

    // Record slots - contiguous-prefix reclamation in ring order
    reg [RID_W-1:0]  rec_wr, rec_rd;
    // Registered one-hot of rec_wr (rotated with it), so the 128 rec_done/rec_len
    // allocation write enables are rec_alloc & flop instead of rec_alloc & 7->128 decode.
    reg [REC_SLOTS-1:0] rec_wr_oh;
    reg [RID_W:0]    rec_cnt;                  // outstanding records
    reg              rec_done  [0:REC_SLOTS-1];
    reg [LCH_W-1:0]  rec_len   [0:REC_SLOTS-1];

    // Conservative by two: the walker's rec_alloc is registered, so up to one
    // allocation is in flight and not yet counted here; the second slot is margin.
    assign rec_alloc_ok = (rec_cnt < (REC_SLOTS[RID_W:0] - 2));
    assign rec_alloc_id = rec_wr;

    // head_done is a registered companion (hd_q) of rec_done[rec_rd] & (rec_cnt != 0),
    // computed one cycle ahead from the same updates rec_done/rec_rd/rec_cnt take, so the
    // high-fanout retire decision starts at a flop instead of a decode + 128:1 mux.
    reg  hd_q;
    wire do_retire  = hd_q & rst_n;            // gate once before the wide fanout
    wire head_done  = do_retire;
    wire [RID_W-1:0] rd_p1 = rec_rd + 1'b1;
    // Next value of rec_done[x] for x = rec_rd (no retire) / rec_rd+1 (retire); the retire
    // clear only touches rec_rd, which is never the next head when retiring.
    wire dn_rd  = (rec_done_valid && (rec_done_id == rec_rd)) ? 1'b1 :
                  (rec_alloc && (rec_wr == rec_rd))           ? rec_alloc_done : rec_done[rec_rd];
    wire dn_rd1 = (rec_done_valid && (rec_done_id == rd_p1))  ? 1'b1 :
                  (rec_alloc && (rec_wr == rd_p1))            ? rec_alloc_done : rec_done[rd_p1];
    // Next rec_cnt != 0
    wire cnt_nz_ret   = rec_alloc ? (rec_cnt != 0) : (rec_cnt != 1);      // retire this cycle
    wire cnt_nz_noret = rec_alloc ? 1'b1 : (rec_cnt != 0);
    wire [LCH_W-1:0] head_len = rec_len[rec_rd];

    // The retire length is registered so the rec_len[rec_rd] 128:1 mux stays out
    // of the used_chunks update. The 1-cycle retire lag is covered by FILL_MARGIN
    // (32 chunks vs. at most 4 chunks change per cycle).
    reg                  ret_v_q;
    reg [LCH_W-1:0]      ret_len_q;

    integer ri;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rec_wr <= {RID_W{1'b0}}; rec_rd <= {RID_W{1'b0}}; rec_cnt <= {(RID_W+1){1'b0}};
            rec_wr_oh <= {{(REC_SLOTS-1){1'b0}}, 1'b1};
            used_chunks <= {(CCW+1){1'b0}};
            ret_v_q <= 1'b0; ret_len_q <= {LCH_W{1'b0}};
            hd_q <= 1'b0;
            for (ri=0; ri<REC_SLOTS; ri=ri+1) begin
                rec_done[ri] <= 1'b0; rec_len[ri] <= {LCH_W{1'b0}};
            end
        end else begin
            // allocate (walker, ring order)
            for (ri=0; ri<REC_SLOTS; ri=ri+1)
                if (rec_alloc && rec_wr_oh[ri]) begin    // rec_wr_oh[ri] == (rec_wr == ri)
                    rec_len[ri]  <= rec_alloc_len;
                    rec_done[ri] <= rec_alloc_done;      // PAD retires immediately
                end
            if (rec_alloc) begin
                rec_wr    <= rec_wr + 1'b1;
                rec_wr_oh <= {rec_wr_oh[REC_SLOTS-2:0], rec_wr_oh[REC_SLOTS-1]};
            end
            // retire mark (engine, out of order)
            if (rec_done_valid) rec_done[rec_done_id] <= 1'b1;

            // free the contiguous done prefix, one record per cycle (engine
            // produces at most one retire per cycle, so this never falls behind)
            if (do_retire) begin
                rec_done[rec_rd] <= 1'b0;
                rec_rd  <= rec_rd + 1'b1;
            end

            hd_q <= do_retire ? (dn_rd1 & cnt_nz_ret) : (dn_rd & cnt_nz_noret);
            case ({rec_alloc, do_retire})
                2'b10: rec_cnt <= rec_cnt + 1'b1;
                2'b01: rec_cnt <= rec_cnt - 1'b1;
                default: ;
            endcase

            // occupancy: +4 chunks per filled word, -len_chunks per retired record
            // (retire length uses the registered copy)
            ret_v_q   <= do_retire;
            ret_len_q <= head_len;
            case ({occ_inc, ret_v_q})
                2'b10: used_chunks <= used_chunks + 4;
                2'b01: used_chunks <= used_chunks - ret_len_q;
                2'b11: used_chunks <= used_chunks + 4 - ret_len_q;
                default: ;
            endcase
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && (rec_wr_oh !== ({{(REC_SLOTS-1){1'b0}}, 1'b1} << rec_wr))) begin
        $display("[FAIL] ring rec_wr one-hot mismatch @%0t", $time); $finish;
    end
    always @(posedge clk) if (rst_n && (hd_q !== (rec_done[rec_rd] & (rec_cnt != 0)))) begin
        $display("[FAIL] ring hd_q companion mismatch @%0t", $time); $finish;
    end
`endif
`ifdef RING_ASSERT
    always @(posedge clk) if (rst_n) begin
        // rec_alloc_ok keeps a 1-slot margin, so hitting it is not an overflow
        // (e.g. under PAD-heavy CXL.cache traffic). Real overflow is checked below.
        if (rec_alloc && !rec_alloc_ok) $display("[RING] WARN alloc used the 2-slot margin (cnt=%0d) @%0t", rec_cnt, $time);
        if (rec_alloc && (rec_cnt >= REC_SLOTS)) $display("[RING] ERROR record slot overflow @%0t", $time);
        if (rec_done_valid && rec_done[rec_done_id]) $display("[RING] ERROR double retire rid=%0d @%0t", rec_done_id, $time);
    end
`endif
endmodule
