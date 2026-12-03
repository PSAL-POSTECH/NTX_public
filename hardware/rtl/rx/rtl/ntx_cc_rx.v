// ntx_cc_rx.v - CXL.cache RX front end (WrCur / GO-WritePull)
//
//   D2H Req  (WrCur)       -> range check -> WrCur buffer (FIFO, 512)
//   H2D Rsp  (GO / GO-ERR) <- grant a ring line, or reject on timeout / out of range
//   D2H Data (UQID)        -> UQID check  -> rx_ring write at line UQID[8:0]
//
// - UQID = 12b alloc pointer: [8:0] ring line, [11:9] lap. No UQID table.
// - Data may arrive in any order; a valid bitmap and the contiguous-fill pointer
//   (cf_ptr) expose only gap-free lines to the walker.
// - Data is written only if its UQID is inside the granted window and its line is
//   still empty (rejects late or duplicate data within 8 laps).
// - A free line goes to the head first; GO-ERR only when no line is free
//   (rejecting first would livelock once the ring refills, since NIC reissues
//   keep the head at age T).
// - Empty Data (BE = 0) marks the line as PAD (bit 71).
module ntx_cc_rx #(
    parameter integer FLIT_W = 512,
    parameter integer AW     = 9,       // ring line address (512 lines)
    parameter integer UQW    = 12,      // UQID = alloc_ptr width
    parameter integer CQW    = 12,      // CQID width
    parameter integer ADW    = 46,      // Addr[51:6]
    parameter integer TSW    = 18,      // time width; requires T < 2^(TSW-1) (65 us @ 2 GHz)
    parameter integer DEPTH  = 512,     // WrCur buffer depth (= PRI limit)
    parameter integer FAW    = 9        // log2(DEPTH)
)(
    input  wire                 clk,
    input  wire                 rst_n,

    // config
    input  wire                 cfg_cc_mode,     // 1 = CXL.cache mode
    input  wire [ADW-1:0]       cfg_cc_base,     // staging buffer range [base, lim)
    input  wire [ADW-1:0]       cfg_cc_lim,
    input  wire [19:0]          cfg_cc_T,        // WrCur hold timeout in cycles (0 = off)

    // D2H Req (NIC -> NTX)
    input  wire                 d2h_req_valid,
    output wire                 d2h_req_ready,
    input  wire [ADW-1:0]       d2h_req_addr,
    input  wire [CQW-1:0]       d2h_req_cqid,

    // H2D Rsp (NTX -> NIC)
    output wire                 h2d_rsp_valid,
    input  wire                 h2d_rsp_ready,
    output wire                 h2d_rsp_err,     // 0 = GO-WritePull, 1 = GO-ERR-WritePull
    output wire [CQW-1:0]       h2d_rsp_cqid,
    output wire [UQW-1:0]       h2d_rsp_uqid,

    // D2H Data (NIC -> NTX)
    input  wire                 d2h_data_valid,
    output wire                 d2h_data_ready,
    input  wire [UQW-1:0]       d2h_data_uqid,
    input  wire [FLIT_W-1:0]    d2h_data_data,
    input  wire [FLIT_W/8-1:0]  d2h_data_be,

    // rx_ring
    input  wire                 rg_ok,           // ring can take one more line
    output wire                 rg_fire,         // line granted (occupancy +1)
    output wire                 rw_en,           // ring write
    output wire [AW-1:0]        rw_line,
    output wire [FLIT_W-1:0]    rw_data,
    output wire [AW-1:0]        cf_line,         // contiguous-fill pointer -> commit

    // statistics (simulation only)
    output reg  [31:0]          st_go,           // GO-WritePull count
    output reg  [31:0]          st_err_to,       // GO-ERR by timeout
    output reg  [31:0]          st_err_rng,      // GO-ERR by address range
    output reg  [31:0]          st_pad,          // empty Data -> PAD lines
    output reg  [31:0]          st_drop,         // rejected Data
    output wire [FAW:0]         st_held,         // WrCurs currently held
    output reg  [FAW:0]         st_held_max
);
    localparam [FAW:0] DEPTH_V = DEPTH;

    reg  [TSW-1:0]  now;
    reg  [TSW-1:0]  now_T;                       // now + T: deadline of a WrCur accepted now
    // Two-stage pipeline; the +2 in T2_q compensates for its latency (T is static).
    reg  [TSW-1:0]  T2_q, nT_s1;

    // 1) D2H Req input skid (2 entries, shift type: head is always rq0).
    // ready depends only on the registered count, not on the response decision.
    reg  [1:0]      rq_cnt;
    reg             rq0_inr, rq1_inr;
    reg  [CQW-1:0]  rq0_cqid, rq1_cqid;
    reg  [TSW-1:0]  rq0_ts, rq1_ts;
    wire            rq_take;

    assign d2h_req_ready = cfg_cc_mode & (rq_cnt != 2'd2);
    wire   d2h_req_fire  = d2h_req_valid & d2h_req_ready;
    wire   req_inr       = (d2h_req_addr >= cfg_cc_base) & (d2h_req_addr < cfg_cc_lim);

    wire            rq_v    = (rq_cnt != 2'd0);
    wire            rq_inr  = rq0_inr;
    wire [CQW-1:0]  rq_cqid = rq0_cqid;
    wire [TSW-1:0]  rq_ts   = rq0_ts;

    // 2) WrCur buffer: SRAM (512) + 3-entry flop head queue (hq).
    // Entry = {err, CQID, deadline}; err = out-of-range WrCur, rejected at the head.
    // Decisions read only hq0, and SRAM reads are issued from registers alone,
    // so no SRAM-output -> decision -> read-address loop closes in one cycle.
    // Three entries sustain one pop per cycle with pop-independent read issue.
    // New entries bypass the SRAM only when it is empty (keeps FIFO order).
    localparam integer EW = 1 + CQW + TSW;
    reg  [FAW-1:0]  wp, rp;                      // SRAM write/read pointers
    reg  [FAW:0]    mcnt;                        // entries in SRAM not yet read
    reg             rd_inf;                      // read issued last cycle; rdata valid now
    reg  [FAW:0]    held;                        // total held (queue + SRAM + in flight)
    reg  [1:0]      hq_cnt;                      // head queue occupancy (0..3)
    reg  [EW-1:0]   hq0, hq1, hq2;               // hq0 = head
    wire            hd_pop, do_push;
    wire [EW-1:0]   rq_ent = {~rq_inr, rq_cqid, rq_ts};
    wire [EW-1:0]   fifo_dout;

    reg             tot_v;                       // registered (held != 0)
    reg             hfull;                       // registered (held >= DEPTH)
    // Registered one-hot companion of hq_cnt, updated together with it
    reg  [3:0]      hc_oh_q;
    wire [3:0]      hc_oh   = hc_oh_q;           // small fanout; not gated (it feeds its own next state)
    wire            hd_v    = ~hc_oh[0];          // head available (== hq_cnt != 0)
    wire            hd_err  = hq0[EW-1];
    wire [CQW-1:0]  hd_cqid = hq0[CQW+TSW-1:TSW];
    wire [TSW-1:0]  hd_ts   = hq0[TSW-1:0];

    // SRAM read issue and queue bypass: registers only
    wire [2:0]      hq_occ  = {1'b0, hq_cnt} + {2'b0, rd_inf};          // queue + arriving
    wire            hq_occ_le2 = ~(hc_oh[3] | (hc_oh[2] & rd_inf));     // == (hq_occ <= 2)
    // Registered companion mz_q == (mcnt == 0), updated together with mcnt
    reg             mz_q;
    wire            rd_iss  = ~mz_q & hq_occ_le2;
    wire            dir_ok  =  mz_q & ~rd_iss & hq_occ_le2;  // SRAM empty, queue has room
    wire            do_dir  = do_push & dir_ok;
    wire            do_mw   = do_push & ~dir_ok;                          // write to SRAM

    cc_wrcur_sram #(.DEPTH(DEPTH), .AW(FAW), .W(EW)) u_wrcur (
        .clk(clk),
        .we(do_mw), .waddr(wp), .wdata(rq_ent),
        .raddr(rp), .rdata(fifo_dout));

    // Timeout: only the head is checked. Entries hold deadlines, so expiry is the
    // sign of (now - deadline); e0_q precomputes next cycle's head expiry.
    // T is clamped: 0 = off, 1..15 -> 16, >= 2^(TSW-1) -> 2^(TSW-1) - 1.
    reg  [TSW-1:0]  now1;                        // now + 1
    reg             e0_q;                        // head (hq0) expired
    function exp1; input [EW-1:0] e; reg [TSW-1:0] d; begin d = now1 - e[TSW-1:0]; exp1 = ~d[TSW-1]; end endfunction
    reg             to_en;                       // registered (T != 0)
    wire            to_hit   = to_en & hd_v & e0_q;
    wire            T_big    = (cfg_cc_T >= (20'd1 << (TSW-1)));
    wire            T_small  = (cfg_cc_T < 20'd16);
    wire [TSW-2:0]  T_eff    = T_big   ? {(TSW-1){1'b1}} :
                               T_small ? 16                : cfg_cc_T[TSW-2:0];

    // 3) Response decision (one per cycle) -> 2-entry response queue.
    // can_issue uses the registered count, keeping h2d_rsp_ready out of the decision.
    reg  [1:0]      rs_cnt;
    reg             rs_wp, rs_rp;
    reg             rs0_err, rs1_err;
    reg  [CQW-1:0]  rs0_cqid, rs1_cqid;
    reg  [UQW-1:0]  rs0_uqid, rs1_uqid;
    reg  [UQW-1:0]  alloc_ptr;                   // next line to grant (12b, includes lap)

    wire can_issue  = (rs_cnt != 2'd2);
    wire rs_pop     = h2d_rsp_valid & h2d_rsp_ready;

    wire do_go_hd   = can_issue & hd_v & ~hd_err & rg_ok;       // free line: GO to head (priority)
    wire do_err_hd  = can_issue & hd_v & (hd_err | (to_hit & ~rg_ok)); // out of range, or expired with no free line
    assign hd_pop   = do_err_hd | do_go_hd;

    // Bypass the queue only when nothing is held (no overtaking)
    wire do_err_rq  = rq_v & ~rq_inr & ~tot_v & can_issue;       // out of range: immediate GO-ERR
    wire do_byp     = rq_v &  rq_inr & ~tot_v & rg_ok & can_issue; // free line: immediate GO
    assign do_push  = rq_v & ~do_byp & ~do_err_rq & ~hfull;
    assign rq_take  = do_err_rq | do_byp | do_push;

    wire do_grant   = do_go_hd | do_byp;
    wire rs_load    = hd_pop | do_err_rq | do_byp;
    // The head-queue update is computed for rg_ok = 1 and rg_ok = 0 in parallel and rg_ok
    // (ring room) only selects the result (Shannon split), keeping it off the start of the
    // pop/push -> position mux path.
    wire hd_pop_r1  = can_issue & hd_v;                                     // go or err
    wire hd_pop_r0  = can_issue & hd_v & (hd_err | to_hit);                 // err only
    wire do_byp_r1  = rq_v & rq_inr & ~tot_v & can_issue;
    wire do_dir_r1  = rq_v & ~do_byp_r1 & ~do_err_rq & ~hfull & dir_ok;
    wire do_dir_r0  = rq_v &              ~do_err_rq & ~hfull & dir_ok;
    // Only the control is split on rg_ok: for each value the per-entry one-hot source selects
    // and the new count are derived from (pop, dir, hq_cnt, rd_inf); rg_ok picks one select
    // set, then one AND-OR per entry.
    //   sources: a0 <- {hq0, hq1, fifo_dout, rq_ent}, a1 <- {hq1, hq2, fifo, rq}, a2 <- {hq2, fifo, rq}
    // Positions are one-hot shifts of the registered count one-hot (2-bit wrap = rotate).
    function [14:0] hq_ctl;          // {n_oh[3:0], s2[2:0], s1[3:0], s0[3:0]}
        input pop, dir; input [3:0] coh; input rinf;
        reg [3:0] n, nf, nd, s0, s1; reg [2:0] s2;
        begin
            n  = pop ? {coh[0], coh[3:1]} : coh;     // cnt - pop (pop only with cnt != 0)
            s0 = pop ? 4'b0010 : 4'b0001;
            s1 = pop ? 4'b0010 : 4'b0001;
            s2 = 3'b001;
            if (rinf) begin
                if (n[0]) s0 = 4'b0100; else if (n[1]) s1 = 4'b0100; else s2 = 3'b010;
                nf = {n[2:0], n[3]};
            end else nf = n;
            if (dir) begin
                if (nf[0]) s0 = 4'b1000; else if (nf[1]) s1 = 4'b1000; else s2 = 3'b100;
                nd = {nf[2:0], nf[3]};
            end else nd = nf;
            hq_ctl = {nd, s2, s1, s0};
        end
    endfunction
    wire [14:0] hqc1 = hq_ctl(hd_pop_r1, do_dir_r1, hc_oh, rd_inf);
    wire [14:0] hqc0 = hq_ctl(hd_pop_r0, do_dir_r0, hc_oh, rd_inf);
    wire        rg_g = rg_ok & rst_n;                       // gate once before the selects
    wire [14:0] hqc  = rg_g ? hqc1 : hqc0;
    wire [3:0]  hs0 = hqc[3:0];  wire [3:0] hs1 = hqc[7:4]; wire [2:0] hs2 = hqc[10:8];
    wire [EW-1:0] hqa0 = ({EW{hs0[0]}} & hq0) | ({EW{hs0[1]}} & hq1) | ({EW{hs0[2]}} & fifo_dout) | ({EW{hs0[3]}} & rq_ent);
    wire [EW-1:0] hqa1 = ({EW{hs1[0]}} & hq1) | ({EW{hs1[1]}} & hq2) | ({EW{hs1[2]}} & fifo_dout) | ({EW{hs1[3]}} & rq_ent);
    wire [EW-1:0] hqa2 = ({EW{hs2[0]}} & hq2) | ({EW{hs2[1]}} & fifo_dout) | ({EW{hs2[2]}} & rq_ent);
    wire [3:0]  hq_noh = hqc[14:11];
    wire [1:0]  hq_nb  = {hq_noh[3] | hq_noh[2], hq_noh[3] | hq_noh[1]};   // one-hot -> count
    wire [3*EW+1:0] hqn = {hq_nb, hqa2, hqa1, hqa0};
    wire hd_err_rng = do_err_hd & hd_err;                       // stats: range GO-ERR
    wire hd_err_to  = do_err_hd & ~hd_err;                      // stats: timeout GO-ERR
    assign rg_fire  = do_grant;

    // Response fields do not depend on the decision: from the head if present, else
    // from the input request. The free slot is written every cycle; rs_load commits it.
    wire            rs_in_err  = hd_v ? (hd_err | ~rg_ok) : ~rq_inr;
    wire [CQW-1:0]  rs_in_cqid = hd_v ? hd_cqid : rq_cqid;
    wire [UQW-1:0]  rs_in_uqid = alloc_ptr;

    assign h2d_rsp_valid = (rs_cnt != 2'd0);
    assign h2d_rsp_err   = rs_rp ? rs1_err  : rs0_err;
    assign h2d_rsp_cqid  = rs_rp ? rs1_cqid : rs0_cqid;
    assign h2d_rsp_uqid  = rs_rp ? rs1_uqid : rs0_uqid;
    assign st_held       = held;

    // 4) D2H Data: UQID check in the input cycle; ring write and vbit set next cycle.
    reg              dq_v, dq_pad;
    reg  [FLIT_W-1:0] dq_data;
    reg  [UQW-1:0]   cf_ptr;                     // contiguous-fill pointer (12b)
    reg  [(1<<AW)-1:0] vbit;                     // per-line valid bitmap

    assign d2h_data_ready = cfg_cc_mode;         // ring write port is dedicated in this mode
    wire   d2h_data_fire  = d2h_data_valid & d2h_data_ready;

    // Accept if the UQID is in the granted window and its line is empty; a
    // back-to-back write to the same line is forwarded (in_fwd).
    reg  [UQW-1:0]    win_q;                     // alloc_ptr - cf_ptr
    wire [UQW-1:0]    win     = win_q;
    wire [AW-1:0]     in_line = d2h_data_uqid[AW-1:0];
    wire [UQW-1:0]    in_off  = d2h_data_uqid - cf_ptr;

    reg               dq_ok;
    reg  [AW-1:0]     dq_line;
    // Line decode for vbit set/clear, kept as three 3b one-hot groups.
    reg  [7:0]        dq_pd0, dq_pd1, dq_pd2;    // one-hot of dq_line[2:0], [5:3], [8:6]
    reg  [7:0]        cf_pd0, cf_pd1, cf_pd2;    // one-hot of cf_low  [2:0], [5:3], [8:6]
    wire              dq_wr   = dq_v & dq_ok;
    wire              in_fwd  = dq_wr & (dq_line == in_line);
    wire              in_ok   = (in_off < win) & ~vbit[in_line] & ~in_fwd;

    assign rw_en   = dq_wr;
    assign rw_line = dq_line;
    assign rw_data = {dq_data[FLIT_W-1:72], dq_data[71] | dq_pad, dq_data[70:0]};   // PAD sets bit 71 only

    // Contiguous fill: advance one line per cycle while the next line is valid,
    // clearing its vbit. hv_q holds vbit[cf_ptr], computed one cycle ahead.
    reg  [UQW-1:0] cf1_ptr;                      // cf_ptr + 1
    reg            hv_q;                         // vbit[cf_ptr]
    wire [AW-1:0]  cf_low  = cf_ptr[AW-1:0];
    wire [AW-1:0]  cf1_low = cf1_ptr[AW-1:0];
    wire           cf_adv  = hv_q & (win_q != {UQW{1'b0}});
    wire           hv_next = cf_adv ? (vbit[cf1_low] | (dq_wr & (dq_line == cf1_low)))
                                    : (hv_q          | (dq_wr & (dq_line == cf_low)));
    assign cf_line = cf_low;

    // vbit set / clear masks
    wire [(1<<AW)-1:0] vset, vclr;
    genvar gv;
    generate for (gv = 0; gv < (1<<AW); gv = gv + 1) begin : g_vb
        assign vset[gv] = dq_wr  & dq_pd2[gv>>6] & dq_pd1[(gv>>3)&7] & dq_pd0[gv&7];
        assign vclr[gv] = cf_adv & cf_pd2[gv>>6] & cf_pd1[(gv>>3)&7] & cf_pd0[gv&7];
    end endgenerate

    // 512b data register: no reset (qualified by dq_v)
    always @(posedge clk) begin
        if (d2h_data_fire) dq_data <= d2h_data_data;
    end

    // State update
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            now       <= {TSW{1'b0}}; now_T <= {TSW{1'b0}}; T2_q <= {TSW{1'b0}}; nT_s1 <= {TSW{1'b0}};
            rq_cnt    <= 2'd0;
            rq0_inr   <= 1'b0; rq1_inr <= 1'b0; rq0_cqid <= {CQW{1'b0}}; rq1_cqid <= {CQW{1'b0}};
            rq0_ts    <= {TSW{1'b0}}; rq1_ts <= {TSW{1'b0}};

            wp        <= {FAW{1'b0}}; rp <= {FAW{1'b0}}; mcnt <= {(FAW+1){1'b0}}; rd_inf <= 1'b0; mz_q <= 1'b1;
            held      <= {(FAW+1){1'b0}};
            hc_oh_q   <= 4'b0001;
            hq_cnt    <= 2'd0; hq0 <= {EW{1'b0}}; hq1 <= {EW{1'b0}}; hq2 <= {EW{1'b0}};
            tot_v     <= 1'b0; hfull <= 1'b0; e0_q <= 1'b0; now1 <= {{(TSW-1){1'b0}}, 1'b1}; to_en <= 1'b0;
            rs_cnt    <= 2'd0; rs_wp <= 1'b0; rs_rp <= 1'b0;
            rs0_err   <= 1'b0; rs1_err <= 1'b0; rs0_cqid <= {CQW{1'b0}}; rs1_cqid <= {CQW{1'b0}};
            rs0_uqid  <= {UQW{1'b0}}; rs1_uqid <= {UQW{1'b0}};
            alloc_ptr <= {UQW{1'b0}};
            cf_ptr    <= {UQW{1'b0}}; cf1_ptr <= {{(UQW-1){1'b0}}, 1'b1}; hv_q <= 1'b0;
            vbit      <= {(1<<AW){1'b0}};
            dq_v      <= 1'b0; dq_pad <= 1'b0; dq_ok <= 1'b0;
            dq_line   <= {AW{1'b0}}; dq_pd0 <= 8'd1; dq_pd1 <= 8'd1; dq_pd2 <= 8'd1;
            cf_pd0    <= 8'd1; cf_pd1 <= 8'd1; cf_pd2 <= 8'd1;
            win_q     <= {UQW{1'b0}};
        end else begin
            now   <= now + 1'b1;
            T2_q  <= {1'b0, T_eff} + 2'd2;
            nT_s1 <= now + T2_q;
            now_T <= nT_s1;

            // Req skid
            if (rq_take) begin                       // shift rq1 -> rq0
                rq0_inr <= rq1_inr; rq0_cqid <= rq1_cqid; rq0_ts <= rq1_ts;
            end
            if (d2h_req_fire) begin
                if ((rq_cnt == 2'd0) || ((rq_cnt == 2'd1) && rq_take)) begin
                    rq0_inr <= req_inr; rq0_cqid <= d2h_req_cqid; rq0_ts <= now_T;
                end else begin
                    rq1_inr <= req_inr; rq1_cqid <= d2h_req_cqid; rq1_ts <= now_T;
                end
            end
            case ({d2h_req_fire, rq_take})
                2'b10:   rq_cnt <= rq_cnt + 2'd1;
                2'b01:   rq_cnt <= rq_cnt - 2'd1;
                default: ;
            endcase

            // WrCur buffer
            if (do_mw)  wp <= wp + 1'b1;
            if (rd_iss) rp <= rp + 1'b1;
            case ({do_mw, rd_iss})
                2'b10:   begin mcnt <= mcnt + 1'b1; mz_q <= 1'b0; end
                2'b01:   begin mcnt <= mcnt - 1'b1; mz_q <= (mcnt == 1); end
                default: ;
            endcase
            rd_inf <= rd_iss;
            case ({do_push, hd_pop})
                2'b10:   begin held <= held + 1'b1; tot_v <= 1'b1;                hfull <= (held == DEPTH_V - 1'b1); end
                2'b01:   begin held <= held - 1'b1; tot_v <= (held != 1);         hfull <= 1'b0;                     end
                default: ;
            endcase
            now1 <= now1 + 1'b1;
            to_en <= (cfg_cc_T != 20'd0);
            // next head's expiry (same selection as the queue shift)
            if (hd_pop) e0_q <= (hq_cnt >= 2'd2) ? exp1(hq1) : (rd_inf ? exp1(fifo_dout) : 1'b0);
            else        e0_q <= (hq_cnt != 2'd0) ? exp1(hq0) : (rd_inf ? exp1(fifo_dout) : 1'b0);
            // head queue: shift on pop, then append SRAM data, then the bypassed entry
            // Same update, Shannon-split on rg_ok (see hqn)
            {hq_cnt, hq2, hq1, hq0} <= hqn;
            hc_oh_q <= hq_noh;

            // response queue
            if (can_issue) begin                     // slot rs_wp is free
                if (rs_wp) begin rs1_err <= rs_in_err; rs1_cqid <= rs_in_cqid; rs1_uqid <= rs_in_uqid; end
                else       begin rs0_err <= rs_in_err; rs0_cqid <= rs_in_cqid; rs0_uqid <= rs_in_uqid; end
            end
            if (rs_load) rs_wp <= ~rs_wp;
            if (rs_pop) rs_rp <= ~rs_rp;
            case ({rs_load, rs_pop})
                2'b10:   rs_cnt <= rs_cnt + 2'd1;
                2'b01:   rs_cnt <= rs_cnt - 2'd1;
                default: ;
            endcase
            if (do_grant) alloc_ptr <= alloc_ptr + 1'b1;

            // Data input
            dq_v <= d2h_data_fire;
            if (d2h_data_fire) begin
                dq_ok   <= in_ok;
                dq_pad  <= (d2h_data_be == {(FLIT_W/8){1'b0}});
                dq_line <= in_line;
                dq_pd0  <= 8'd1 << in_line[2:0];
                dq_pd1  <= 8'd1 << in_line[5:3];
                dq_pd2  <= 8'd1 << in_line[8:6];
            end
            case ({do_grant, cf_adv})
                2'b10:   win_q <= win_q + 1'b1;
                2'b01:   win_q <= win_q - 1'b1;
                default: ;
            endcase

            // valid bitmap / contiguous fill
            vbit <= (vbit | vset) & ~vclr;
            hv_q <= hv_next;
            if (cf_adv) begin
                cf_ptr  <= cf1_ptr;
                cf1_ptr <= cf1_ptr + 1'b1;
                cf_pd0  <= {cf_pd0[6:0], cf_pd0[7]};
                if (cf_pd0[7])              cf_pd1 <= {cf_pd1[6:0], cf_pd1[7]};
                if (cf_pd0[7] & cf_pd1[7])  cf_pd2 <= {cf_pd2[6:0], cf_pd2[7]};
            end

        end
    end

    // Statistics for testbench checks; tied to zero in synthesis.
`ifndef SYNTHESIS
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_go <= 32'd0; st_err_to <= 32'd0; st_err_rng <= 32'd0;
            st_pad <= 32'd0; st_drop <= 32'd0; st_held_max <= {(FAW+1){1'b0}};
        end else begin
            if (do_grant)            st_go      <= st_go + 32'd1;
            if (hd_err_to)           st_err_to  <= st_err_to + 32'd1;
            if (do_err_rq | hd_err_rng) st_err_rng <= st_err_rng + 32'd1;
            if (dq_wr & dq_pad)      st_pad     <= st_pad + 32'd1;
            if (dq_v & ~dq_ok)       st_drop    <= st_drop + 32'd1;
            if (held > st_held_max)  st_held_max <= held;
        end
    end
`else
    always @(*) begin
        st_go = 32'd0; st_err_to = 32'd0; st_err_rng = 32'd0;
        st_pad = 32'd0; st_drop = 32'd0; st_held_max = {(FAW+1){1'b0}};
    end
`endif

`ifdef NTX_CC_ASSERT
    wire [TSW-1:0] ov_chk = now - hd_ts;
    always @(posedge clk) if (rst_n) begin
        if (hd_pop && !hd_v)
            $display("[CC] ERROR pop on empty WrCur buffer @%0t", $time);
        if (tot_v != (held != 0) || hfull != (held >= DEPTH_V))
            $display("[CC] ERROR held flags mismatch held=%0d tot_v=%b hfull=%b @%0t", held, tot_v, hfull, $time);
        if (hd_v && (e0_q != ~ov_chk[TSW-1]))
            $display("[CC] ERROR e0_q %b != expiry of head @%0t", e0_q, $time);
        if (do_push && held >= DEPTH_V)
            $display("[CC] ERROR push on full WrCur buffer @%0t", $time);
        if (win > (1 << AW))
            $display("[CC] ERROR granted window %0d > lines @%0t", win, $time);
        if ((cf_pd0 != (8'd1 << cf_low[2:0])) || (cf_pd1 != (8'd1 << cf_low[5:3])) || (cf_pd2 != (8'd1 << cf_low[8:6])))
            $display("[CC] ERROR cf one-hot mismatch @%0t", $time);
        if (hv_q != vbit[cf_low])
            $display("[CC] ERROR hv_q %b != vbit[cf] %b @%0t", hv_q, vbit[cf_low], $time);
        if (win_q != alloc_ptr - cf_ptr)
            $display("[CC] ERROR win_q %0d != alloc-cf @%0t", win_q, $time);
        if (dq_wr && cf_adv && (dq_line == cf_low))
            $display("[CC] ERROR vbit set/clear same line @%0t", $time);
    end
    // popped deadlines must be non-decreasing (FIFO order)
    reg [TSW-1:0] last_ts; reg last_v;
    wire [TSW-1:0] ts_step = hd_ts - last_ts;     // modulo TSW
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) last_v <= 1'b0;
        else if (hd_pop) begin
            if (last_v && (ts_step >= (1 << (TSW-1))))
                $display("[CC] ERROR head_ts not monotonic %0d -> %0d @%0t", last_ts, hd_ts, $time);
            last_ts <= hd_ts; last_v <= 1'b1;
        end
    end
`endif
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && ((rg_ok ? hd_pop_r1 : hd_pop_r0) !== hd_pop || (rg_ok ? do_dir_r1 : do_dir_r0) !== do_dir)) begin
        $display("[FAIL] cc Shannon split mismatch @%0t", $time); $finish;
    end
`endif
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && (mz_q !== (mcnt == 0))) begin
        $display("[FAIL] cc mcnt zero companion mismatch @%0t", $time); $finish;
    end
    always @(posedge clk) if (rst_n && (hc_oh_q !== (4'b0001 << hq_cnt))) begin
        $display("[FAIL] cc hq_cnt one-hot mismatch oh=%b cnt=%d @%0t", hc_oh_q, hq_cnt, $time); $finish;
    end
`endif
endmodule
