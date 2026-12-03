// fake_nic_cc.v - CXL.cache NIC model with NIC-side PRI (testbench)
//
// Pre-issues WrCur up to LIMIT, queues the GO-WritePull(UQID) grants in order, and spends
// one per packet flit as D2H Data; the record format matches fake_nic_dense. When holding
// GOs at a record boundary with no packet, the oldest GO older than cfg_T is closed with an
// empty (BE=0) Data. Optional shuffle, duplicate and out-of-range injection.
`timescale 1ns/1ps
module fake_nic_cc #(
    parameter integer FLIT_W    = 512,
    parameter integer LIMIT     = 512,
    parameter integer SHUF      = 8,
    parameter integer DUP_EVERY = 0,
    parameter integer DUP_DELAY = 1500,
    parameter integer BAD_EVERY = 0
)(
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 cfg_enable,
    input  wire [1:0]           cfg_len_mode,
    input  wire [15:0]          cfg_len_fixed,
    input  wire [1:0]           cfg_hash_mode,
    input  wire [15:0]          cfg_hash_fixed,
    input  wire [6:0]           cfg_hash_ncores,
    input  wire [31:0]          cfg_max_packets,
    input  wire [31:0]          cfg_burst_pkts,     // 0 = continuous, no bursts
    input  wire [31:0]          cfg_burst_gap,
    input  wire [31:0]          cfg_burst_gap_max,  // random burst gap upper bound (<= gap: fixed)
    input  wire [31:0]          cfg_T,              // NIC timeout (cycles, 0 = off)
    input  wire                 cfg_shuffle,
    input  wire                 cfg_rsp_bp,         // random backpressure on H2D Rsp
    input  wire [45:0]          cfg_base,
    input  wire [45:0]          cfg_lim,

    output reg                  req_valid,
    input  wire                 req_ready,
    output reg  [45:0]          req_addr,
    output reg  [11:0]          req_cqid,

    input  wire                 rsp_valid,
    output wire                 rsp_ready,
    input  wire                 rsp_err,
    input  wire [11:0]          rsp_cqid,
    input  wire [11:0]          rsp_uqid,

    output reg                  data_valid,
    input  wire                 data_ready,
    output reg  [11:0]          data_uqid,
    output reg  [FLIT_W-1:0]    data_data,
    output reg  [FLIT_W/8-1:0]  data_be
);
    localparam [127:0] PAD_CHUNK = {56'd0, 1'b1, 7'd0, 32'd0, 16'd0, 16'd0};

    // Statistics
    integer st_wrcur, st_go, st_goerr, st_bad, st_data, st_empty, st_close_pad, st_dup;
    integer st_max_life, outstanding, st_pkts, st_flits;

    integer now;
    reg [31:0] lfsr;

    // Record generation (same format as fake_nic_dense)
    function [15:0] len_of; input [31:0] s;
        case (cfg_len_mode)
            2'd0: len_of = cfg_len_fixed;
            2'd1: len_of = 16'd64 + 16'd64 * (s % 31);
            default: len_of = (((s * 32'h9E37_79B1) >> 8) & 16'h03FF) | 16'd1;
        endcase
    endfunction
    function [15:0] hash_of; input [31:0] s;
        case (cfg_hash_mode)
            2'd0: hash_of = cfg_hash_fixed;
            2'd1: hash_of = (cfg_hash_ncores <= 7'd1) ? 16'd0 : (s % {25'd0, cfg_hash_ncores});
            default: hash_of = (s * 32'h9E37_79B1) >> 16;
        endcase
    endfunction
    function [7:0] nch_of; input [31:0] s; reg [15:0] L;
        begin L = len_of(s); nch_of = 8'd1 + ((L + 16'd15) >> 4); end
    endfunction
    function [127:0] mkchunk; input [7:0] j; input [31:0] s;
        reg [15:0] L, H; reg [7:0] N; reg [31:0] w;
        begin
            if (j == 8'd0) begin
                L = len_of(s); H = hash_of(s); N = nch_of(s);
                mkchunk = {56'd0, 1'b0, N[6:0], s[31:0], H, L};
            end else begin
                w = {s[15:0], (j - 8'd1), 8'hAC};
                mkchunk = {4{w}};
            end
        end
    endfunction

    reg  [31:0] seq, pkt_count, burst_cnt, gap_cnt;
    reg  [7:0]  cur_ci;
    reg         done;

    // GO queue (consumed in order)
    integer gq_uqid [0:LIMIT-1];
    integer gq_cqid [0:LIMIT-1];
    integer gq_h, gq_t;

    integer issue_ts [0:4095];          // CQID -> WrCur issue time
    reg     bad_cq   [0:4095];          // CQID -> issued out of range

    // Lifetime statistics (cycles since WrCur issue)
    //   kind 0: GO-ERR by timeout  1: GO  2: Data  3: empty Data
    //   h_*: tenths of T up to 2T (+ overflow), b_*: ages T-2..T+2
    localparam integer NB = 21;
    integer h_k [0:4*NB-1];
    integer b_k [0:4*5-1];
    integer n_k [0:3], mn_k [0:3], mx_k [0:3];
    integer st_err_early, st_goerr_to;
    integer rseed;
    task add_life; input integer kind; input integer age;
        integer bn;
        begin
            n_k[kind] = n_k[kind] + 1;
            if (age < mn_k[kind]) mn_k[kind] = age;
            if (age > mx_k[kind]) mx_k[kind] = age;
            bn = (cfg_T == 0) ? 0 : (age * 10) / cfg_T;
            if (bn > NB - 1) bn = NB - 1;
            h_k[kind*NB + bn] = h_k[kind*NB + bn] + 1;
            if (age >= cfg_T - 2 && age <= cfg_T + 2) b_k[kind*5 + age - cfg_T + 2] = b_k[kind*5 + age - cfg_T + 2] + 1;
        end
    endtask
    function [31:0] draw_bgap; input dummy; reg [31:0] r;
        begin
            if (cfg_burst_gap_max > cfg_burst_gap) begin
                r = $random(rseed);
                draw_bgap = cfg_burst_gap + (r % (cfg_burst_gap_max - cfg_burst_gap + 1));
            end else
                draw_bgap = cfg_burst_gap;
        end
    endfunction
    initial if (!$value$plusargs("SEED=%d", rseed)) rseed = 1;

    // Outgoing Data pool
    reg              pl_v    [0:SHUF-1];
    reg [11:0]       pl_uqid [0:SHUF-1];
    reg [11:0]       pl_cqid [0:SHUF-1];
    reg [FLIT_W-1:0] pl_data [0:SHUF-1];
    reg              pl_emp  [0:SHUF-1];
    integer          pl_age  [0:SHUF-1];
    integer          pl_n, pl_stamp;

    // Delayed duplicates (faulty Data)
    reg              dp_v;  integer dp_when;
    reg [11:0]       dp_uqid; reg [FLIT_W-1:0] dp_data; reg dp_emp;

    reg [11:0] cq_next;
    reg [31:0] wrcur_n;
    reg        o_is_dup;
    reg [11:0] o_cqid;

    assign rsp_ready = ~cfg_rsp_bp | lfsr[3] | lfsr[7];

    integer i, k, sel;
    reg [7:0] rem, new_ci;
    reg [7:0] c_nch;
    reg       last_rec, close, gen_go, to_go, req_fired;
    reg [FLIT_W-1:0] gdat;
    reg [127:0] ck;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            now = 0; lfsr <= 32'hACE1_2468;
            st_wrcur = 0; st_go = 0; st_goerr = 0; st_bad = 0; st_data = 0; st_empty = 0;
            st_close_pad = 0; st_dup = 0; st_max_life = 0; outstanding = 0; st_pkts = 0; st_flits = 0;
            seq <= 0; pkt_count <= 0; burst_cnt <= 0; gap_cnt <= 0; cur_ci <= 0; done <= 0;
            gq_h = 0; gq_t = 0; pl_n = 0; pl_stamp = 0;
            for (i = 0; i < SHUF; i = i + 1) pl_v[i] = 1'b0;
            dp_v = 1'b0; dp_when = 0;
            req_valid <= 1'b0; req_addr <= 0; req_cqid <= 0; cq_next <= 0; wrcur_n <= 0;
            data_valid <= 1'b0; data_uqid <= 0; data_data <= 0; data_be <= 0;
            o_is_dup <= 1'b0; o_cqid <= 0;
            for (i = 0; i < 4*NB; i = i + 1) h_k[i] = 0;
            for (i = 0; i < 20; i = i + 1)   b_k[i] = 0;
            for (i = 0; i < 4; i = i + 1) begin n_k[i] = 0; mn_k[i] = 32'h7fffffff; mx_k[i] = 0; end
            st_err_early = 0; st_goerr_to = 0;
        end else begin
            now = now + 1;
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};

            // WrCur issue (pre-issue up to limit)
            req_fired = req_valid && req_ready;
            if (req_fired) begin
                issue_ts[req_cqid] = now;
                bad_cq[req_cqid]   = (req_addr >= cfg_lim);
                outstanding = outstanding + 1;
                st_wrcur = st_wrcur + 1;
                req_valid <= 1'b0;
            end
            // outstanding already includes this cycle's accept, so it never exceeds LIMIT
            if (cfg_enable && !(req_valid && !req_fired) && outstanding < LIMIT) begin
                req_valid <= 1'b1;
                req_cqid  <= cq_next;
                cq_next   <= cq_next + 1'b1;
                wrcur_n   <= wrcur_n + 1;
                if (BAD_EVERY != 0 && (wrcur_n % BAD_EVERY) == BAD_EVERY - 1) begin
                    req_addr <= cfg_lim;                  // out of range -> expect GO-ERR
                    st_bad = st_bad + 1;
                end else
                    req_addr <= cfg_base + (wrcur_n % 64);
            end

            // GO / GO-ERR receive
            if (rsp_valid && rsp_ready) begin
                if (rsp_err) begin
                    st_goerr = st_goerr + 1;
                    outstanding = outstanding - 1;
                    if (now - issue_ts[rsp_cqid] > st_max_life) st_max_life = now - issue_ts[rsp_cqid];
                    if (!bad_cq[rsp_cqid]) begin
                        st_goerr_to = st_goerr_to + 1;
                        add_life(0, now - issue_ts[rsp_cqid]);
                        if (cfg_T == 0 || now - issue_ts[rsp_cqid] < cfg_T) begin
                            st_err_early = st_err_early + 1;
                            $display("[NIC_CC] ERROR GO-ERR at age %0d < T=%0d (cqid %0d) @%0t",
                                     now - issue_ts[rsp_cqid], cfg_T, rsp_cqid, $time);
                        end
                    end
                end else begin
                    st_go = st_go + 1;
                    add_life(1, now - issue_ts[rsp_cqid]);
                    gq_uqid[gq_t % LIMIT] = rsp_uqid;
                    gq_cqid[gq_t % LIMIT] = rsp_cqid;
                    gq_t = gq_t + 1;
                    if (gq_t - gq_h > LIMIT) $display("[NIC_CC] ERROR GO queue overflow @%0t", $time);
                end
            end

            // Packet flit generation, paired with the head GO
            c_nch    = nch_of(seq);
            rem      = c_nch - cur_ci;
            new_ci   = cur_ci + 8'd4;
            last_rec = (cfg_max_packets != 0) && (pkt_count + 1 >= cfg_max_packets);
            close    = last_rec || ((cfg_burst_pkts != 0) && (burst_cnt + 1 >= cfg_burst_pkts));
            gen_go   = cfg_enable && !done && (gap_cnt == 0) && (gq_h != gq_t) && (pl_n < SHUF);

            if (gen_go) begin
                for (k = 0; k < 4; k = k + 1) begin
                    if (k < rem)      ck = mkchunk(cur_ci + k, seq);
                    else if (close)   ck = PAD_CHUNK;
                    else              ck = mkchunk(k - rem, seq + 1);
                    gdat[k*128 +: 128] = ck;
                end
                // Push into pool
                for (i = 0; i < SHUF; i = i + 1) if (!pl_v[i]) sel = i;
                pl_v[sel] = 1'b1; pl_uqid[sel] = gq_uqid[gq_h % LIMIT]; pl_cqid[sel] = gq_cqid[gq_h % LIMIT];
                pl_data[sel] = gdat; pl_emp[sel] = 1'b0; pl_age[sel] = pl_stamp;
                pl_stamp = pl_stamp + 1; pl_n = pl_n + 1; gq_h = gq_h + 1;
                st_flits = st_flits + 1;

                if (new_ci >= c_nch) begin                        // end of record
                    pkt_count <= pkt_count + 1; st_pkts = st_pkts + 1;
                    seq <= seq + 1;
                    if (close) begin
                        if (new_ci > c_nch) st_close_pad = st_close_pad + 1;  // word-closing PAD
                        cur_ci    <= 8'd0;
                        burst_cnt <= 0;
                        gap_cnt   <= draw_bgap(1'b0);
                        if (last_rec) done <= 1'b1;
                    end else begin
                        cur_ci    <= new_ci - c_nch;
                        burst_cnt <= burst_cnt + 1;
                    end
                end else
                    cur_ci <= new_ci;
            end else if (gap_cnt != 0)
                gap_cnt <= gap_cnt - 1;

            // Timeout: idle at a boundary and head GO expired -> empty Data
            // (cur_ci==0 means the word is closed; not generating means not mid-record)
            to_go = !gen_go && (cfg_T != 0) && (gq_h != gq_t) && (pl_n < SHUF) && (cur_ci == 8'd0) &&
                    cfg_enable && (done || gap_cnt != 0) &&
                    (now - issue_ts[gq_cqid[gq_h % LIMIT]] >= cfg_T);
            if (to_go) begin
                for (i = 0; i < SHUF; i = i + 1) if (!pl_v[i]) sel = i;
                pl_v[sel] = 1'b1; pl_uqid[sel] = gq_uqid[gq_h % LIMIT]; pl_cqid[sel] = gq_cqid[gq_h % LIMIT];
                pl_data[sel] = {FLIT_W{1'b0}}; pl_emp[sel] = 1'b1; pl_age[sel] = pl_stamp;
                pl_stamp = pl_stamp + 1; pl_n = pl_n + 1; gq_h = gq_h + 1;
            end

            // D2H Data output
            if (data_valid && data_ready) begin
                if (o_is_dup) st_dup = st_dup + 1;
                else begin
                    st_data = st_data + 1;
                    if (data_be == 0) st_empty = st_empty + 1;
                    add_life((data_be == 0) ? 3 : 2, now - issue_ts[o_cqid]);
                    outstanding = outstanding - 1;
                    if (now - issue_ts[o_cqid] > st_max_life) st_max_life = now - issue_ts[o_cqid];
                    // Faulty-NIC emulation: resend a copy later
                    if (DUP_EVERY != 0 && !dp_v && (st_data % DUP_EVERY) == 0) begin
                        dp_v = 1'b1; dp_when = now + DUP_DELAY;
                        dp_uqid = data_uqid; dp_data = data_data; dp_emp = (data_be == 0);
                    end
                end
                data_valid <= 1'b0;
            end
            if (!data_valid || data_ready) begin
                if (dp_v && now >= dp_when) begin
                    data_valid <= 1'b1; data_uqid <= dp_uqid; data_data <= dp_data;
                    data_be <= dp_emp ? {(FLIT_W/8){1'b0}} : {(FLIT_W/8){1'b1}};
                    o_is_dup <= 1'b1; dp_v = 1'b0;
                end else if (pl_n != 0) begin
                    sel = -1;
                    if (cfg_shuffle) begin
                        for (i = 0; i < SHUF; i = i + 1)
                            if (sel < 0 && pl_v[(lfsr[7:0] + i) % SHUF]) sel = (lfsr[7:0] + i) % SHUF;
                    end else begin
                        for (i = 0; i < SHUF; i = i + 1)
                            if (pl_v[i] && (sel < 0 || pl_age[i] < pl_age[sel])) sel = i;
                    end
                    data_valid <= 1'b1; data_uqid <= pl_uqid[sel]; data_data <= pl_data[sel];
                    data_be <= pl_emp[sel] ? {(FLIT_W/8){1'b0}} : {(FLIT_W/8){1'b1}};
                    o_is_dup <= 1'b0; o_cqid <= pl_cqid[sel];
                    pl_v[sel] = 1'b0; pl_n = pl_n - 1;
                end
            end
        end
    end
endmodule
