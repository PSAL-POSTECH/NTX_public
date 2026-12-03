// cxl_mem_reorder.v - CXL.mem response reordering between the NIC model and NTX (testbench)
//
// The NIC model answers reads in issue order; this stage attaches each read's tag and
// delivers responses out of order (cfg_shuffle / cfg_hold), with optional duplicate
// (DUP_EVERY) and out-of-window (BAD_EVERY) injection. NTX always accepts responses
// (one slot per read), so there is no out_ready.
`timescale 1ns/1ps
module cxl_mem_reorder #(
    parameter integer FLIT_W    = 512,
    parameter integer TW        = 10,
    parameter integer POOL      = 64,
    parameter integer DUP_EVERY = 0,
    parameter integer DUP_DELAY = 200,
    parameter integer BAD_EVERY = 0
)(
    input  wire              clk,
    input  wire              rst_n,
    input  wire              cfg_shuffle,
    input  wire              cfg_hold,
    input  wire [7:0]        cfg_pool,          // 1..POOL

    input  wire              req_fire,          // NTX read accepted by the NIC
    input  wire [TW-1:0]     req_tag,

    input  wire              nic_valid,
    output wire              nic_ready,
    input  wire [FLIT_W-1:0] nic_data,

    output reg               out_valid,
    output reg  [TW-1:0]     out_tag,
    output reg  [FLIT_W-1:0] out_data
);
    // Tags of outstanding reads, in issue order
    integer tq [0:4095];
    integer tq_h, tq_t;

    // Reorder pool
    reg              pv   [0:POOL-1];
    integer          ptag [0:POOL-1];
    reg [FLIT_W-1:0] pdat [0:POOL-1];
    integer          page [0:POOL-1];
    integer          pn, stamp;

    // Pending duplicate
    reg              dv; integer dwhen, dtag; reg [FLIT_W-1:0] ddat;

    // Statistics
    integer st_in, st_out, st_dup, st_bad, st_ooo, st_maxdisp;
    integer next_seq, idle, now, last_tag, rs;
    integer seq_of [0:4095];
    reg     delivered [0:65535];                    // tag issue sequence (by tag value, 2 laps)
    integer iss_n;

    wire [7:0] cap = (cfg_pool == 8'd0) ? 8'd1 : ((cfg_pool > POOL) ? POOL[7:0] : cfg_pool);
    // ready comes from the registered pool count so the NIC and this stage agree on
    // every handshake (pn itself is updated with blocking assignments).
    reg [15:0] pn_r;
    assign nic_ready = (pn_r < cap);
    wire   nic_fire  = nic_valid & nic_ready;

    integer i, sel, disp;
    reg     emit;
    initial if (!$value$plusargs("SEED=%d", rs)) rs = 1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tq_h = 0; tq_t = 0; pn = 0; stamp = 0; dv = 1'b0;
            for (i = 0; i < POOL; i = i + 1) pv[i] = 1'b0;
            st_in = 0; st_out = 0; st_dup = 0; st_bad = 0; st_ooo = 0; st_maxdisp = 0;
            next_seq = 0; idle = 0; now = 0; last_tag = 0; iss_n = 0;
            out_valid <= 1'b0; out_tag <= 0; out_data <= 0; pn_r <= 16'd0;
        end else begin
            now = now + 1;
            if (req_fire) begin
                tq[tq_t % 4096] = req_tag; tq_t = tq_t + 1;
                seq_of[req_tag] = iss_n; iss_n = iss_n + 1; last_tag = req_tag;
            end
            // Accept from the NIC: the response answers the oldest outstanding read
            if (nic_fire) begin
                for (i = 0; i < POOL; i = i + 1) if (!pv[i]) sel = i;
                if (tq_h >= tq_t) $display("[RO] ERROR response with no outstanding read @%0t", $time);
                if (pv[sel]) $display("[RO] ERROR pool full on insert pn=%0d pn_r=%0d @%0t", pn, pn_r, $time);
                pv[sel] = 1'b1; ptag[sel] = tq[tq_h % 4096]; pdat[sel] = nic_data;
                page[sel] = stamp; stamp = stamp + 1; pn = pn + 1; tq_h = tq_h + 1;
                st_in = st_in + 1; idle = 0;
            end else
                idle = idle + 1;

            // Deliver at most one response per cycle
            out_valid <= 1'b0;
            if (BAD_EVERY != 0 && pn != 0 && (st_out % BAD_EVERY) == BAD_EVERY - 1 && st_bad * BAD_EVERY < st_out + 1) begin
                out_valid <= 1'b1; out_tag <= (last_tag + 300) % (1 << TW);
                out_data  <= {FLIT_W/32{$random(rs)}};
                st_bad = st_bad + 1;
            end else if (dv && now >= dwhen) begin
                out_valid <= 1'b1; out_tag <= dtag; out_data <= ddat;
                dv = 1'b0; st_dup = st_dup + 1;
            end else if (pn != 0) begin
                emit = cfg_hold    ? ((pn >= cap) || (idle >= 16)) :
                       cfg_shuffle ? ((pn >= cap) || (idle >= 4) || ({$random(rs)} % 2 == 0)) : 1'b1;
                if (emit) begin
                    sel = -1;
                    if (cfg_shuffle) begin
                        disp = {$random(rs)} % POOL;
                        for (i = 0; i < POOL; i = i + 1)
                            if (sel < 0 && pv[(disp + i) % POOL]) sel = (disp + i) % POOL;
                    end else begin
                        for (i = 0; i < POOL; i = i + 1)
                            if (pv[i] && (sel < 0 || page[i] < page[sel])) sel = i;
                    end
                    if (sel < 0) $display("[RO] ERROR pn=%0d but pool empty @%0t", pn, $time);
                    out_valid <= 1'b1; out_tag <= ptag[sel]; out_data <= pdat[sel];
                    // Out-of-order statistics: displacement from the next in-order response
                    disp = seq_of[ptag[sel]] - next_seq;
                    if (disp != 0) st_ooo = st_ooo + 1;
                    if (disp > st_maxdisp) st_maxdisp = disp;
                    delivered[seq_of[ptag[sel]] % 65536] = 1'b1;
                    while (delivered[next_seq % 65536]) begin
                        delivered[next_seq % 65536] = 1'b0; next_seq = next_seq + 1;
                    end
                    if (DUP_EVERY != 0 && !dv && ((st_out + 1) % DUP_EVERY) == 0) begin
                        dv = 1'b1; dwhen = now + 1 + ({$random(rs)} % DUP_DELAY);
                        dtag = ptag[sel]; ddat = pdat[sel];
                    end
                    pv[sel] = 1'b0; pn = pn - 1; st_out = st_out + 1;
                end
            end
            pn_r <= pn;
        end
    end

    // Delivered-sequence bookkeeping for the in-order pointer
    integer di;
    initial for (di = 0; di < 65536; di = di + 1) delivered[di] = 1'b0;
endmodule
