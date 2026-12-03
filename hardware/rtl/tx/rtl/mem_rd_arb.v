// mem_rd_arb.v - payload-generic N:1 round-robin arbiter for TX memory reads
//
// Merges N per-core TX suffix read requests ({vaddr, len, tag}) into one read port.
// Each requester has a 2-entry queue; the output is registered. Above RADIX inputs
// the arbiter is built as a tree of RADIX-wide leaves.
module mem_rd_arb #(
    parameter N_CORES    = 4,
    parameter PAYLOAD_W  = 592,   // payload width excluding op (vaddr+len+data bundle)
    parameter RADIX      = 4
)(
    input  wire                          clk,
    input  wire                          rst_n,

    // per-core requests
    input  wire [N_CORES-1:0]            wr_valid,
    output wire [N_CORES-1:0]            wr_ready,
    input  wire [N_CORES-1:0]            wr_op,
    input  wire [N_CORES*PAYLOAD_W-1:0]  wr_payload_flat,

    // merged port
    output wire                          mem_wr_valid,
    input  wire                          mem_wr_ready,
    output wire                          mem_wr_op,
    output wire [PAYLOAD_W-1:0]          mem_wr_payload
);
    localparam PTR_W = (N_CORES > 1) ? $clog2(N_CORES) : 1;

    // Pairwise RR priority: pm[c*N+d] = 1 when requester d is ahead of c in the
    // round-robin order starting at one-hot pointer oh. grant[c] = pend[c] & ~|(pend & pm[c])
    // picks the same winner as a masked find-first, without a carry chain.
    function [N_CORES*N_CORES-1:0] pm_of;
        input [N_CORES-1:0] oh;
        integer a, b;
        reg [N_CORES-1:0] m;
        begin
            m[0] = oh[0];
            for (a = 1; a < N_CORES; a = a + 1) m[a] = m[a-1] | oh[a];
            for (a = 0; a < N_CORES; a = a + 1)
                for (b = 0; b < N_CORES; b = b + 1)
                    pm_of[a*N_CORES+b] = (b == a) ? 1'b0 :
                                         (b <  a) ? (m[b] | ~m[a]) : (~m[a] & m[b]);
        end
    endfunction

generate
if (N_CORES == 1) begin : g_passthru
    // 2-entry skid FIFO: wr_ready (= ~full) and mem_wr_valid (= ~empty) are registered,
    // so upstream accept does not chain into downstream ready; 2 entries keep full throughput.
    reg  [1:0]           s_cnt;
    reg                  s_wsel, s_rsel;
    // Ping-pong entries kept as separate regs 0/1 so s_wsel drives only two capture
    // enables instead of a PAYLOAD_W-wide write mux.
    reg                  s_op0, s_op1;
    reg [PAYLOAD_W-1:0]  s_pl0, s_pl1;
    wire s_full  = (s_cnt == 2'd2);
    wire s_empty = (s_cnt == 2'd0);
    assign wr_ready       = ~s_full;
    assign mem_wr_valid   = ~s_empty;
    assign mem_wr_op      = s_rsel ? s_op1 : s_op0;
    assign mem_wr_payload = s_rsel ? s_pl1 : s_pl0;
    wire s_push = wr_valid[0] & ~s_full;
    wire s_pop  = ~s_empty & mem_wr_ready;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s_cnt <= 2'd0; s_wsel <= 1'b0; s_rsel <= 1'b0; end
        else begin
            if (s_push & ~s_wsel) begin s_op0 <= wr_op[0]; s_pl0 <= wr_payload_flat; end
            if (s_push &  s_wsel) begin s_op1 <= wr_op[0]; s_pl1 <= wr_payload_flat; end
            if (s_push) s_wsel <= ~s_wsel;
            if (s_pop) s_rsel <= ~s_rsel;
            case ({s_push, s_pop})
                2'b10: s_cnt <= s_cnt + 2'd1;
                2'b01: s_cnt <= s_cnt - 2'd1;
                default: ;
            endcase
        end
    end

end else if (N_CORES > RADIX) begin : g_tree
    localparam NSL = (N_CORES + RADIX - 1) / RADIX;
    localparam SLW = RADIX;

    wire [NSL-1:0]            sl_valid, sl_ready, sl_op;
    wire [NSL*PAYLOAD_W-1:0]  sl_payload;

    genvar s, i;
    for (s = 0; s < NSL; s = s + 1) begin : g_slice
        wire [SLW-1:0]            v_i, r_i, o_i;
        wire [SLW*PAYLOAD_W-1:0]  p_i;

        for (i = 0; i < SLW; i = i + 1) begin : g_map
            if (s*SLW + i < N_CORES) begin : g_real
                assign v_i[i] = wr_valid[s*SLW + i];
                assign o_i[i] = wr_op   [s*SLW + i];
                assign p_i[i*PAYLOAD_W +: PAYLOAD_W] = wr_payload_flat[(s*SLW+i)*PAYLOAD_W +: PAYLOAD_W];
                assign wr_ready[s*SLW + i] = r_i[i];
            end else begin : g_pad
                assign v_i[i] = 1'b0;
                assign o_i[i] = 1'b0;
                assign p_i[i*PAYLOAD_W +: PAYLOAD_W] = {PAYLOAD_W{1'b0}};
            end
        end

        mem_rd_arb #(.N_CORES(SLW), .PAYLOAD_W(PAYLOAD_W), .RADIX(RADIX)) u_leaf (
            .clk(clk), .rst_n(rst_n),
            .wr_valid(v_i), .wr_ready(r_i), .wr_op(o_i), .wr_payload_flat(p_i),
            .mem_wr_valid(sl_valid[s]), .mem_wr_ready(sl_ready[s]), .mem_wr_op(sl_op[s]),
            .mem_wr_payload(sl_payload[s*PAYLOAD_W +: PAYLOAD_W]));
    end

    mem_rd_arb #(.N_CORES(NSL), .PAYLOAD_W(PAYLOAD_W), .RADIX(RADIX)) u_join (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(sl_valid), .wr_ready(sl_ready), .wr_op(sl_op), .wr_payload_flat(sl_payload),
        .mem_wr_valid(mem_wr_valid), .mem_wr_ready(mem_wr_ready), .mem_wr_op(mem_wr_op),
        .mem_wr_payload(mem_wr_payload));

end else begin : g_leaf
    // 2 <= N <= RADIX: flat arbiter
    reg  [1:0]              cnt     [0:N_CORES-1];
    reg                     wptr    [0:N_CORES-1];
    reg                     rptr    [0:N_CORES-1];
    // Ping-pong entries kept as separate regs 0/1: wptr drives only two capture
    // enables instead of a PAYLOAD_W-wide write mux.
    reg                     p_op0   [0:N_CORES-1];
    reg                     p_op1   [0:N_CORES-1];
    reg  [PAYLOAD_W-1:0]    p_pl0   [0:N_CORES-1];
    reg  [PAYLOAD_W-1:0]    p_pl1   [0:N_CORES-1];

    wire [N_CORES-1:0] pend;
    genvar gc;
    for (gc = 0; gc < N_CORES; gc = gc + 1) begin : g_st
        assign pend    [gc] = (cnt[gc] != 2'd0);
        assign wr_ready[gc] = (cnt[gc] != 2'd2);
    end

    wire [N_CORES-1:0] accept = wr_valid & wr_ready;

    // registered pairwise priority
    reg  [N_CORES*N_CORES-1:0] pm_q;
    wire [N_CORES-1:0] grant;
    genvar gg;
    for (gg = 0; gg < N_CORES; gg = gg + 1) begin : g_gnt
        assign grant[gg] = pend[gg] & ~|(pend & pm_q[gg*N_CORES +: N_CORES]);
    end

    // Winner select as a one-hot(grant) AND-OR mux; a "last wins" loop would build an
    // N_CORES-deep priority chain on the payload path.
    integer c;
    reg                g_op;
    reg [PAYLOAD_W-1:0] g_pl;
    reg [PTR_W-1:0]    g_idx;
    always @(*) begin
        g_op  = 1'b0;
        g_pl  = {PAYLOAD_W{1'b0}};
        g_idx = {PTR_W{1'b0}};
        for (c = 0; c < N_CORES; c = c + 1) begin
            g_op  = g_op  | (grant[c] & (rptr[c] ? p_op1[c] : p_op0[c]));
            g_pl  = g_pl  | ({PAYLOAD_W{grant[c]}} & (rptr[c] ? p_pl1[c] : p_pl0[c]));
            g_idx = g_idx | ({PTR_W{grant[c]}} & c[PTR_W-1:0]);
        end
    end

    reg                 o_valid;
    reg                 o_op;
    reg [PAYLOAD_W-1:0] o_pl;

    assign mem_wr_valid   = o_valid;
    assign mem_wr_op      = o_op;
    assign mem_wr_payload = o_pl;

    wire o_free = ~o_valid | mem_wr_ready;
    wire fire   = (|pend) & o_free;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) o_valid <= 1'b0;
        else if (fire) begin
            o_valid <= 1'b1;
            o_op    <= g_op;
            o_pl    <= g_pl;
        end else if (mem_wr_ready)
            o_valid <= 1'b0;
    end

    integer k;
    reg     pop_k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < N_CORES; k = k + 1) begin
                cnt[k] <= 2'd0; wptr[k] <= 1'b0; rptr[k] <= 1'b0;
            end
            pm_q <= pm_of({{(N_CORES-1){1'b0}}, 1'b1});   // pointer at index 0
        end else begin
            for (k = 0; k < N_CORES; k = k + 1) begin
                pop_k = fire && grant[k];
                case ({accept[k], pop_k})
                    2'b10: cnt[k] <= cnt[k] + 2'd1;
                    2'b01: cnt[k] <= cnt[k] - 2'd1;
                    default: ;
                endcase
                // Capture is enabled by wr_ready, keeping late wr_valid off the payload
                // broadcast; only the commit (cnt++, wptr toggle) uses accept.
                if (wr_ready[k] & ~wptr[k]) begin
                    p_pl0[k] <= wr_payload_flat[k*PAYLOAD_W +: PAYLOAD_W];
                    p_op0[k] <= wr_op[k];
                end
                if (wr_ready[k] &  wptr[k]) begin
                    p_pl1[k] <= wr_payload_flat[k*PAYLOAD_W +: PAYLOAD_W];
                    p_op1[k] <= wr_op[k];
                end
                if (accept[k]) wptr[k] <= ~wptr[k];
                if (pop_k)     rptr[k] <= ~rptr[k];
            end
            if (fire)                                  // next pointer = winner + 1
                pm_q <= pm_of({grant[N_CORES-2:0], grant[N_CORES-1]});
        end
    end
end
endgenerate
endmodule
