// rr_arb.v - round-robin N:1 arbiter with a registered grant output
//
// The registered grant cuts the core->arb->core combinational path. Masking the
// current grant (req & ~gnt) prevents a double grant; pointer rotation keeps it fair.
// The grant is one cycle late, so requesters must hold req until granted.
module rr_arb #(
    parameter N  = 16,
    parameter LW = 4,         // clog2(N)
    // RR=1: round-robin (fair under sustained contention).
    // RR=0: registered fixed priority (lowest requester), shorter path;
    //       for sparse requesters only.
    parameter RR = 1,
    // GATED=1 adds gnt_g = registered (cand & gate_nx). With gate_nx = the next-cycle value
    // of a qualifier q, gnt_g == gnt & q every cycle, but comes straight from a flop.
    parameter GATED = 0,
    // BURST=1 lets a requester whose cont bit is set be granted again in the cycle right
    // after its grant (it is removed from the ~gnt exclusion). cont must mean "the granted
    // requester will write this cycle and still have a valid request next cycle" (a
    // registered look-ahead from the requester), so no back-to-back grant is wasted.
    parameter BURST = 0
)(
    input  wire           clk,
    input  wire           rst_n,
    input  wire [N-1:0]   req,
    output reg  [N-1:0]   gnt,       // registered one-hot grant
    output reg            gnt_any,    // registered |gnt
    input  wire           gate_nx,    // GATED only: next-cycle value of the qualifier
    output reg  [N-1:0]   gnt_g,      // GATED only: == gnt & qualifier
    input  wire [N-1:0]   cont        // BURST only: registered continue look-ahead per requester
);
    reg [LW-1:0] ptr;
    wire [N-1:0] elig = (BURST != 0) ? (req & ~(gnt & ~cont))   // burst: keep a continuing grant
                                     : (req & ~gnt);             // exclude current grant

    // mask_ge[i] = (i >= ptr)
    wire [N-1:0] mask_ge;
    genvar gi;
    generate for (gi=0; gi<N; gi=gi+1) begin: g_mask
        assign mask_ge[gi] = (gi[LW-1:0] >= ptr);
    end endgenerate
    wire [N-1:0] eh = elig & mask_ge;

    // Lowest set bit at/after ptr (eh), else lowest overall (elig).
    // Log-depth (Kogge-Stone) prefix-OR instead of a linear chain.
    localparam integer LVL = (N > 1) ? $clog2(N) : 1;
    wire [N-1:0] ksh [0:LVL];   // inclusive prefix-OR of eh   (per level)
    wire [N-1:0] ksa [0:LVL];   // inclusive prefix-OR of elig (per level)
    assign ksh[0] = eh;
    assign ksa[0] = elig;
    genvar dd, ii;
    generate for (dd=0; dd<LVL; dd=dd+1) begin: g_ks
        for (ii=0; ii<N; ii=ii+1) begin: g_bit
            if (ii >= (1<<dd)) begin: g_sh
                assign ksh[dd+1][ii] = ksh[dd][ii] | ksh[dd][ii-(1<<dd)];
                assign ksa[dd+1][ii] = ksa[dd][ii] | ksa[dd][ii-(1<<dd)];
            end else begin: g_ns
                assign ksh[dd+1][ii] = ksh[dd][ii];
                assign ksa[dd+1][ii] = ksa[dd][ii];
            end
        end
    end endgenerate
    // Exclusive prefix: pre[i] = inclusive[i-1] = OR(vec[0..i-1]); pre[0]=0
    wire [N-1:0] pre_h, pre_a;
    assign pre_h[0] = 1'b0;
    assign pre_a[0] = 1'b0;
    generate for (gi=1; gi<N; gi=gi+1) begin: g_pre
        assign pre_h[gi] = ksh[LVL][gi-1];
        assign pre_a[gi] = ksa[LVL][gi-1];
    end endgenerate
    // RR: lowest after ptr first, else wrap. RR=0: lowest overall.
    wire [N-1:0] cand = (RR != 0) ? ((|eh) ? (eh & ~pre_h) : (elig & ~pre_a))
                                  : (elig & ~pre_a);

    // One-hot cand -> binary index as an OR tree (log depth).
    wire [LW-1:0] win;
    genvar wb, wk;
    generate for (wb=0; wb<LW; wb=wb+1) begin: g_win
        wire [N-1:0] wsel;
        for (wk=0; wk<N; wk=wk+1) begin: g_wbit
            if (((wk >> wb) & 1) != 0) assign wsel[wk] = cand[wk];
            else                       assign wsel[wk] = 1'b0;
        end
        assign win[wb] = |wsel;
    end endgenerate
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin gnt <= {N{1'b0}}; gnt_any <= 1'b0; ptr <= {LW{1'b0}}; gnt_g <= {N{1'b0}}; end
        else begin
            gnt_g <= (GATED != 0) ? (cand & {N{gate_nx}}) : {N{1'b0}};
            gnt <= cand;                                  // registered grant
            gnt_any <= |cand;
            if (|cand) ptr <= (win == (N-1)) ? {LW{1'b0}} : (win + 1'b1);
        end
    end
endmodule
