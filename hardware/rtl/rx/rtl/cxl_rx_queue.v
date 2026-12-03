// cxl_rx_queue.v - CXL.mem receive queue that restores issue order of read responses
//
// Each read carries tag = its slot {lap, slot} and is issued only when a slot is free,
// so responses never need backpressure. A response writes its slot and sets its valid
// bit (out-of-window or duplicate tags are dropped); the head slot drains in order into
// the ring while it is valid and the ring has room. Storage is cxl_rxq_sram (32 KB).
module cxl_rx_queue #(
    parameter integer FLIT_W = 512,
    parameter integer AW     = 9,              // 512 slots (one-hot groups assume 9)
    parameter integer TW     = AW + 1          // tag = {lap, slot}
)(
    input  wire              clk,
    input  wire              rst_n,
    input  wire              enable,           // CXL.mem mode

    // issue (PRI)
    output wire [TW-1:0]     iss_tag,          // tag of the next read
    output wire              iss_room,         // a slot is free
    input  wire              iss_fire,         // read accepted by the NIC

    // response (always accepted)
    input  wire              rsp_valid,
    input  wire [TW-1:0]     rsp_tag,
    input  wire [FLIT_W-1:0] rsp_data,

    // in-order drain into the staging ring
    input  wire              out_room,         // ring can take a word (registered, margin covers lag)
    output reg               out_valid,
    output wire [FLIT_W-1:0] out_data,
    output wire              slot_free,        // a slot was drained (PRI in-flight -1)

    // stats (testbench)
    output reg  [31:0]       st_rsp,           // responses accepted
    output reg  [31:0]       st_drop,          // responses dropped (bad tag / duplicate)
    output reg  [TW-1:0]     st_win_max        // max outstanding window
);
    localparam integer N = 1 << AW;

    // pointers
    reg  [TW-1:0]  alloc_ptr;                  // next tag to issue
    reg  [TW-1:0]  head_ptr;                   // oldest outstanding slot
    reg  [TW-1:0]  head1_ptr;                  // head + 1
    reg  [TW-1:0]  win_q;                      // alloc_ptr - head_ptr (0..N)
    reg  [TW-1:0]  alloc_p1;                   // alloc_ptr + 1
    wire [TW-1:0]  win_p1 = win_q + 1'b1;
    wire [TW-1:0]  win_m1 = win_q - 1'b1;
    wire [AW-1:0]  head_low  = head_ptr[AW-1:0];
    wire [AW-1:0]  head1_low = head1_ptr[AW-1:0];

    assign iss_tag  = alloc_ptr;
    assign iss_room = ~win_q[AW];              // win < N

    // response input: tag check in the input cycle, write next cycle
    reg                dq_v, dq_ok;
    reg  [AW-1:0]      dq_line;
    reg  [FLIT_W-1:0]  dq_data;
    reg  [7:0]         dq_pd0, dq_pd1, dq_pd2;  // one-hot of dq_line[2:0], [5:3], [8:6]
    reg  [N-1:0]       vbit;                    // per-slot valid bitmap

    wire               dq_wr   = dq_v & dq_ok;
    wire [AW-1:0]      in_line = rsp_tag[AW-1:0];
    wire [TW-1:0]      in_off  = rsp_tag - head_ptr;
    wire               in_fwd  = dq_wr & (dq_line == in_line);   // same slot written last cycle
    wire               in_ok   = (in_off < win_q) & ~vbit[in_line] & ~in_fwd;

    // 512b data register: no reset (qualified by dq_v)
    always @(posedge clk) begin
        if (rsp_valid) dq_data <= rsp_data;
    end

    // in-order drain
    reg            hv_q;                        // vbit[head]
    reg  [7:0]     hd_pd0, hd_pd1, hd_pd2;      // one-hot of head_low groups
    // hv_q alone implies an outstanding slot in CXL.mem mode (a slot becomes valid only
    // through an in-window response, and responses are gated off in CXL.cache mode), so
    // the window and mode terms are left out of this 512-way broadcast (asserted below).
    wire           rd_iss  = hv_q & out_room;
    wire           hv_next = rd_iss ? (vbit[head1_low] | (dq_wr & (dq_line == head1_low)))
                                    : (hv_q            | (dq_wr & (dq_line == head_low)));
    assign slot_free = rd_iss;

    wire [N-1:0] vset, vclr;
    genvar gv;
    generate for (gv = 0; gv < N; gv = gv + 1) begin : g_vb
        assign vset[gv] = dq_wr  & dq_pd2[gv>>6] & dq_pd1[(gv>>3)&7] & dq_pd0[gv&7];
        assign vclr[gv] = rd_iss & hd_pd2[gv>>6] & hd_pd1[(gv>>3)&7] & hd_pd0[gv&7];
    end endgenerate

    cxl_rxq_sram #(.DEPTH(N), .AW(AW), .W(FLIT_W)) u_mem (
        .clk(clk),
        .we(dq_wr), .waddr(dq_line), .wdata(dq_data),
        .raddr(head_low), .rdata(out_data));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            alloc_ptr <= {TW{1'b0}}; alloc_p1 <= {{(TW-1){1'b0}}, 1'b1};
            head_ptr  <= {TW{1'b0}}; head1_ptr <= {{(TW-1){1'b0}}, 1'b1};
            win_q     <= {TW{1'b0}};
            dq_v      <= 1'b0; dq_ok <= 1'b0; dq_line <= {AW{1'b0}};
            dq_pd0    <= 8'd1; dq_pd1 <= 8'd1; dq_pd2 <= 8'd1;
            hd_pd0    <= 8'd1; hd_pd1 <= 8'd1; hd_pd2 <= 8'd1;
            vbit      <= {N{1'b0}};
            hv_q      <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            // issue/drain only select precomputed +1/-1 values (no adder after the
            // late NIC-ready input)
            if (iss_fire) begin alloc_ptr <= alloc_p1; alloc_p1 <= alloc_p1 + 1'b1; end
            case ({iss_fire, rd_iss})
                2'b10:   win_q <= win_p1;
                2'b01:   win_q <= win_m1;
                default: ;
            endcase

            dq_v <= rsp_valid;
            if (rsp_valid) begin
                dq_ok   <= in_ok;
                dq_line <= in_line;
                dq_pd0  <= 8'd1 << in_line[2:0];
                dq_pd1  <= 8'd1 << in_line[5:3];
                dq_pd2  <= 8'd1 << in_line[8:6];
            end

            vbit <= (vbit | vset) & ~vclr;
            hv_q <= hv_next;
            if (rd_iss) begin
                head_ptr  <= head1_ptr;
                head1_ptr <= head1_ptr + 1'b1;
                hd_pd0    <= {hd_pd0[6:0], hd_pd0[7]};
                if (hd_pd0[7])             hd_pd1 <= {hd_pd1[6:0], hd_pd1[7]};
                if (hd_pd0[7] & hd_pd1[7]) hd_pd2 <= {hd_pd2[6:0], hd_pd2[7]};
            end
            out_valid <= rd_iss;                 // SRAM read latency 1
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_rsp <= 32'd0; st_drop <= 32'd0; st_win_max <= {TW{1'b0}};
        end else begin
            if (dq_wr)          st_rsp  <= st_rsp + 32'd1;
            if (dq_v & ~dq_ok)  st_drop <= st_drop + 32'd1;
            if (win_q > st_win_max) st_win_max <= win_q;
        end
    end
`else
    always @(*) begin st_rsp = 32'd0; st_drop = 32'd0; st_win_max = {TW{1'b0}}; end
`endif

`ifdef NTX_RXQ_ASSERT
    always @(posedge clk) if (rst_n) begin
        if (alloc_p1 != alloc_ptr + 1'b1)
            $display("[RXQ] ERROR alloc_p1 != alloc_ptr+1 @%0t", $time);
        if (win_q != alloc_ptr - head_ptr)
            $display("[RXQ] ERROR win_q %0d != alloc-head @%0t", win_q, $time);
        if (win_q > N)
            $display("[RXQ] ERROR window %0d > slots @%0t", win_q, $time);
        if (iss_fire && !iss_room)
            $display("[RXQ] ERROR read issued with no free slot @%0t", $time);
        if (hv_q != vbit[head_low])
            $display("[RXQ] ERROR hv_q %b != vbit[head] %b @%0t", hv_q, vbit[head_low], $time);
        if ((hd_pd0 != (8'd1 << head_low[2:0])) || (hd_pd1 != (8'd1 << head_low[5:3])) || (hd_pd2 != (8'd1 << head_low[8:6])))
            $display("[RXQ] ERROR head one-hot mismatch @%0t", $time);
        if (hv_q && (win_q == {TW{1'b0}}))
            $display("[RXQ] ERROR head valid with an empty window @%0t", $time);
        if (hv_q && !enable)
            $display("[RXQ] ERROR head valid in CXL.cache mode @%0t", $time);
        if (dq_wr && rd_iss && (dq_line == head_low))
            $display("[RXQ] ERROR write and drain on the same slot @%0t", $time);
    end
`endif
endmodule
