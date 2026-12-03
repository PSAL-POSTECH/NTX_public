// ntx_pri.v - NTX Proactive Receive Initiator (CXL.mem read issue)
//
// Issues CXL.mem read requests to the NIC and tracks the in-flight count.
// Reassembly, RSS lookup and notification are handled downstream.
//   out: CXL read request (valid/ready)
//   in : resp_accepted pulse, one per consumed response flit (decrements inflight)

module ntx_pri #(
    // REG_VALID=1: cxl_rd_req_valid comes from a flop. cfg_max_inflight_nx must be the value
    // cfg_max_inflight will hold next cycle; the compare is precomputed on the next counter
    // value, so the output is cycle-for-cycle identical to (inflight_cnt < cfg_max_inflight).
    parameter REG_VALID = 0
)(
    input  wire        clk,
    input  wire        rst_n,

    // CXL read request
    output wire        cxl_rd_req_valid,
    input  wire        cxl_rd_req_ready,

    // Response feedback
    input  wire        resp_accepted,   // 1 pulse per consumed CXL response flit

    // Configuration
    input  wire [9:0]  cfg_max_inflight,
    input  wire [9:0]  cfg_max_inflight_nx      // REG_VALID=1 only
);

    // Inflight counter (10-bit up/down)
    reg [9:0] inflight_cnt;

    wire issue_fired = cxl_rd_req_valid && cxl_rd_req_ready;

    // Issue when below max
    generate if (REG_VALID != 0) begin : g_regv
        // Next count is cnt+1 / cnt-1 / cnt: compare all three against the next cfg, select late
        reg v_q;
        wire lt_inc  = ((inflight_cnt + 10'd1) < cfg_max_inflight_nx);
        wire lt_dec  = ((inflight_cnt - 10'd1) < cfg_max_inflight_nx);
        wire lt_same = (inflight_cnt < cfg_max_inflight_nx);
        always @(posedge clk or negedge rst_n)
            if (!rst_n) v_q <= 1'b0;      // reset: cnt=0, cfg=0 -> 0<0 = 0
            else case ({issue_fired, resp_accepted})
                2'b10:   v_q <= lt_inc;
                2'b01:   v_q <= lt_dec;
                default: v_q <= lt_same;
            endcase
        assign cxl_rd_req_valid = v_q;
`ifndef SYNTHESIS
        always @(posedge clk) if (rst_n && (v_q !== (inflight_cnt < cfg_max_inflight))) begin
            $display("[FAIL] pri registered valid mismatch @%0t", $time); $finish;
        end
`endif
    end else begin : g_combv
        assign cxl_rd_req_valid = (inflight_cnt < cfg_max_inflight);
    end endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            inflight_cnt <= 0;
        else begin
            case ({issue_fired, resp_accepted})
                2'b10:   inflight_cnt <= inflight_cnt + 1;
                2'b01:   inflight_cnt <= inflight_cnt - 1;
                default: ;  // 2'b11: cancel, 2'b00: no change
            endcase
        end
    end

endmodule
