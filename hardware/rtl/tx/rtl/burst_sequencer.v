// burst_sequencer.v - expands one burst memory request into N sequential 64 B requests
//
// The batch manager issues one request per packet suffix (mem_req_len = N*64 bytes);
// this module issues N 64 B requests (address +64, tag offset +1 each). It never waits
// for responses, which pass straight through; the manager tracks them itself.
// Assumes the manager only issues requests with len >= 64.

// Design notes:
// - 1-bit FSM `running` (0 = idle/accepting, 1 = issuing). A response-wait state would
//   serialize bursts and deadlock the manager's pipelined multi-packet flow.
// - idle_q/idle_q2/idle_q3 hold the same value (~running) but are written as
//   structurally different expressions so synthesis keeps three flops; this splits
//   the high capture/load fanout and keeps state decode off the control paths.
// - All request outputs come directly from flops. Wide capture registers latch on
//   every idle cycle; the manager holds a request stable until ready, so the value
//   latched on the accept cycle is the real request.

module burst_sequencer #(
    parameter VADDR_W            = 64,
    parameter FLIT_W             = 512,
    parameter BUF_ID_W           = 6,
    parameter MAX_SUFFIX_FLITS   = 64   // max N flits/packet
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // From tx_batch_mgr (burst request)
    input  wire                         mem_req_valid,
    input  wire [VADDR_W-1:0]           mem_req_addr,
    input  wire [31:0]                  mem_req_len,       // N*64 (in bytes)
    input  wire                         mem_req_op,
    input  wire [FLIT_W-1:0]            mem_req_data,
    input  wire [BUF_ID_W+4:0]          mem_req_tag,       // {buf_id[BUF_ID_W+4:5], offset[4:0]}
    output wire                         mem_req_ready,

    // To mem_engine (sequential 64B requests)
    output wire                         mem_req_valid_seq,
    output wire [VADDR_W-1:0]           mem_req_addr_seq,
    output wire [31:0]                  mem_req_len_seq,   // always 64
    output wire                         mem_req_op_seq,
    output wire [FLIT_W-1:0]            mem_req_data_seq,
    output wire [BUF_ID_W+4:0]          mem_req_tag_seq,   // {buf_id, offset+i}
    input  wire                         mem_req_ready_seq,

    // From mem_engine (responses)
    input  wire                         mem_resp_valid,
    input  wire [FLIT_W-1:0]            mem_resp_data,
    input  wire                         mem_resp_last_flit,
    input  wire [BUF_ID_W+4:0]          mem_resp_tag,
    output wire                         mem_resp_ready,

    // To tx_batch_mgr (passthrough responses)
    output wire                         mem_resp_valid_out,
    output wire [FLIT_W-1:0]            mem_resp_data_out,
    output wire                         mem_resp_last_flit_out,
    output wire [BUF_ID_W+4:0]          mem_resp_tag_out,
    input  wire                         mem_resp_ready_in,

    // Burst status (debug)
    output wire                         burst_done,
    output wire [31:0]                  burst_resp_count
);

    // Burst context
    reg [BUF_ID_W-1:0]          burst_buf_id;       // tag upper bits
    reg                         burst_op;
    reg [31:0]                  burst_data_lo;      // only data[31:0] is used (reads carry 0)
    reg [5:0]                   burst_cnt;          // # of 64B flits in this burst (1..63 used)

    reg [5:0]                   req_idx;            // current request index (0..burst_cnt-1)
    wire [5:0]                  req_idx_next = req_idx + 1'b1;
    wire                        req_done = (req_idx_next >= burst_cnt);  // >= : safe for cnt<=1

    // Running request outputs (straight from FFs)
    reg [VADDR_W-1:0]           cur_addr;
    reg [4:0]                   cur_tag_off;

    // 1-bit FSM and registered idle flags
    reg running;    // 1 = S_SEQ_REQ
    reg idle_q;     // == !running; drives capture enables
    reg idle_q2;    // == !running, different expression; drives the
                    //   cur_addr/cur_tag_off/req_idx load selects
    reg idle_q3;    // == !running, third form; drives mem_req_ready only

    wire advance      = running && mem_req_ready_seq;          // a request was accepted
    wire running_next = running ? !(mem_req_ready_seq && req_done)
                                : mem_req_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            running <= 1'b0;
            idle_q  <= 1'b1;
            idle_q2 <= 1'b1;
            idle_q3 <= 1'b1;
        end else begin
            running <= running_next;
            // idle_q: direct complement of running_next
            idle_q  <= !running_next;
            // idle_q2: same value, structurally different expression (kept as a separate flop)
            idle_q2 <= running ? (mem_req_ready_seq && req_done)
                               : !mem_req_valid;
            // idle_q3: same value, sum-of-products form (kept as a separate flop)
            idle_q3 <= ( running & mem_req_ready_seq & req_done)
                     | (~running & ~mem_req_valid);
        end
    end

    // Burst capture: latch on every idle cycle (mem_req_valid does not gate these)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            burst_buf_id  <= {BUF_ID_W{1'b0}};
            burst_op      <= 1'b0;
            burst_data_lo <= 32'd0;
            burst_cnt     <= 6'd0;
        end else if (idle_q) begin
            burst_buf_id  <= mem_req_tag[BUF_ID_W+4:5];
            burst_op      <= mem_req_op;
            burst_data_lo <= mem_req_data[31:0];
            burst_cnt     <= mem_req_len[11:6];   // # of 64B flits (<=63)
        end
    end

    // Running address / tag offset / index: load while idle, +64/+1 on accept
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cur_addr    <= {VADDR_W{1'b0}};
            cur_tag_off <= 5'd0;
            req_idx     <= 6'd0;
        end else if (idle_q2) begin
            cur_addr    <= mem_req_addr;          // base for request 0
            cur_tag_off <= mem_req_tag[4:0];
            req_idx     <= 6'd0;
        end else if (advance) begin
            cur_addr    <= cur_addr + 64'd64;
            cur_tag_off <= cur_tag_off + 5'd1;
            req_idx     <= req_idx_next;
        end
    end

    // Sequential request outputs (all from flops)
    assign mem_req_valid_seq = running;
    assign mem_req_addr_seq  = cur_addr;
    assign mem_req_len_seq   = 32'd64;
    assign mem_req_op_seq    = burst_op;
    assign mem_req_data_seq  = {{(FLIT_W-32){1'b0}}, burst_data_lo};
    assign mem_req_tag_seq   = {burst_buf_id, cur_tag_off};

    assign mem_req_ready = idle_q3;

    // Response passthrough (no buffering)
    assign mem_resp_ready         = mem_resp_ready_in;
    assign mem_resp_valid_out     = mem_resp_valid;
    assign mem_resp_data_out      = mem_resp_data;
    assign mem_resp_last_flit_out = mem_resp_last_flit;
    assign mem_resp_tag_out       = mem_resp_tag;

    // Debug status
    assign burst_done       = !running && !running_next;
    assign burst_resp_count = 32'd0;   // responses are counted by the manager

`ifdef SEQ_DBG
    always @(posedge clk) if (rst_n && (mem_req_valid || running || mem_req_valid_seq))
        $display("%0t SEQ run=%b idq=%b idq2=%b | in:v=%b rdy=%b op=%b len=%0d | out:v=%b rdyq=%b idx=%0d cnt=%0d op_r=%b",
                 $time, running, idle_q, idle_q2, mem_req_valid, mem_req_ready, mem_req_op,
                 mem_req_len, mem_req_valid_seq, mem_req_ready_seq, req_idx, burst_cnt, burst_op);
`endif

endmodule
