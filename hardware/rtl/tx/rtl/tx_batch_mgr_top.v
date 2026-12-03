// tx_batch_mgr_top.v - per-core TX batch manager with command pre-decode and burst expansion
//
// Wraps tx_cmd_decode -> ntx_tx_batch_mgr -> burst_sequencer. The manager issues one
// burst read per packet suffix; the sequencer expands it into sequential 64 B requests
// on mem_req_*. Response counting is done in the parent top; this block receives only
// the per-buffer last-response pulse.

module ntx_tx_batch_mgr_top #(
    parameter CORE_ID                = 0,
    parameter BUF_ID_W               = 6,
    parameter VADDR_W                = 64,
    parameter FLIT_W                 = 512,
    parameter META_W                 = 128,
    parameter BATCH_SIZE_W           = 32,
    parameter CMD_LEN_W              = 16,
    parameter PKT_LEN_W              = 16,
    parameter TX_TYPE_W              = 16,
    parameter TX_PKT_BUF_ENTRIES     = 64
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // Command path
    input  wire                     cmd_valid,
    output wire                     cmd_ready,
    input  wire [FLIT_W-1:0]        cmd_head_flit,

    // Data path
    input  wire                     data_flit_valid,
    output wire                     data_flit_ready,
    input  wire [FLIT_W-1:0]        data_flit_data,
    input  wire [19:0]              data_flit_aux,     // fields precomputed by cmd_queue

    // TX buffer interface
    output wire                     tx_buf_req,
    input  wire                     tx_buf_alloc_grant,   // alloc and imm-write grants are separate
    input  wire                     tx_buf_imm_grant,
    output wire                     tx_buf_is_alloc,
    output wire                     tx_buf_imm_req,      // imm-write request alone (no alloc)
    output wire                     tx_buf_wr_want_s,   // state-only write-want
    output wire                     tx_buf_wr_cont,     // imm-write burst look-ahead (registered)
    output wire                     tx_buf_is_t0,       // batch type (registered)
    input  wire [BUF_ID_W-1:0]      tx_buf_alloc_id,
    output wire [BUF_ID_W-1:0]      tx_buf_wr_id,
    output wire [4:0]               tx_buf_wr_offset,
    output wire                     tx_buf_wr_src,   // 1 = response, 0 = imm; data is muxed in the top write stage
    output wire                     tx_buf_set_ready,
    output wire [BUF_ID_W-1:0]      tx_buf_set_ready_id,
    output wire                     tx_buf_wr_md,    // type1 header valid with the imm-write grant
    output wire [63:0]              tx_buf_md,
    output wire                     tx_buf_md_t0,

    // Memory request path (sequential 64B requests to external mem_engine)
    output wire                     mem_req_valid,
    input  wire                     mem_req_ready,
    output wire                     mem_req_op,
    output wire [VADDR_W-1:0]       mem_req_vaddr,
    output wire [15:0]              mem_req_len,
    output wire [FLIT_W-1:0]        mem_req_data,
    output wire [BUF_ID_W+4:0]      mem_req_tag,

    // Response counting is centralized in the parent top: this block receives the
    // last-response pulse and hands per-buffer suffix setup to the top.
    input  wire                     resp_last,
    input  wire [BUF_ID_W-1:0]      resp_last_id,
    output wire                     sfx_setup_valid,
    output wire [BUF_ID_W-1:0]      sfx_setup_id,
    output wire [4:0]               sfx_setup_val,
    input  wire                     sfx_setup_ready,

    // Status
    output wire                     busy
);

    // Manager -> sequencer burst request
    wire                            mem_req_valid_int;
    wire [VADDR_W-1:0]              mem_req_addr_int;
    wire [31:0]                     mem_req_len_int;
    wire                            mem_req_op_int;
    wire [FLIT_W-1:0]               mem_req_data_int;
    wire [BUF_ID_W+4:0]             mem_req_tag_int;
    wire                            mem_req_ready_int;

    // Buffer write control only; the data mux is in the top write stage
    wire                            tx_buf_wr_src_int;
    assign tx_buf_wr_src = tx_buf_wr_src_int;
    // Sequencer response passthrough is unused (responses are counted in the top).
    /* verilator lint_off UNUSED */
    wire                            seq_resp_v_unused;
    wire [FLIT_W-1:0]               seq_resp_d_unused;
    wire                            seq_resp_l_unused;
    wire [BUF_ID_W+4:0]             seq_resp_t_unused;
    /* verilator lint_on UNUSED */

    // Busy while the manager is active or the sequencer is still issuing requests: the
    // manager goes idle one cycle before the sequencer emits its final completion write.
    wire                            mgr_busy;
    wire                            seq_done;
    assign busy = mgr_busy || !seq_done;

    // Command pre-decoder: parses the 512b head into narrow registered fields.
    wire                    dcmd_v, dcmd_r;
    wire [BATCH_SIZE_W-1:0] dcmd_bs;
    wire [6:0]              dcmd_bn, dcmd_m1, dcmd_m2;
    wire [TX_TYPE_W-1:0]    dcmd_tt;
    wire                    dcmd_t0, dcmd_last;
    wire [VADDR_W-1:0]      dcmd_ca;
    tx_cmd_decode #(.FLIT_W(FLIT_W), .BATCH_SIZE_W(BATCH_SIZE_W), .CMD_LEN_W(CMD_LEN_W),
                    .TX_TYPE_W(TX_TYPE_W), .VADDR_W(VADDR_W), .BCNT_W(7)) u_cmd_dec (
        .clk(clk), .rst_n(rst_n),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_head_flit(cmd_head_flit),
        .d_valid(dcmd_v), .d_ready(dcmd_r),
        .d_batch_size(dcmd_bs), .d_batch_n(dcmd_bn), .d_tx_type(dcmd_tt), .d_is_type0(dcmd_t0),
        .d_compl_addr(dcmd_ca), .d_batch_m1(dcmd_m1), .d_batch_m2(dcmd_m2), .d_last(dcmd_last));

    ntx_tx_batch_mgr_v12 #(
        .CORE_ID(CORE_ID),
        .BUF_ID_W(BUF_ID_W),
        .VADDR_W(VADDR_W),
        .FLIT_W(FLIT_W),
        .META_W(META_W),
        .BATCH_SIZE_W(BATCH_SIZE_W),
        .CMD_LEN_W(CMD_LEN_W),
        .PKT_LEN_W(PKT_LEN_W),
        .TX_TYPE_W(TX_TYPE_W),
        .TX_PKT_BUF_ENTRIES(TX_PKT_BUF_ENTRIES)
    ) u_vburst4 (
        .clk(clk),
        .rst_n(rst_n),

        // Command path (pre-decoded via u_cmd_dec)
        .cmd_valid(dcmd_v),
        .cmd_ready(dcmd_r),
        .cmd_batch_size_d(dcmd_bs), .cmd_batch_n_d(dcmd_bn), .cmd_tx_type_d(dcmd_tt),
        .cmd_is_type0_d(dcmd_t0),   .cmd_compl_addr_d(dcmd_ca),
        .cmd_batch_m1_d(dcmd_m1),   .cmd_batch_m2_d(dcmd_m2), .cmd_last_d(dcmd_last),

        // Data path
        .data_flit_valid(data_flit_valid),
        .data_flit_ready(data_flit_ready),
        .data_flit_data(data_flit_data),
        .data_flit_aux(data_flit_aux),

        // TX buffer interface
        .tx_buf_req(tx_buf_req),
        .tx_buf_alloc_grant(tx_buf_alloc_grant),
        .tx_buf_imm_grant(tx_buf_imm_grant),
        .tx_buf_is_alloc(tx_buf_is_alloc),
        .tx_buf_imm_req(tx_buf_imm_req),
        .tx_buf_wr_want_s(tx_buf_wr_want_s),
        .tx_buf_wr_cont(tx_buf_wr_cont),
        .tx_buf_is_t0(tx_buf_is_t0),
        .tx_buf_alloc_id(tx_buf_alloc_id),
        .tx_buf_wr_id(tx_buf_wr_id),
        .tx_buf_wr_offset(tx_buf_wr_offset),
        .tx_buf_wr_src(tx_buf_wr_src_int),
        .tx_buf_set_ready(tx_buf_set_ready),
        .tx_buf_set_ready_id(tx_buf_set_ready_id),
        .tx_buf_wr_md(tx_buf_wr_md), .tx_buf_md(tx_buf_md), .tx_buf_md_t0(tx_buf_md_t0),

        // Memory request path (to burst_sequencer)
        .mem_req_valid(mem_req_valid_int),
        .mem_req_ready(mem_req_ready_int),
        .mem_req_op(mem_req_op_int),
        .mem_req_vaddr(mem_req_addr_int),
        .mem_req_len(mem_req_len_int),
        .mem_req_data(mem_req_data_int),
        .mem_req_tag(mem_req_tag_int),

        // Centralized response count: completion pulse in, suffix setup out
        .resp_last(resp_last),
        .resp_last_id(resp_last_id),
        .sfx_setup_valid(sfx_setup_valid),
        .sfx_setup_id(sfx_setup_id),
        .sfx_setup_val(sfx_setup_val),
        .sfx_setup_ready(sfx_setup_ready),

        // Status
        .busy(mgr_busy)
    );

    // Burst sequencer
    burst_sequencer #(
        .VADDR_W(VADDR_W),
        .FLIT_W(FLIT_W),
        .BUF_ID_W(BUF_ID_W),
        .MAX_SUFFIX_FLITS(64)
    ) u_burst_seq (
        .clk(clk),
        .rst_n(rst_n),

        // From manager (burst request)
        .mem_req_valid(mem_req_valid_int),
        .mem_req_addr(mem_req_addr_int),
        .mem_req_len(mem_req_len_int),
        .mem_req_op(mem_req_op_int),
        .mem_req_data(mem_req_data_int),
        .mem_req_tag(mem_req_tag_int),
        .mem_req_ready(mem_req_ready_int),

        // To external mem_engine (sequential 64B requests)
        .mem_req_valid_seq(mem_req_valid),
        .mem_req_addr_seq(mem_req_vaddr),
        .mem_req_len_seq(mem_req_len),
        .mem_req_op_seq(mem_req_op),
        .mem_req_data_seq(mem_req_data),
        .mem_req_tag_seq(mem_req_tag),
        .mem_req_ready_seq(mem_req_ready),

        // Response passthrough unused
        .mem_resp_valid(1'b0),
        .mem_resp_data({FLIT_W{1'b0}}),
        .mem_resp_last_flit(1'b0),
        .mem_resp_tag({(BUF_ID_W+5){1'b0}}),
        .mem_resp_ready(),
        .mem_resp_valid_out(seq_resp_v_unused),
        .mem_resp_data_out(seq_resp_d_unused),
        .mem_resp_last_flit_out(seq_resp_l_unused),
        .mem_resp_tag_out(seq_resp_t_unused),
        .mem_resp_ready_in(1'b0),

        // Status (for debugging)
        .burst_done(seq_done),
        .burst_resp_count()
    );

endmodule
