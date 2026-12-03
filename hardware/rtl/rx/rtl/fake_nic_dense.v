// fake_nic_dense.v - densely packed CXL NIC traffic model (testbench)
//
// Record = 1 metadata chunk (16 B) + ceil(len/16) payload chunks; records are
// concatenated with no alignment and the stream is cut into 64 B flits every 4 chunks.
// Record length and hash are pure functions of seq, so a flit straddling two records
// needs only seq and cur_ci as state. When the packet budget ends mid-flit, a PAD
// metadata chunk fills the first free slot so the walker skips the rest of the word.
//
// Metadata chunk layout:
//   [15:0]  pkt_len     [63:32] seq          [71]    is_pad
//   [31:16] rss_hash    [70:64] len_chunks   [127:72] reserved
// Payload chunk pc = four copies of {seq[15:0], pc[7:0], 8'hAC}, so the TB can
// reproduce each expected delivered beat exactly.
module fake_nic_dense #(
    parameter FLIT_W     = 512,
    parameter PKT_LEN_W  = 16,
    parameter RSS_HASH_W = 16,
    parameter META_W     = 128,
    parameter SEQ_W      = 32,
    parameter CREDIT_W   = 8,
    parameter FLIT_GAP   = 0
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  cfg_enable,
    input  wire [1:0]            cfg_len_mode,
    input  wire [PKT_LEN_W-1:0]  cfg_len_fixed,
    input  wire [1:0]            cfg_hash_mode,
    input  wire [RSS_HASH_W-1:0] cfg_hash_fixed,
    input  wire [6:0]            cfg_hash_ncores,
    input  wire [15:0]           cfg_gap,
    input  wire [31:0]           cfg_max_packets,

    input  wire                  cxl_rd_req_valid,
    output wire                  cxl_rd_req_ready,

    output wire                  cxl_rd_resp_valid,
    input  wire                  cxl_rd_resp_ready,
    output wire [FLIT_W-1:0]     cxl_rd_resp_data,
    output wire                  cxl_rd_resp_meta_valid,

    output wire [31:0]           st_pkts_sent,
    output wire [31:0]           st_flits_sent,
    output wire [CREDIT_W-1:0]   st_credit
);
    localparam S_SEND = 1'b0, S_DONE = 1'b1;

    reg                 state;
    reg [SEQ_W-1:0]     seq;          // index of the record currently being emitted
    reg [7:0]           cur_ci;       // chunk index within that record
    reg [31:0]          pkt_count, flit_count;
    reg [CREDIT_W-1:0]  credit;
    reg [15:0]          gap_cnt;

    // record parameters as pure functions of the sequence number
    function [15:0] len_of;
        input [SEQ_W-1:0] s;
        begin
            case (cfg_len_mode)
                2'd0: len_of = cfg_len_fixed;
                2'd1: len_of = 16'd64 + 16'd64 * (s % 31);
                default: len_of = (((s * 32'h9E37_79B1) >> 8) & 16'h03FF) | 16'd1;
            endcase
        end
    endfunction

    function [15:0] hash_of;
        input [SEQ_W-1:0] s;
        begin
            case (cfg_hash_mode)
                2'd0: hash_of = cfg_hash_fixed;
                2'd1: hash_of = (cfg_hash_ncores <= 7'd1) ? 16'd0
                                                          : (s % {25'd0, cfg_hash_ncores});
                default: hash_of = (s * 32'h9E37_79B1) >> 16;
            endcase
        end
    endfunction

    // chunks in a record = 1 metadata chunk + ceil(len/16) payload chunks
    function [7:0] nch_of;
        input [SEQ_W-1:0] s;
        reg [15:0] L;
        begin
            L = len_of(s);
            nch_of = 8'd1 + ((L + 16'd15) >> 4);
        end
    endfunction

    function [127:0] mkchunk;
        input [7:0]       j;      // chunk index inside the record (0 = metadata)
        input [SEQ_W-1:0] s;
        reg [15:0] L; reg [15:0] H; reg [7:0] N; reg [31:0] w;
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

    localparam [127:0] PAD_CHUNK = {56'd0, 1'b1, 7'd0, 32'd0, 16'd0, 16'd0};

    // Flit assembly: four chunks, straddling at most two records (safe because every
    // record is >= 5 chunks and a straddle takes at most 3 chunks from the next one).
    wire [7:0] c_nch = nch_of(seq);
    wire [7:0] rem   = c_nch - cur_ci;                 // chunks left in this record
    wire       last_rec = (cfg_max_packets != 32'd0) && (pkt_count + 32'd1 >= cfg_max_packets);

    wire [127:0] ck0 = (8'd0 < rem) ? mkchunk(cur_ci + 8'd0, seq)
                                    : (last_rec ? PAD_CHUNK : mkchunk(8'd0 - rem, seq + 1'b1));
    wire [127:0] ck1 = (8'd1 < rem) ? mkchunk(cur_ci + 8'd1, seq)
                                    : (last_rec ? PAD_CHUNK : mkchunk(8'd1 - rem, seq + 1'b1));
    wire [127:0] ck2 = (8'd2 < rem) ? mkchunk(cur_ci + 8'd2, seq)
                                    : (last_rec ? PAD_CHUNK : mkchunk(8'd2 - rem, seq + 1'b1));
    wire [127:0] ck3 = (8'd3 < rem) ? mkchunk(cur_ci + 8'd3, seq)
                                    : (last_rec ? PAD_CHUNK : mkchunk(8'd3 - rem, seq + 1'b1));

    wire [FLIT_W-1:0] gen_data = {ck3, ck2, ck1, ck0};

    // credit model: 1 accepted read request = permission for 1 flit
    wire req_fire = cxl_rd_req_valid & cxl_rd_req_ready;
    assign cxl_rd_req_ready = cfg_enable & (credit != {CREDIT_W{1'b1}});

    reg [7:0] sgap;
    // A flit waiting in the output register already holds one credit, so a new
    // flit needs credit > o_valid (otherwise the NIC answers more flits than reads).
    reg              o_valid;
    wire credit_ok = (credit > {{(CREDIT_W-1){1'b0}}, o_valid});
    wire gen_valid = cfg_enable & (state == S_SEND) & credit_ok & (sgap == 8'd0)
                                & (gap_cnt == 16'd0);

    // Output register: a real CXL interface presents registered outputs, so the
    // model's 512b combinational assembly is kept off the DUT's timing paths.
    reg [FLIT_W-1:0] o_data;
    wire o_fire = o_valid & cxl_rd_resp_ready;
    wire o_load = gen_valid & (!o_valid | o_fire);
    assign cxl_rd_resp_valid      = o_valid;
    assign cxl_rd_resp_data       = o_data;
    assign cxl_rd_resp_meta_valid = 1'b1;

    wire [7:0] new_ci   = cur_ci + 8'd4;
    wire       rec_done = (new_ci >= c_nch);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            o_valid <= 1'b0; o_data <= {FLIT_W{1'b0}};
        end else begin
            if (o_load)      begin o_valid <= 1'b1; o_data <= gen_data; end
            else if (o_fire) o_valid <= 1'b0;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_SEND; seq <= 0; cur_ci <= 8'd0;
            pkt_count <= 0; flit_count <= 0; credit <= 0; sgap <= 8'd0; gap_cnt <= 16'd0;
        end else begin
            case ({req_fire, o_fire})
                2'b10: credit <= credit + 1'b1;
                2'b01: credit <= credit - 1'b1;
                default: ;
            endcase

            if (o_load)            sgap <= FLIT_GAP[7:0];
            else if (sgap != 8'd0) sgap <= sgap - 8'd1;

            if (gap_cnt != 16'd0) gap_cnt <= gap_cnt - 16'd1;

            if (state == S_SEND && o_load) begin
                flit_count <= flit_count + 1'b1;
                if (rec_done) begin
                    pkt_count <= pkt_count + 1'b1;
                    seq       <= seq + 1'b1;
                    cur_ci    <= new_ci - c_nch;
                    gap_cnt   <= cfg_gap;
                    if (last_rec) state <= S_DONE;
                end else begin
                    cur_ci <= new_ci;
                end
            end
        end
    end

    assign st_pkts_sent  = pkt_count;
    assign st_flits_sent = flit_count;
    assign st_credit     = credit;
endmodule
