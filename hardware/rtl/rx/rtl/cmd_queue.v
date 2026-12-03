// cmd_queue.v - per-core SRAM-backed command queue (host -> RX/TX batch manager)
//
// The host loads one command as a flit burst (flit 0 = head, then data flits, ending
// with in_last); the queue then presents cmd_head_flit (cmd_valid) followed by the data
// flits (data_flit_valid, data_flit_last). Reads are issued every cycle ahead of the
// consumer into a prefetch FIFO (depth >= RD_LAT+1), sustaining 1 flit/cycle.
//
// Cut-through: the head is presented as soon as it arrives, and data entries are read
// while the rest of the command is still being loaded (an entry is processed once it is
// valid). One command is held at a time; the next head is accepted after the current
// command has been loaded and drained (in_ready = ~load_done). Before the load completes,
// entry k is read only once flit k+1 has been written (lead = load_cnt - iss_ptr >= 3), so
// such a read is never the last one and the type0 lo bank (entry k needs flit k+1) is
// complete. After in_last, the remaining entries are read as before.
module cmd_queue #(
    parameter FLIT_W   = 512,
    parameter MAX_DATA = 255,
    parameter RD_LAT   = 1
)(
    input  wire                clk,
    input  wire                rst_n,

    input  wire                in_valid,
    output wire                in_ready,
    input  wire [FLIT_W-1:0]   in_data,
    input  wire                in_last,

    output wire                cmd_valid,
    input  wire                cmd_ready,
    output wire [FLIT_W-1:0]   cmd_head_flit,
    output wire                data_flit_valid,
    input  wire                data_flit_ready,
    output wire [FLIT_W-1:0]   data_flit_data,
    output wire                data_flit_last,
    // TX fields of the current data flit, precomputed when the flit lands in the prefetch
    // FIFO (see tx_aux below). RX ignores it.
    output wire [19:0]         data_flit_aux,
    // data_flit_valid already split by the routing bit head[192] (is_rx), as flops:
    // data_flit_valid_tx == data_flit_valid & ~head[192], _rx == data_flit_valid & head[192].
    output reg                 data_flit_valid_tx,
    output reg                 data_flit_valid_rx,
    // Registered look-ahead == (ge2 | landed): if the head flit is popped this cycle,
    // data_flit_valid is still 1 next cycle.
    output reg                 data_flit_nv
);
    localparam AW  = (MAX_DATA > 1) ? $clog2(MAX_DATA) : 1;
    localparam DPW = $clog2(MAX_DATA + 1);
    localparam S_LOAD=2'd0, S_CMD=2'd1, S_DATA=2'd2;
    localparam FD = 4, FAW = 2;          // prefetch FIFO depth 4 (>= RD_LAT+1)

    reg [1:0]        state;
    reg [FLIT_W-1:0] head_reg;
    reg [DPW:0]      load_cnt;           // flits loaded (incl. head)
    reg [DPW:0]      n_data;             // number of data flits
    reg [DPW:0]      iss_ptr;            // next flit index to issue a read for
    // Type0 TX command (head[192]=0 is_tx, head[63:48]=0 type0), latched with the head.
    // Its data flits are stored with the lo 8 B one entry earlier (cmd_sram2), so entry k =
    // {F_k[511:64], F_{k+1}[63:0]}; the first flit's lo 8 B (packet 0 header) goes to the
    // last entry (wr_addr - 1 wraps) and is read first: reads start at index -1.
    reg              t0cmd;
    reg              load_done;          // in_last accepted (n_data valid)
    reg  [DPW:0]     lead;               // load_cnt - iss_ptr (mod), kept incrementally
    reg              rd_ok;              // registered (lead >= 3)

    assign in_ready      = ~load_done;
    assign cmd_valid     = (state == S_CMD);
    assign cmd_head_flit = head_reg;

    // load
    wire              sram_wr_en   = in_valid & ~load_done & (load_cnt != 0);
    wire [AW-1:0]     sram_wr_addr = load_cnt[AW-1:0] - 1'b1;
    wire [AW-1:0]     sram_wr_addr_lo = load_cnt[AW-1:0] - (t0cmd ? 2'd2 : 2'd1);   // type0: lo 8 B one entry earlier
    wire [FLIT_W-1:0] sram_rd_data;

    // prefetch FIFO
    reg [FLIT_W-1:0] fifo_d [0:FD-1];
    reg              fifo_l [0:FD-1];
    // The TX batch manager's per-flit arithmetic (flit counts and zero tests of the 12-bit
    // length fields) is computed on the SRAM read data as it lands and stored per entry, so
    // the FIFO output feeds the manager's registers without an adder in between.
    //   {t0_drop, t0_wr[5:0], t1_imm_is0, t1_rem[5:0], sfx_is0, sfx[4:0]}
    // Type0 entries carry the next packet's 8 B header in d[63:0], so the type0 fields
    // describe that packet: t0_wr = staging writes = ceil(PktLen/64); t0_drop = its last
    // command flit holds no data beyond the realigned writes (PktLen mod 64 == 0 or >= 57),
    // i.e. one more entry (carrying only the following header) must be popped after it.
    reg  [19:0]      fifo_a [0:FD-1];
    function [19:0] tx_aux;
        input [FLIT_W-1:0] d;
        begin
            tx_aux[19]    = (d[5:0] == 6'd0) | (d[5:0] >= 6'd57);            // t0_drop
            tx_aux[18:13] = d[11:6] + {5'd0, |d[5:0]};                       // t0_wr = ceil(pkt/64)
            tx_aux[12]    = ~|d[16 +: 12];                                   // imm == 0
            tx_aux[11:6]  = d[16+6 +: 6] + {5'd0, |d[16 +: 6]};              // ceil(imm/64)
            tx_aux[5]     = ~|d[0 +: 12];                                    // pkt == 0
            tx_aux[4:0]   = d[6 +: 5] + {4'd0, |d[0 +: 6]};                  // ceil(pkt/64) (5b)
        end
    endfunction
    reg [FAW:0]      f_head, f_tail;
    wire [FAW:0]     f_cnt   = f_tail - f_head;
    wire             f_empty = (f_head == f_tail);

    // in-flight read tracking
    reg  [2:0]  inflight;
    wire [3:0]  occ          = {1'b0, f_cnt} + {1'b0, inflight};
    wire        more_to_issue = (state == S_DATA) && (load_done ? (iss_ptr != n_data) : rd_ok);
    wire        issue         = more_to_issue && (occ < FD);
    wire        iss_is_last   = load_done && (iss_ptr == (n_data - 1'b1));

    cmd_sram2 #(.AW(AW), .DW(FLIT_W), .LOW(64), .RD_LAT(RD_LAT), .WR_LAT(1)) u_dmem (
        .clk(clk),
        .wr_en(sram_wr_en), .wr_addr(sram_wr_addr), .wr_addr_lo(sram_wr_addr_lo), .wr_data(in_data),
        .rd_en(issue), .rd_addr(iss_ptr[AW-1:0]), .rd_data(sram_rd_data));

    // issued read lands RD_LAT cycles later
    reg [RD_LAT-1:0] land_v, land_l;
    wire landed      = land_v[RD_LAT-1];
    wire landed_last = land_l[RD_LAT-1];

    // data_flit_valid comes straight from a flop. Occupancy is kept as thermometer
    // flags (ge1..ge4, valid = ge1), so push/pop only hold or shift them and ready adds
    // a single mux stage; candidates p0/p1 are precomputed independently of ready.
    reg    ge1, ge2, ge3, ge4;          // ge_k = (occupancy >= k), FD=4
    assign data_flit_valid = ge1;
    assign data_flit_data  = fifo_d[f_head[FAW-1:0]];
    assign data_flit_last  = fifo_l[f_head[FAW-1:0]];
    assign data_flit_aux   = fifo_a[f_head[FAW-1:0]];
    wire   df_fire = ge1 & data_flit_ready;     // pop
    // candidates for pop=0 (ready-independent)
    wire p0_1 = landed ? 1'b1 : ge1;
    wire p0_2 = landed ? ge1  : ge2;
    wire p0_3 = landed ? ge2  : ge3;
    wire p0_4 = landed ? ge3  : ge4;
    // candidates for pop=1 (ready-independent)
    wire p1_1 = landed ? ge1  : ge2;
    wire p1_2 = landed ? ge2  : ge3;
    wire p1_3 = landed ? ge3  : ge4;
    wire p1_4 = landed ? ge4  : 1'b0;

    // Next values of ge1 and head_reg[192] (same as the main always block below), used to
    // register the split valids one cycle early
    wire ld_fire = in_valid & in_ready;
    wire ge1_nx  = df_fire ? p1_1 : p0_1;
    wire h192_nx = (ld_fire & (load_cnt == 0)) ? in_data[192] : head_reg[192];
    // Next values of ge2 and landed (same as the main always block below), used to
    // register data_flit_nv
    wire ge2_nx    = df_fire ? p1_2 : p0_2;
    wire landed_nx;
    generate if (RD_LAT == 1) begin : g_lnx1 assign landed_nx = issue; end
             else begin : g_lnx2 assign landed_nx = land_v[RD_LAT-2]; end endgenerate
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin data_flit_valid_tx <= 1'b0; data_flit_valid_rx <= 1'b0; data_flit_nv <= 1'b0; end
        else begin
            data_flit_valid_tx <= ge1_nx & ~h192_nx;
            data_flit_valid_rx <= ge1_nx &  h192_nx;
            data_flit_nv       <= ge2_nx | landed_nx;
        end
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && ((data_flit_valid_tx !== (ge1 & ~head_reg[192])) ||
                                        (data_flit_valid_rx !== (ge1 &  head_reg[192])))) begin
        $display("[FAIL] cmd_queue split valid mismatch @%0t", $time); $finish;
    end
    always @(posedge clk) if (rst_n && (data_flit_nv !== (ge2 | landed))) begin
        $display("[FAIL] cmd_queue next-valid look-ahead mismatch @%0t", $time); $finish;
    end
    // a new head is accepted only with the read side idle
    always @(posedge clk) if (rst_n && (state == S_LOAD) && (ge1 || (inflight != 0) || landed || !f_empty)) begin
        $display("[FAIL] cmd_queue not empty in S_LOAD @%0t", $time); $finish;
    end
    wire [DPW:0] lead_ref = load_cnt - iss_ptr;
    always @(posedge clk) if (rst_n && (state != S_LOAD) && ((lead !== lead_ref) || (rd_ok !== (lead_ref >= 3)))) begin
        $display("[FAIL] cmd_queue rd_ok/lead mismatch @%0t", $time); $finish;
    end
`endif

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_LOAD; load_cnt <= 0; n_data <= 0; iss_ptr <= 0; head_reg <= 0; t0cmd <= 1'b0;
            load_done <= 1'b0; lead <= 0; rd_ok <= 1'b0;
            f_head <= 0; f_tail <= 0; inflight <= 0; land_v <= 0; land_l <= 0;
            ge1 <= 1'b0; ge2 <= 1'b0; ge3 <= 1'b0; ge4 <= 1'b0;
        end else begin
            // read issue pipe
            if (RD_LAT == 1) begin
                land_v <= issue;
                land_l <= iss_is_last & issue;
            end else begin
                land_v <= {land_v[RD_LAT-2:0], issue};
                land_l <= {land_l[RD_LAT-2:0], (iss_is_last & issue)};
            end
            if (issue) iss_ptr <= iss_ptr + 1'b1;
            // lead = load_cnt - iss_ptr: +1 per data-flit write, -1 per issue (set at the head)
            begin : g_lead
                reg [DPW:0] lead_nx;
                lead_nx = lead + {{DPW{1'b0}}, sram_wr_en} - {{DPW{1'b0}}, issue};
                if (ld_fire && (load_cnt == 0))
                    lead_nx = (~in_data[192] & (in_data[63:48] == 16'd0)) ? 2 : 1;   // head: iss_ptr -1 / 0
                lead  <= lead_nx;
                rd_ok <= (lead_nx >= 3);
            end

            // in-flight: +1 on issue / -1 on land
            case ({issue, landed})
                2'b10: inflight <= inflight + 1'b1;
                2'b01: inflight <= inflight - 1'b1;
                default: ;
            endcase

            // land -> FIFO push
            if (landed) begin
                fifo_d[f_tail[FAW-1:0]] <= sram_rd_data;
                fifo_l[f_tail[FAW-1:0]] <= landed_last;
                fifo_a[f_tail[FAW-1:0]] <= tx_aux(sram_rd_data);
                f_tail <= f_tail + 1'b1;
            end
            // consume -> FIFO pop
            if (df_fire) f_head <= f_head + 1'b1;
            // thermometer occupancy update
            ge1 <= df_fire ? p1_1 : p0_1;
            ge2 <= df_fire ? p1_2 : p0_2;
            ge3 <= df_fire ? p1_3 : p0_3;
            ge4 <= df_fire ? p1_4 : p0_4;

            // load (continues in S_CMD / S_DATA until in_last)
            if (ld_fire) begin
                load_cnt <= load_cnt + 1'b1;
                if (in_last) begin
                    load_done <= 1'b1;
                    n_data    <= load_cnt;      // data flits = total-1
                end
            end

            case (state)
                S_LOAD: begin
                    if (ld_fire) begin          // load_cnt == 0 here: head flit
                        head_reg <= in_data;
                        t0cmd    <= ~in_data[192] & (in_data[63:48] == 16'd0);   // type0 TX command
                        iss_ptr  <= (~in_data[192] & (in_data[63:48] == 16'd0)) ?
                                    {(DPW+1){1'b1}} : {(DPW+1){1'b0}};          // type0 starts at -1
                        state    <= S_CMD;
                    end
                end
                S_CMD: begin
                    if (cmd_ready) begin
                        if (load_done && (n_data == 0)) begin
                            state <= S_LOAD; load_cnt <= 0; load_done <= 1'b0;
                        end else state <= S_DATA;
                    end
                end
                S_DATA: begin
                    if (df_fire && data_flit_last) begin
                        state <= S_LOAD; load_cnt <= 0; load_done <= 1'b0;
                    end
                end
                default: state <= S_LOAD;
            endcase
        end
    end
endmodule
