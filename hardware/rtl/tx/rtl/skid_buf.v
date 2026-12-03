// skid_buf.v - 2-slot skid buffer with fully registered valid/ready
//
// o_valid/o_data and i_ready (= ~skid_valid) are all register outputs, so neither
// direction has a combinational path through this stage. Two slots sustain full
// throughput at one cycle of added latency.
module skid_buf #(
    parameter integer W = 512
)(
    input  wire          clk,
    input  wire          rst_n,
    input  wire          i_valid,
    output wire          i_ready,
    input  wire [W-1:0]  i_data,
    output wire          o_valid,
    input  wire          o_ready,
    output wire [W-1:0]  o_data
);
    reg          o_valid_r;
    reg [W-1:0]  o_data_r;
    reg          skid_valid;
    reg [W-1:0]  skid_data;

    assign i_ready = ~skid_valid;          // accept only when the skid slot is empty
    assign o_valid = o_valid_r;
    assign o_data  = o_data_r;

    wire xfer_in  = i_valid  & i_ready;
    wire xfer_out = o_valid_r & o_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            o_valid_r <= 1'b0; skid_valid <= 1'b0;
            o_data_r  <= {W{1'b0}}; skid_data <= {W{1'b0}};
        end else begin
            if (~o_valid_r | xfer_out) begin       // output slot free or draining
                if (skid_valid) begin
                    o_data_r <= skid_data; o_valid_r <= 1'b1;
                    skid_valid <= 1'b0;
                end else if (xfer_in) begin
                    o_data_r <= i_data;    o_valid_r <= 1'b1;
                end else begin
                    o_valid_r <= 1'b0;
                end
            end else if (xfer_in) begin            // output busy: park in skid slot
                skid_data <= i_data; skid_valid <= 1'b1;
            end
        end
    end
endmodule
