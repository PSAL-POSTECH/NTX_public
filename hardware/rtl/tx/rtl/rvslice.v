// rvslice.v - 1-deep valid/ready register slice
//
// Cuts the combinational valid/ready path between two modules. i_ready = ~v is
// local, so upstream does not depend on downstream ready. Being 1-deep it accepts
// at most every other cycle, which is sufficient for once-per-batch commands.
module rvslice #(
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
    reg          v;
    reg [W-1:0]  d;
    assign i_ready = ~v;             // accept only when empty
    assign o_valid = v;
    assign o_data  = d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v <= 1'b0;
            d <= {W{1'b0}};
        end else begin
            if (i_valid & i_ready) begin d <= i_data; v <= 1'b1; end
            else if (o_valid & o_ready) v <= 1'b0;
        end
    end
endmodule
