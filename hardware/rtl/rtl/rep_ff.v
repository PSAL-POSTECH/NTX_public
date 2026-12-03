// rep_ff.v - single flop in its own module, used to replicate a high-fanout select
//
// Separate instances of a user module are not merged by synthesis, so N instances
// with the same D stay N flops. Each copy drives only a slice of the wide mux it selects.
module rep_ff (
    input  wire clk,
    input  wire rst_n,
    input  wire d,
    output reg  q
);
    always @(posedge clk or negedge rst_n)
        if (!rst_n) q <= 1'b0;
        else        q <= d;
endmodule
