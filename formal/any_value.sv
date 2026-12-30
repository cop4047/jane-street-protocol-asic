// A value that is arbitrary in every clock, but the same for everybody who reads it.  run.py turns the empty module into the $anyseq cell of Yosys; for other
// tools an empty module has free outputs anyway.  (The attribute (* anyseq *) does not work with this frontend: it leaves a net without a driver, and then every
// reader gets an arbitrary value of its own.  run.py therefore stops if any net has no driver.)
`default_nettype none
(* blackbox *)
module any_value #(
    parameter int WIDTH = 1
) (
    output logic [WIDTH-1:0] Y
);
endmodule
`default_nettype wire
