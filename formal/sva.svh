// `IF_THEN  a |-> b       `IF_NEXT  a |=> b
// The free SystemVerilog frontend of Yosys knows concurrent assertions over booleans and $past, but no implication and no sequences.  With SVA_FULL
// these are the operators of the language, for tools that have them.  The module declares `ok`: 0 disables the property, as in `disable iff (!ok)`,
// and `started`: there was a clock before this one, so $past has a value.
`ifndef FORMAL_SVA_SVH
`define FORMAL_SVA_SVH
`define ALWAYS(NAME, B)     NAME: assert property (@(posedge clk) disable iff (!ok) (B));
`define REACH(NAME, B)      NAME: cover property (@(posedge clk) (started && ok && (B)));
`ifdef SVA_FULL
`define IF_THEN(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (A) |-> (B));
`define IF_NEXT(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (A) |=> (B));
`else
`define IF_THEN(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (!(A) || (B)));
`define IF_NEXT(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (!(started && $past(ok && (A))) || (B)));
`endif
`endif
