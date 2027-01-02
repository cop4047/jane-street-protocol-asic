// `IF_THEN  a |-> b       `IF_NEXT  a |=> b
// The free SystemVerilog frontend of Yosys knows concurrent assertions over booleans and $past, but no implication and no sequences.  With SVA_FULL
// these are the operators of the language, for tools that have them.  The module declares `ok`: 0 disables the property, as in `disable iff (!ok)`,
// and `started`: there was a clock before this one, so $past has a value.
// `GIVEN  what a proof takes for granted of the module next to it.  In the proof of the whole chip (IN_TOP) that module is there, and the same line is an assertion.
`ifndef FORMAL_SVA_SVH
`define FORMAL_SVA_SVH
`define ALWAYS(NAME, B)     NAME: assert property (@(posedge clk) disable iff (!ok) (B));
`ifdef IN_TOP
`define GIVEN(NAME, B)      NAME: assert property (@(posedge clk) (B));
`else
`define GIVEN(NAME, B)      always_comb assume (B);
`endif
`ifdef IN_TOP                               // a program would have to be loaded bit by bit first; the proofs of the parts reach their covers
`define NO_REACH
`endif
`ifdef IN_JOINT                             // the same; it has two covers of its own
`define NO_REACH
`endif
`ifdef ENOUGH_MOST                          // bytes that are far apart cannot reach the covers of stream_props.sv, which `stream` has; enough_props.sv has its own
`define NO_REACH
`endif
`ifdef PACE_MOST                            // the same with those of thread_bridge_props.sv and `bridge`
`define NO_REACH
`endif
`ifdef AGE_ALONE                            // `stream` has the covers of stream_props.sv; age_props.sv has its own
`define NO_REACH
`endif
`ifdef HELD_ALONE                           // and held_props.sv
`define NO_REACH
`endif
`ifdef TOLD_ALONE                           // and told_props.sv
`define NO_REACH
`endif
`ifdef DAMAGE_ALONE                         // and damage_props.sv
`define NO_REACH
`endif
`ifdef LEADS_ALONE                          // and leads_props.sv
`define NO_REACH
`endif
`ifdef EARLY_ROOM                           // and early_props.sv
`define NO_REACH
`endif
`ifdef LAG_SUM                              // and here
`define NO_REACH
`endif
`ifdef SETTLE_MOST                          // and here
`define NO_REACH
`endif
`ifdef AGAIN_MOST                           // and here
`define NO_REACH
`endif
`ifdef VERDICT_ALONE                        // `learner` has the covers of learner_props.sv; verdict_props.sv has its own
`define NO_REACH
`endif
`ifdef NO_REACH
`define REACH(NAME, B)
`else
`define REACH(NAME, B)      NAME: cover property (@(posedge clk) (started && ok && (B)));
`endif
`ifdef SVA_FULL
`define IF_THEN(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (A) |-> (B));
`define IF_NEXT(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (A) |=> (B));
`else
`define IF_THEN(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (!(A) || (B)));
`define IF_NEXT(NAME, A, B) NAME: assert property (@(posedge clk) disable iff (!ok) (!(started && $past(ok && (A))) || (B)));
`endif
`endif
