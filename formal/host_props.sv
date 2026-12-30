// What proto_core may take for granted of proto_host_spi: core_env.sv assumes it.  The pins and all answers are free.
`default_nettype none
`include "sva.svh"

module host_props (
    input wire clk, rst_n, h_run_we, h_prog_re, h_prog_we, h_push, h_pop, armed, load, in_data,
    input wire [3:0] cmd
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = 1'b1;                                                  // also in the very first clock: core_env.sv assumes it there
    `IF_THEN(a_reset, !rst_n, !h_run_we && !h_prog_re && !h_prog_we && !h_push && !h_pop)        // else a thread could keep its registers through a reset
    `ALWAYS(a_one, $onehot0({h_run_we, h_prog_re, h_prog_we, h_push, h_pop}))                   // else a thread could start with another word than 0
    `IF_THEN(a_load, load, in_data)                                                          // these two make a_one inductive for pops
    `IF_THEN(a_armed, armed, in_data && cmd == 4'd4)
    `REACH(c_run, h_run_we)
    `REACH(c_read, h_prog_re)
    `REACH(c_pop, h_pop)
    `REACH(c_push, h_push)
    `REACH(c_write, h_prog_we)
endmodule

bind proto_host_spi host_props u_host_props (.*);

`default_nettype wire
