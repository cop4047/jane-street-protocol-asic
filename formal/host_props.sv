// What proto_core may take for granted of proto_host_spi: core_env.sv assumes it.  The pins and all answers are free.
`default_nettype none
`include "sva.svh"

module host_props (
    input wire clk, rst_n, h_run_we, h_prog_re, h_prog_we, h_push, h_pop
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = started;
    `IF_THEN(a_reset, !rst_n, !h_run_we && !h_prog_re && !h_prog_we && !h_push)          // else a thread could keep its registers through a reset
    `ALWAYS(a_one, $onehot0({h_run_we, h_prog_re, h_prog_we, h_push}))                   // else a thread could start with another word than 0
    `REACH(c_run, h_run_we)
    `REACH(c_read, h_prog_re)
endmodule

bind proto_host_spi host_props u_host_props (.*);

`default_nettype wire
