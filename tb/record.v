// Records every net of the chip while both threads run, for scripts/power.tcl (`make record`).  Only with the routed netlist (timing.py): in the RTL the run bits have other names.
`timescale 1ns/1ps
module record;
  reg [8*256-1:0] file;
  wire both = tt_um_cop4047_proto_emu.\run[0] & tt_um_cop4047_proto_emu.\run[1] ;
  initial if ($value$plusargs("record=%s", file)) begin
    wait (both === 1'b1);                                               // loading the programs takes much longer than running them, and is another kind of work
    $dumpfile(file);
    $dumpvars(1, tt_um_cop4047_proto_emu);
    wait (both !== 1'b1);
    $dumpoff;
  end
endmodule
