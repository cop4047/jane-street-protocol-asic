# Power of the finished layout while it does something, for OpenSTA (the `sta` that LibreLane brings along):
#
#   LAYOUT=.../runs/wokwi/final PDK=.../ihp-sg13cmos5l RECORD=build/record/uart.txt sta -no_splash -exit scripts/power.tcl
#
# RECORD is written by `make record LAYOUT=...` in tb/: the edges of every net while both threads run, with the delays of the layout, so glitches count, too.
# With STILL=1 nothing moves but the clock.  Left to itself OpenSTA guesses how often the inputs change, and finds that hardly anything inside does.
# Typical corner.  Prints one row: mW of flip-flops, logic, clock tree, program stores and all together; what the clock alone costs is in the first and the last two, too.
set top  tt_um_cop4047_proto_emu
set libs $::env(PDK)/libs.ref

source [file join [file dirname [info script]] record.tcl]
read_states $libs/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
read_liberty $libs/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib
read_verilog $::env(LAYOUT)/nl/$top.nl.v
link_design $top
read_sdc $::env(LAYOUT)/sdc/$top.sdc
read_spef $::env(LAYOUT)/spef/nom/$top.nom.spef

lassign [use_record] name clocks missing
set extra 0.0
dict for {cell watts} $missing { set extra [expr { $extra + $watts }] }
with_output_to_variable report { report_power -digits 6 }
set row "| $name | $clocks |"
foreach group { Sequential Combinational Clock Macro Total } {
    if { ![regexp -line "^$group +\\S+ +\\S+ +\\S+ +(\\S+)" $report -> watts] } { error "no $group in the report:\n$report" }
    if { $group in { Combinational Total } } { set watts [expr { $watts + $extra }] }          ;# the logic behind the program stores, and the wires from them
    append row [format " %.2f |" [expr { $watts * 1e3 }]]
}
puts "[dict size $missing] cells behind the program stores that OpenSTA leaves out: [format %.3f [expr { $extra * 1e3 }]] mW"
puts $row
