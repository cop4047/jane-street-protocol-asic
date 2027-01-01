# Power of the finished layout while it does something, for OpenSTA (the `sta` that LibreLane brings along):
#
#   LAYOUT=.../runs/wokwi/final PDK=.../ihp-sg13cmos5l RECORD=build/record/uart.txt sta -no_splash -exit scripts/power.tcl
#
# RECORD is written by `make record LAYOUT=...` in tb/: the edges of every net while both threads run, with the delays of the layout, so glitches count, too.
# Without RECORD nothing moves but the clock.  Left to itself OpenSTA guesses how often the inputs change, and finds that hardly anything inside does.
# Typical corner.  Prints one row: mW of flip-flops, logic, clock tree, program stores and all together; what the clock alone costs is in the first and the last two, too.
set top  tt_um_cop4047_proto_emu
set libs $::env(PDK)/libs.ref

read_liberty $libs/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
read_liberty $libs/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib
read_verilog $::env(LAYOUT)/nl/$top.nl.v
link_design $top
read_sdc $::env(LAYOUT)/sdc/$top.sdc
read_spef $::env(LAYOUT)/spef/nom/$top.nom.spef

set_power_activity -input -activity 0
if { [info exists ::env(RECORD)] } {
    set name [file rootname [file tail $::env(RECORD)]]
    set f [open $::env(RECORD)]
    set ns [gets $f]
    while { [gets $f line] >= 0 } { dict set record [lindex [split $line] 0] [lrange [split $line] 1 2] }
    close $f
    set clocks [expr { [lindex [dict get $record clk] 0] / 2 }]
    foreach net [get_nets *] {
        set driver [get_pins -quiet -of_objects $net -filter direction==output]
        lassign [dict get $record [get_name $net]] n share             ;# an error if the record does not have this net: it is from another layout
        set activity [list -density [expr { $n / $ns }] -duty $share]
        if { [llength $driver] == 1 } {
            set_power_activity -pins $driver {*}$activity
        } elseif { [get_name $net] ne "clk" } {
            set_power_activity -input_ports [get_ports [get_name $net]] {*}$activity
        }
    }
} else {
    set name "only the clock"
    set clocks "-"
    set_power_activity -global -activity 0                              ;# this one overrides all others
}
with_output_to_variable report { report_power -digits 6 }
set row "| $name | $clocks |"
foreach group { Sequential Combinational Clock Macro Total } {
    if { ![regexp -line "^$group +\\S+ +\\S+ +\\S+ +(\\S+)" $report -> watts] } { error "no $group in the report:\n$report" }
    append row [format " %.2f |" [expr { $watts * 1e3 }]]
}
puts $row
