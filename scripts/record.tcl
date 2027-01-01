# How often each net changes, for scripts/power.tcl and scripts/ir_drop.tcl: from the file RECORD, or only the clock.
# Returns the name of the record and its length in clocks.
proc use_record {} {
    set_power_activity -input -activity 0
    if { [info exists ::env(RECORD)] } {
        set name [file rootname [file tail $::env(RECORD)]]
        set f [open $::env(RECORD)]
        set ns [gets $f]
        while { [gets $f line] >= 0 } { dict set record [lindex [split $line] 0] [lrange [split $line] 1 2] }
        close $f
        set clocks [expr { [lindex [dict get $record clk] 0] / 2 }]
        foreach net [get_nets *] {
            if { [get_name $net] in { VPWR VGND } } { continue }           ;# OpenROAD has the supply among the nets, OpenSTA does not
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
    return [list $name $clocks]
}
