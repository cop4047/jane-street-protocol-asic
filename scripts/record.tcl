# What scripts/power.tcl and scripts/ir_drop.tcl have in common: reading the library, and how often each net changes.

# Reads a liberty file so that OpenSTA does not count the energy of an input pin twice.  The library gives it for each state of the other pins (`when`), and once more without a state, for the states that are
# left.  At the inputs OpenSTA adds the one without a state always: 0.051 pJ instead of 0.021 for each clock of a flip-flop that stays at 0.  So that one gets the condition that it has by the rules of the
# format: none of the others.  At the outputs, groups with a `related_pin`, OpenSTA takes a mean over the states and not a sum.
proc read_states {file} {
    set f [open $file]
    set lines [split [read $f] "\n"]
    close $f
    set out {}; set others {}; set rest {}; set depth 0; set changed 0
    lappend lines "pin (end)"                                               ;# so that the last pin is finished, too
    foreach line $lines {
        if { $depth == 0 && [regexp {^\s*(pin|bus|cell)\s*\(} $line] } {
            if { [llength $others] } {
                foreach at $rest { lset out $at "[lindex $out $at] when : \"(!([join $others ") * !("]))\";"; incr changed }
            }
            set others {}; set rest {}
        }
        lappend out $line
        if { $depth == 0 && [regexp {^\s*internal_power\s*\(\s*\)\s*\{\s*$} $line] } {
            set depth 1; set start [expr { [llength $out] - 1 }]; set when ""; set related 0
        } elseif { $depth > 0 } {
            regexp {^\s*when\s*:\s*"(.*)"} $line -> when
            if { [regexp {^\s*related_pin\s*:} $line] } { set related 1 }
            incr depth [expr { [regexp -all {\{} $line] - [regexp -all {\}} $line] }]
            if { $depth == 0 && !$related } { if { $when ne "" } { lappend others $when } else { lappend rest $start } }
        }
    }
    if { $depth != 0 || $changed == 0 } { error "$file: $changed groups without a state beside groups with one, depth $depth at the end" }
    set tmp "/tmp/states.[pid].lib"
    set f [open $tmp w]
    puts $f [join [lrange $out 0 end-1] "\n"]
    close $f
    read_liberty $tmp
    file delete $tmp
    return $changed
}

# How often each net changes, from the file RECORD.  With STILL=1 only the clock does, and every other net stays at 1 for the share of the time that it has in the record: a level decides what a clock edge costs,
# and the SRAMs are read in every clock, whether a thread runs or not.  Returns the name of the record, its length in clocks, and
# {cell: W} for what OpenSTA leaves out: it follows activities from the inputs and the flip-flops on, but not from the outputs of an SRAM.  What can be reached only from there stands still for it, whatever it is
# told about those nets.  If all nets are told to change once in each clock it sees them, too, and that gives the energy of an edge.
proc use_record {} {
    set_power_activity -input -activity 0
    set name [file rootname [file tail $::env(RECORD)]]
    set still [expr { [info exists ::env(STILL)] && $::env(STILL) }]
    set f [open $::env(RECORD)]
    set ns [gets $f]
    while { [gets $f line] >= 0 } { dict set record [lindex [split $line] 0] [lrange [split $line] 1 2] }
    close $f
    set clock [lindex [dict get $record clk] 0]
    set rate {}
    foreach net [get_nets *] {
        if { [get_name $net] in { VPWR VGND } } { continue }               ;# OpenROAD has the supply among the nets, OpenSTA does not
        set driver [get_pins -quiet -of_objects $net -filter direction==output]
        lassign [dict get $record [get_name $net]] n share                 ;# an error if the record does not have this net: it is from another layout
        if { $still && $n < $clock - 2 } { set n 0 }                       ;# what changes twice in each clock is the clock tree
        set activity [list -density [expr { $n / $ns }] -duty $share]
        if { [llength $driver] == 1 } {
            set_power_activity -pins $driver {*}$activity
            if { $n } { dict set rate $driver [expr { $n / $ns }] }
        } elseif { [get_name $net] ne "clk" } {
            set_power_activity -input_ports [get_ports [get_name $net]] {*}$activity
        }
    }
    set unseen {}
    dict for {pin n} $rate {
        if { [string match "*unknown*" [get_property $pin activity]] } { dict lappend unseen [lindex [get_cells -of_objects $pin] 0] $n }
    }
    set missing {}
    if { [dict size $unseen] } {
        set period [get_property [get_clocks clk] period]
        set_power_activity -global -activity 1 -duty 0.5
        foreach {watts pins} [cell_power [dict keys $unseen]] {cell rates} $unseen {
            lassign $watts internal switching
            if { $pins > 1 } { set internal 0 }                                 ;# an SRAM: its own energy is in the report, the nets behind its outputs are not
            dict set missing $cell [expr { ($internal + $switching / $pins) * [tcl::mathop::+ {*}$rates] * $period }]
        }
        unset_power_activity -global
    }
    if { $still } { return [list "only the clock, levels of $name" "-" $missing] }
    return [list $name [expr { $clock / 2 }] $missing]
}

# {W inside, W at the outputs} {number of outputs} for each of these cells
proc cell_power {cells} {
    set tmp "/tmp/cell_power.[pid]"
    report_power -instances $cells -digits 9 > $tmp
    set f [open $tmp]
    while { [gets $f line] >= 0 } {
        if { [regexp {^\s*(\S+e\S+)\s+(\S+)\s+\S+\s+\S+\s+(\S+)$} $line -> internal switching name] } { dict set watts [string map {\\ {}} $name] [list $internal $switching] }
    }
    close $f
    file delete $tmp
    set out {}
    foreach cell $cells {
        lappend out [dict get $watts [string map {\\ {}} [get_full_name $cell]]] [llength [get_pins -of_objects $cell -filter direction==output]]      ;# an error if one is not in the report
    }
    return $out
}
