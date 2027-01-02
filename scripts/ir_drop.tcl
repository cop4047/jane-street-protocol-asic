# What the resistance of the power stripes and rails takes off the supply in the finished layout, for OpenROAD (the one that LibreLane brings along):
#
#   LAYOUT=.../runs/wokwi/final PDK=.../ihp-sg13cmos5l NET=VPWR FEED=bottom RECORD=build/record/ethernet.txt openroad -exit -no_splash scripts/ir_drop.tcl
#
# NET   VPWR or VGND.
# FEED  all: each stripe is held at its voltage over its whole length.  LibreLane assumes that, so that only the rails count.
#       bottom, top: each stripe gets its current at this end alone.  The stripes are the only supply pins of a tile, and where the chip around it connects them is not known here; no place is worse
#       than one end for the whole of a stripe.
# RECORD, STILL  as for power.tcl: what happens, and whether nothing moves but the clock.
#
# Typical corner, resistances of the PDK's LEF, average currents: not the peak behind a clock edge (scripts/peak_drop.py), and nothing of what is inside the SRAM macros or outside the tile.
# One net and one way of feeding take a minute: run several at once.  Prints one row: mV on average, at the worst cell and at the worst pin of an SRAM, mA in the busiest piece of a rail and of a stripe,
# and in the busiest place where vias lead from one metal to the next, all cuts of that place together.
set top   tt_um_cop4047_proto_emu
set libs  $::env(PDK)/libs.ref
set net   $::env(NET)
set feed  $::env(FEED)
set volts [dict get { VPWR 1.2 VGND 0.0 } $net]

read_db $::env(LAYOUT)/odb/$top.odb
source [file join [file dirname [info script]] record.tcl]
read_states $libs/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
read_liberty $libs/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib
read_sdc $::env(LAYOUT)/sdc/$top.sdc
read_spef $::env(LAYOUT)/spef/nom/$top.nom.spef
lassign [use_record] name clocks missing

set tmp "/tmp/ir_drop.[pid]"
set source {}
if { $feed ne "all" } {
    set side [dict get { bottom yMin top yMax } $feed]
    set f [open $tmp.feed w]
    set ends {}
    foreach pin [[[ord::get_db_block] findBTerm $net] getBPins] {
        foreach box [$pin getBoxes] {
            set y [ord::dbu_to_microns [$box $side]]
            set y [expr { $feed eq "bottom" ? $y + 1 : $y - 1 }]
            lappend ends $y
            puts $f "[ord::dbu_to_microns [expr { ([$box xMin] + [$box xMax]) / 2 }]],$y,2,$volts"
        }
    }
    close $f
    set ends [lsort -real $ends]
    if { [lindex $ends end] - [lindex $ends 0] > 1 } { error "a stripe of $net does not go as far as the others: from [lindex $ends 0] to [lindex $ends end]" }
    set source [list -vsrc $tmp.feed]
}
set_pdnsim_net_voltage -net $net -voltage $volts
dict for {cell watts} $missing {
    if { [get_property $cell ref_name] ne "RM_IHPSG13_1P_64x16_c2" } { set_pdnsim_inst_power -inst [get_full_name $cell] -power $watts }       ;# the SRAMs have a power already, 300 times what is missing
}
analyze_power_grid -net $net -voltage_file $tmp.v -enable_em -em_outfile $tmp.i {*}$source

# Instance,Terminal,Layer,X,Y,Voltage
set sum 0.0; set count 0; set worst 0.0; set at ""; set sram 0.0; set macros {}
set f [open $tmp.v]
gets $f
while { [gets $f line] >= 0 } {
    lassign [split $line ,] inst term layer x y v
    set drop [expr { abs($volts - $v) * 1e3 }]
    set sum [expr { $sum + $drop }]
    incr count
    if { $drop > $worst } { set worst $drop; set at "$x $y" }
    if { [string match "*!" $term] } {                                    ;# VDD!, VDDARRAY! and VSS!, the supply pins of the SRAMs
        dict set macros $inst 1
        set sram [expr { max($sram, $drop) }]
    }
}
close $f
# Layer, X, Y of one end, the same of the other, A
set most { Metal1 0.0 Metal4 0.0 via 0.0 }
set f [open $tmp.i]
gets $f
while { [gets $f line] >= 0 } {
    lassign [split $line ,] a - - b - - amps
    set kind [expr { $a eq $b ? $a : "via" }]
    dict set most $kind [expr { max([dict get $most $kind], abs($amps) * 1e3) }]
}
close $f
file delete {*}[glob $tmp.*]
if { [dict size $macros] != 4 } { error "voltages of [dict size $macros] SRAMs, not 4" }
puts [format "| %s | %s | %s | %.2f | %.2f at %s | %.2f | %.3f | %.3f | %.4f |" $name $net $feed [expr { $sum / $count }] $worst $at $sram [dict get $most Metal1] [dict get $most Metal4] [dict get $most via]]
