# What scripts/peak_drop.py needs to know about the finished layout, for OpenROAD (the one that LibreLane brings along):
#
#   LAYOUT=.../runs/wokwi/final PDK=.../ihp-sg13cmos5l RECORD=build/record/ethernet.txt OUT=build/peak NET=VPWR openroad -exit -no_splash scripts/peak_drop.tcl      # and with NET=VGND
#
# CORNER=fast: 1.32 V and -40 C (the SRAMs -55 C) instead of 1.2 V and 25 C, with a RECORD from that corner.
# Writes into the directory OUT:
#   NET.sp     every resistance of the stripes, vias and rails of this net, with the supply at the top end of each stripe
#   NET.v      which node each supply pin of each cell is at, and its voltage with the average currents of the record, to compare the solver with
#   cells.txt  (with VPWR only) cell, kind, net at its output, slews there in ns; rec.pow and one.pow: W of each cell in the record, and if every net changed once in each clock
source [file join [file dirname [info script]] record.tcl]
set top   tt_um_cop4047_proto_emu
set libs  $::env(PDK)/libs.ref
set net   $::env(NET)
set out   $::env(OUT)
set corner [expr { [info exists ::env(CORNER)] ? $::env(CORNER) : "typ" }]
lassign [dict get { typ { 1.2 typ_1p20V_25C typ_1p20V_25C } fast { 1.32 fast_1p32V_m40C fast_1p32V_m55C } } $corner] volts cells_at sram_at
if { $net eq "VGND" } { set volts 0.0 }

read_db $::env(LAYOUT)/odb/$top.odb
read_states $libs/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_$cells_at.lib
read_liberty $libs/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_$sram_at.lib
read_sdc $::env(LAYOUT)/sdc/$top.sdc
read_spef $::env(LAYOUT)/spef/nom/$top.nom.spef
use_record

if { $net eq "VPWR" } {
    set cells [get_cells *]
    report_power -instances $cells -digits 9 > $out/rec.pow
    set f [open $out/cells.txt w]
    foreach cell $cells {
        foreach pin [get_pins -quiet -of_objects $cell -filter direction==output] {
            set driven [get_nets -quiet -of_objects $pin]
            if { ![llength $driven] || $driven eq "NULL" } { continue }
            puts $f "[get_full_name $cell] [get_property $cell ref_name] [get_name $driven] [get_property $pin slew_max_rise] [get_property $pin slew_max_fall]"
        }
    }
    close $f
    set_power_activity -global -activity 1 -duty 0.5
    report_power -instances $cells -digits 9 > $out/one.pow
    unset_power_activity -global
}

set f [open $out/$net.feed w]
foreach pin [[[ord::get_db_block] findBTerm $net] getBPins] {
    foreach box [$pin getBoxes] {
        set x [expr { ([$box xMin] + [$box xMax]) / 2 }]
        puts $f "[ord::dbu_to_microns $x],[expr { [ord::dbu_to_microns [$box yMax]] - 1 }],2,$volts"
    }
}
close $f
set_pdnsim_net_voltage -net $net -voltage $volts
analyze_power_grid -net $net -vsrc $out/$net.feed -voltage_file $out/$net.v
write_pg_spice -net $net -vsrc $out/$net.feed $out/$net.sp
file delete $out/$net.feed
