# Hold slack of the finished layout while the supply sinks behind the clock edge, for OpenSTA (the one that LibreLane brings along):
#
#   LAYOUT=.../runs/wokwi/final PDK=.../ihp-sg13cmos5l CORNER=fast DERATE=derate.tcl sta -exit -no_splash scripts/peak_hold.tcl
#
# SDF     writes the delays into this file, and nothing else happens.  CORNER=typ+ and fast+ are the libraries with a quarter more voltage, 1.5 and 1.65 V, which exist for the cells only.
# DERATE  from scripts/peak_hold.py.  Without it the slack has to be the one of LibreLane's report.      CORNER  fast or typ
# Prints the smallest hold slack in ns, the smallest one at an SRAM, and the path with the smallest hold slack.
set top  tt_um_cop4047_proto_emu
set libs $::env(PDK)/libs.ref
lassign [dict get { typ { typ_1p20V_25C typ_1p20V_25C } fast { fast_1p32V_m40C fast_1p32V_m55C }
                   typ+ { typ_1p50V_25C typ_1p20V_25C } fast+ { fast_1p65V_m40C fast_1p32V_m55C } } $::env(CORNER)] cells_at sram_at
read_liberty $libs/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_$cells_at.lib
read_liberty $libs/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_$sram_at.lib
read_verilog $::env(LAYOUT)/nl/$top.nl.v
link_design $top
read_sdc $::env(LAYOUT)/sdc/$top.sdc
read_spef $::env(LAYOUT)/spef/nom/$top.nom.spef
if { [info exists ::env(SDF)] } { write_sdf -digits 6 $::env(SDF); exit }
if { [info exists ::env(DERATE)] } {
    set f [open $::env(DERATE)]
    set commands [regexp -all -line {^set_timing_derate } [read $f]]
    close $f
    if { $commands == 0 } { error "$::env(DERATE) is empty: that would be the slack without any drop" }
    source $::env(DERATE)
}
proc smallest {args} {
    set paths [find_timing_paths -group_path_count 1 -sort_by_slack {*}$args]
    return [get_property [lindex $paths 0] slack]
}
set srams [get_pins -of_objects [get_cells -hierarchical -filter "ref_name==RM_IHPSG13_1P_64x16_c2"] -filter "direction==input"]
puts "RESULT hold [smallest -path_delay min] hold at an SRAM [smallest -path_delay min -to $srams]"
report_checks -path_delay min -format full_clock_expanded -digits 4
