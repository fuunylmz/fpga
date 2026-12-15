# Common route, constraint checks and bitstream export for fresh and resumed jobs.
if {![info exists jobs]} {set jobs 4}
launch_runs impl_1 -to_step route_design -jobs $jobs
wait_on_run impl_1

set status [get_property STATUS [get_runs impl_1]]
puts "=== IMPL STATUS: $status ==="
if {[string first "Complete" $status] == -1} {
    error "Implementation failed: $status"
}

file mkdir ./out
set hwh [lindex [glob -nocomplain ./proj/ebaz_sdr_ddc.gen/sources_1/bd/design_1/hw_handoff/*.hwh ./proj/ebaz_sdr_ddc.srcs/sources_1/bd/design_1/hw_handoff/*.hwh] 0]
if {$hwh eq ""} {error "Missing HWH"}
set hwh [file normalize $hwh]
close_project
cd ./out
# GPIO data is programmed before a separate trigger and held until S2MM completion.
# Constrain only the first synchronizer stage; do not relax CIC or FIR paths.
open_checkpoint ../proj/ebaz_sdr_ddc.runs/impl_1/design_1_wrapper_routed.dcp
set ep [get_cells -hier -regexp {.*sdr_core_0/inst/(spectrum/)?(ctrl_s1|pinc_s1|cfg_meta|phase_meta)_reg\[[0-9]+\]}]
puts "MAILBOX cells=[llength $ep]"
foreach stage {ctrl_s1 pinc_s1 cfg_meta phase_meta} {
    if {![llength [get_cells -hier -filter "NAME =~ */${stage}_reg*"]]} {error "Missing mailbox $stage"}
}
if {[llength $ep]<100 || [llength $ep]>128} {error "Unexpected number of inputs"}
set_max_delay -datapath_only 8.0 -from [get_clocks clk_fpga_0] -to $ep
# Limit the mailbox crossing paths without disabling datapath timing.
set adc_clock [get_clocks -of_objects [get_pins -hier -filter {NAME =~ */u_oddr_clk/C}]]
set bus_clock [get_clocks clk_fpga_0]
if {[llength $adc_clock]!=1 || [llength $bus_clock]!=1} {error "Clock topology mismatch"}
set mon_sync [get_cells -hier -regexp {.*sdr_core_0/inst/monitor/(req_meta|done_meta)_reg}]
set mon_words [get_cells -hier -regexp {.*sdr_core_0/inst/monitor/held_bank_reg\[[0-9]+\]}]
puts "Monitor synchronizers=[llength $mon_sync] snapshot FFs=[llength $mon_words]"
if {[llength $mon_sync]!=2 || [llength $mon_words]<640} {error "Check monitor CDC endpoints"}
set_max_delay -datapath_only 8.0 -from [concat $bus_clock $adc_clock] -to $mon_sync
set_max_delay -datapath_only 8.0 -from $mon_words -to $bus_clock

set toggles [get_cells -hier -regexp {.*sdr_core_0/inst/(ack_meta|push_meta)_reg}]
set held [get_cells -hier -regexp {.*sdr_core_0/inst/held_status_reg\[[0-9]+\]}]
if {[llength $toggles]!=2 || [llength $held]<60} {error "Check status CDC endpoints"}
set_max_delay -datapath_only 8.0 -from [concat $bus_clock $adc_clock] -to $toggles
set_max_delay -datapath_only 8.0 -from $held -to [get_clocks clk_fpga_0]
phys_opt_design -directive AggressiveExplore
set adc_inputs [get_ports {adc_data_in[*] adc_otr_in}]
if {[llength $adc_inputs]!=13 || ![llength [get_clocks adc_forward]]} {error "ADC constraints missing"}
foreach port $adc_inputs {
    foreach kind {min max} {
        set path [get_timing_paths -from $port -delay_type $kind -max_paths 1]
        if {![llength $path] || [get_property SLACK $path]<0} {error "ADC timing failed $port $kind"}
    }
}
report_timing -from $adc_inputs -delay_type min_max -max_paths 26 -file adc_timing.rpt
report_methodology -file postroute_methodology.rpt
report_clock_interaction -file clock_interaction.rpt
report_utilization -hierarchical -file hierarchy.rpt
check_timing -verbose -file check_timing.rpt
foreach c {mii_rx mii_tx} {
    if {[llength [get_clocks -quiet $c]]!=1} {error "Missing $c"}
}
report_timing_summary -report_unconstrained -file timing.rpt
report_route_status -file route.rpt
set wns [get_property SLACK [get_timing_paths -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
puts "FINAL wns=$wns whs=$whs"
if {![string is double -strict $wns] || ![string is double -strict $whs] || $wns<0 || $whs<0} {error "timing failed"}
write_bitstream -force ad9226_v42.bit
report_utilization -file utilization.rpt
file copy -force $hwh ./ad9226_v42.hwh
report_cdc -details -file cdc.rpt
