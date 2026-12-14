set base [file dirname [file normalize [info script]]]
set job [file normalize [pwd]]
if {[catch {
    if {[file dirname $job] ne $base || ![regexp {^b[0-9]+_[0-9]+$} [file tail $job]]} {error "Launch build.cmd in the unpacked folder"}
    set resume [expr {$argc==1 && [lindex $argv 0] eq "resume"}]
    if {!$resume && ([file exists proj] || [file exists out])} {error "Expected a fresh build directory"}
    if {![string match "2026.2*" [version -short]]} {error "Use Vivado 2026.2 for this project"}
    if {![llength [get_parts -quiet xc7z010clg400-1]]} {error "Install Zynq-7000 device support"}
    set inputs {ad9226_sdr_core.v rx_monitor.v zoom_ddc.v rx_dds.v ebaz4205.xdc}
    if {$resume} {
        if {[file exists out] || ![file isfile proj/ebaz_sdr_ddc.xpr]} {error "Expected a failed pre-route job"}
        foreach filename $inputs {
            set f [open [file join $base src $filename] r]
            set original [read $f]
            close $f
            set f [open [file join $job $filename] r]
            set staged [read $f]
            close $f
            if {$staged ne $original} {error "Changed input $filename. Start a fresh build."}
        }
        open_project ./proj/ebaz_sdr_ddc.xpr
        set failed [glob -nocomplain ./proj/ebaz_sdr_ddc.runs/design_1_*_synth_1/.vivado.error.rst]
        if {![llength $failed]} {error "No failed IP synthesis found"}
        foreach marker $failed {
            set iprun [file tail [file dirname $marker]]
            if {[llength [get_runs -quiet $iprun]]!=1} {error "Missing run $iprun"}
            puts "Retrying $iprun"
            reset_run $iprun
            launch_runs $iprun -jobs 1
            wait_on_run $iprun
            if {![string match "*Complete*" [get_property STATUS [get_runs $iprun]]]} {error "Retry failed $iprun"}
        }
        set jobs 1
        source -encoding utf-8 [file join $base src implement.tcl]
    } else {
        foreach filename [concat $inputs {build_ddc.tcl implement.tcl}] {
            file copy [file join $base src $filename] [file join $job $filename]
        }
        source -encoding utf-8 [file join $job build_ddc.tcl]
    }
    cd [file join $job out]
    foreach f {ad9226_v41.bit ad9226_v41.hwh timing.rpt adc_timing.rpt utilization.rpt route.rpt cdc.rpt} {
        if {![file isfile $f] || [file size $f] < 1} {error "Missing or empty: $f"}
    }
    report_methodology -file methodology.rpt
    report_drc -file drc.rpt
    report_bus_skew -file skew.rpt
    set fd [open SUCCESS.txt w]
    puts $fd "Vivado [version -short], xc7z010clg400-1, WNS=$wns ns, WHS=$whs ns"
    puts $fd "Review timing, warnings and CDC reports before hardware testing."
    close $fd
    puts "Build complete: [pwd]"
} reason]} {
    puts stderr "BUILD FAILED: $reason"
    puts stderr $::errorInfo
    exit 1
}
exit 0
