set base [file dirname [file normalize [info script]]]
set job [file normalize [pwd]]
if {[catch {
    if {[file dirname $job] ne $base || ![regexp {^b[0-9]+_[0-9]+$} [file tail $job]]} {error "Launch build.cmd in the unpacked folder"}
    if {[file exists proj] || [file exists out]} {error "Expected a fresh build directory"}
    if {![string match "2026.2*" [version -short]]} {error "Use Vivado 2026.2 for this project"}
    if {![llength [get_parts -quiet xc7z010clg400-1]]} {error "Install Zynq-7000 device support"}
    foreach filename {ad9226_sdr_core.v rx_monitor.v zoom_ddc.v rx_dds.v ebaz4205.xdc build_ddc.tcl} {
        file copy [file join $base src $filename] [file join $job $filename]
    }
    source -encoding utf-8 [file join $job build_ddc.tcl]
    cd [file join $job out]
    foreach f {ad9226_v4.bit ad9226_v4.hwh timing.rpt adc_timing.rpt utilization.rpt route.rpt cdc.rpt} {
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
