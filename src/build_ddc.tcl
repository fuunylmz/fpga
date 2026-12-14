create_project -force ebaz_sdr_ddc ./proj -part xc7z010clg400-1
add_files -norecurse ./rx_dds.v
add_files -norecurse ./zoom_ddc.v
add_files -norecurse ./rx_monitor.v
add_files -norecurse ./ad9226_sdr_core.v
add_files -fileset constrs_1 -norecurse ./ebaz4205.xdc

create_bd_design "design_1"

set ps7 [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:processing_system7:*] 0] ps7]
set_property -dict [list \
    CONFIG.PCW_CRYSTAL_PERIPHERAL_FREQMHZ {33.333333} \
    CONFIG.PCW_ENET0_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_ENET0_ENET0_IO {EMIO} \
    CONFIG.PCW_ENET0_GRP_MDIO_ENABLE {1} \
    CONFIG.PCW_ENET0_GRP_MDIO_IO {EMIO} \
    CONFIG.PCW_SD0_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_SD0_SD0_IO {MIO 40 .. 45} \
    CONFIG.PCW_UART1_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_UART1_UART1_IO {MIO 24 .. 25} \
    CONFIG.PCW_USE_S_AXI_HP1 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_EN_CLK0_PORT {1} \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
    CONFIG.PCW_EN_CLK2_PORT {1} \
    CONFIG.PCW_FPGA2_PERIPHERAL_FREQMHZ {25} \
    CONFIG.PCW_UIPARAM_DDR_BUS_WIDTH {16 Bit} \
    CONFIG.PCW_UIPARAM_DDR_PARTNO {MT41K128M16 JT-125} \
] $ps7

set clkwiz [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:clk_wiz:*] 0] clk_wiz_0]
set_property -dict [list \
    CONFIG.PRIM_SOURCE {No_buffer} \
    CONFIG.PRIM_IN_FREQ {100.000} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {64.000} \
    CONFIG.USE_LOCKED {true} \
    CONFIG.USE_RESET {false} \
] $clkwiz

set rst100 [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:proc_sys_reset:*] 0] rst_100m]
set rst64  [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:proc_sys_reset:*] 0] rst_64m]

# Channel A: Wideband snapshot DMA
set dma [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_dma:*] 0] axi_dma_0]
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_include_mm2s {0} \
    CONFIG.c_include_s2mm {1} \
    CONFIG.c_s2mm_burst_size {64} \
    CONFIG.c_sg_length_width {23} \
] $dma

set fifo_wb [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axis_data_fifo:*] 0] axis_fifo_wb]
set_property -dict [list \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.TDATA_NUM_BYTES {4} \
    CONFIG.HAS_TLAST {1} \
] $fifo_wb

# Channel C: Zoom FFT DMA
set zdma [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_dma:*] 0] zoom_dma]
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_include_mm2s {0} \
    CONFIG.c_include_s2mm {1} \
    CONFIG.c_s2mm_burst_size {64} \
    CONFIG.c_sg_length_width {23} \
] $zdma

set fifo_zoom [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axis_data_fifo:*] 0] axis_fifo_zoom]
set_property -dict [list \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.FIFO_DEPTH {4096} \
    CONFIG.TDATA_NUM_BYTES {4} \
    CONFIG.HAS_TLAST {1} \
] $fifo_zoom

set zctrl [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_gpio:*] 0] zoom_ctrl]
set_property -dict [list CONFIG.C_IS_DUAL {1} CONFIG.C_ALL_OUTPUTS {1} CONFIG.C_ALL_OUTPUTS_2 {1} CONFIG.C_GPIO_WIDTH {32} CONFIG.C_GPIO2_WIDTH {32}] $zctrl

# Channel B: Continuous DDC I/Q async CDC FIFO -> AXI4-Stream MM-S RX FIFO (4096 words = 65ms buffer)
set fifo_iq_cdc [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axis_data_fifo:*] 0] axis_fifo_iq]
set_property -dict [list \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.TDATA_NUM_BYTES {4} \
    CONFIG.HAS_TLAST {1} \
] $fifo_iq_cdc

set iq_fifo [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_fifo_mm_s:*] 0] axi_fifo_iq]
set_property -dict [list \
    CONFIG.C_DATA_INTERFACE_TYPE {0} \
    CONFIG.C_USE_TX_DATA {0} \
    CONFIG.C_USE_TX_CTRL {0} \
    CONFIG.C_USE_RX_DATA {1} \
    CONFIG.C_RX_FIFO_DEPTH {4096} \
    CONFIG.C_RX_FIFO_PF_THRESHOLD {3500} \
    CONFIG.C_RX_FIFO_PE_THRESHOLD {64} \
] $iq_fifo

# GPIO 0: wideband control + live_sample (compatible with existing scripts)
set gpio0 [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_gpio:*] 0] axi_gpio_0]
set_property -dict [list \
    CONFIG.C_IS_DUAL {1} \
    CONFIG.C_ALL_OUTPUTS {1} \
    CONFIG.C_ALL_INPUTS_2 {1} \
] $gpio0

# GPIO 1: DDC NCO phase_inc (ch1 out) + iq_status (ch2 in)
set gpio1 [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_gpio:*] 0] axi_gpio_1]
set_property -dict [list \
    CONFIG.C_IS_DUAL {1} \
    CONFIG.C_ALL_OUTPUTS {1} \
    CONFIG.C_ALL_INPUTS_2 {1} \
] $gpio1

# Dedicated telemetry mailbox. HWH resolves its address, never guess it.
set monitor [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:axi_gpio:*] 0] rx_stats]
set_property -dict [list CONFIG.C_IS_DUAL {1} CONFIG.C_GPIO_WIDTH {32} CONFIG.C_GPIO2_WIDTH {32} CONFIG.C_ALL_OUTPUTS {1} CONFIG.C_ALL_INPUTS_2 {1}] $monitor

set sdr [create_bd_cell -type module -reference ad9226_sdr_core sdr_core_0]
connect_bd_net [get_bd_pins ps7/FCLK_CLK0] [get_bd_pins sdr_core_0/bus_clk]

# Ethernet MII glue
set c0 [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:xlconstant:*] 0] const_0]
set_property -dict [list CONFIG.CONST_WIDTH {4} CONFIG.CONST_VAL {0}] $c0
set concat_rx [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:xlconcat:*] 0] concat_rxd]
set_property -dict [list CONFIG.NUM_PORTS {2} CONFIG.IN0_WIDTH {4} CONFIG.IN1_WIDTH {4}] $concat_rx
set slice_tx [create_bd_cell -type ip -vlnv [lindex [get_ipdefs xilinx.com:ip:xlslice:*] 0] slice_txd]
set_property -dict [list CONFIG.DIN_WIDTH {8} CONFIG.DIN_FROM {3} CONFIG.DIN_TO {0} CONFIG.DOUT_WIDTH {4}] $slice_tx

create_bd_port -dir O CLK25M
create_bd_port -dir I ENET0_GMII_RX_CLK_0
create_bd_port -dir I ENET0_GMII_TX_CLK_0
create_bd_port -dir I ENET0_GMII_RX_DV_0
create_bd_port -dir O -from 0 -to 0 ENET0_GMII_TX_EN_0
create_bd_port -dir I -from 3 -to 0 enet0_rxd
create_bd_port -dir O -from 3 -to 0 enet0_txd
make_bd_intf_pins_external [get_bd_intf_pins ps7/MDIO_ETHERNET_0]
set mdio_port [lindex [get_bd_intf_ports MDIO_ETHERNET_0*] 0]
set_property name MDIO_ETHERNET_0_1 $mdio_port

create_bd_port -dir I -from 11 -to 0 adc_data_in
create_bd_port -dir I adc_otr_in
create_bd_port -dir O adc_clk_out
create_bd_port -dir O led_heartbeat

# Clocks & Resets
connect_bd_net [get_bd_pins ps7/FCLK_CLK0] [get_bd_pins clk_wiz_0/clk_in1] [get_bd_pins rst_100m/slowest_sync_clk] \
               [get_bd_pins ps7/M_AXI_GP0_ACLK] [get_bd_pins ps7/S_AXI_HP0_ACLK] \
               [get_bd_pins axi_dma_0/s_axi_lite_aclk] [get_bd_pins axi_dma_0/m_axi_s2mm_aclk] \
               [get_bd_pins axis_fifo_wb/m_axis_aclk] [get_bd_pins axis_fifo_iq/m_axis_aclk] \
               [get_bd_pins axi_fifo_iq/s_axi_aclk] \
               [get_bd_pins axi_gpio_0/s_axi_aclk] [get_bd_pins axi_gpio_1/s_axi_aclk]
connect_bd_net [get_bd_pins ps7/FCLK_CLK2] [get_bd_ports CLK25M]
connect_bd_net [get_bd_pins ps7/FCLK_RESET0_N] [get_bd_pins rst_100m/ext_reset_in] [get_bd_pins rst_64m/ext_reset_in]
connect_bd_net [get_bd_pins clk_wiz_0/clk_out1] [get_bd_pins rst_64m/slowest_sync_clk] [get_bd_pins sdr_core_0/adc_clk] \
               [get_bd_pins axis_fifo_wb/s_axis_aclk] [get_bd_pins axis_fifo_iq/s_axis_aclk]
connect_bd_net [get_bd_pins clk_wiz_0/locked] [get_bd_pins rst_64m/dcm_locked]
connect_bd_net [get_bd_pins rst_64m/peripheral_aresetn] [get_bd_pins sdr_core_0/rstn] \
               [get_bd_pins axis_fifo_wb/s_axis_aresetn] [get_bd_pins axis_fifo_iq/s_axis_aresetn]
connect_bd_net [get_bd_pins rst_100m/peripheral_aresetn] [get_bd_pins axi_dma_0/axi_resetn] \
               [get_bd_pins axi_fifo_iq/s_axi_aresetn] \
               [get_bd_pins axi_gpio_0/s_axi_aresetn] [get_bd_pins axi_gpio_1/s_axi_aresetn]

connect_bd_net [get_bd_pins ps7/FCLK_CLK0] [get_bd_pins zoom_dma/s_axi_lite_aclk] [get_bd_pins zoom_dma/m_axi_s2mm_aclk] [get_bd_pins ps7/S_AXI_HP1_ACLK] [get_bd_pins zoom_ctrl/s_axi_aclk] [get_bd_pins axis_fifo_zoom/m_axis_aclk]
connect_bd_net [get_bd_pins clk_wiz_0/clk_out1] [get_bd_pins axis_fifo_zoom/s_axis_aclk]
connect_bd_net [get_bd_pins rst_64m/peripheral_aresetn] [get_bd_pins axis_fifo_zoom/s_axis_aresetn]
connect_bd_net [get_bd_pins rst_100m/peripheral_aresetn] [get_bd_pins zoom_dma/axi_resetn] [get_bd_pins zoom_ctrl/s_axi_aresetn]
connect_bd_net [get_bd_pins zoom_ctrl/gpio_io_o] [get_bd_pins sdr_core_0/zoom_phase_in]
connect_bd_net [get_bd_pins zoom_ctrl/gpio2_io_o] [get_bd_pins sdr_core_0/zoom_config_in]
connect_bd_intf_net [get_bd_intf_pins sdr_core_0/m_zoom_axis] [get_bd_intf_pins axis_fifo_zoom/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins axis_fifo_zoom/M_AXIS] [get_bd_intf_pins zoom_dma/S_AXIS_S2MM]

# Ethernet MII connections
connect_bd_net [get_bd_ports ENET0_GMII_RX_CLK_0] [get_bd_pins ps7/ENET0_GMII_RX_CLK]
connect_bd_net [get_bd_ports ENET0_GMII_TX_CLK_0] [get_bd_pins ps7/ENET0_GMII_TX_CLK]
connect_bd_net [get_bd_ports ENET0_GMII_RX_DV_0]  [get_bd_pins ps7/ENET0_GMII_RX_DV]
connect_bd_net [get_bd_ports enet0_rxd]           [get_bd_pins concat_rxd/In0]
connect_bd_net [get_bd_pins const_0/dout]         [get_bd_pins concat_rxd/In1]
connect_bd_net [get_bd_pins concat_rxd/dout]      [get_bd_pins ps7/ENET0_GMII_RXD]
connect_bd_net [get_bd_pins ps7/ENET0_GMII_TXD]   [get_bd_pins slice_txd/Din]
connect_bd_net [get_bd_pins slice_txd/Dout]       [get_bd_ports enet0_txd]
connect_bd_net [get_bd_pins ps7/ENET0_GMII_TX_EN] [get_bd_ports ENET0_GMII_TX_EN_0]

# SDR core connections
connect_bd_net [get_bd_pins ps7/FCLK_CLK0] [get_bd_pins rx_stats/s_axi_aclk]
connect_bd_net [get_bd_pins rst_100m/peripheral_aresetn] [get_bd_pins rx_stats/s_axi_aresetn]
connect_bd_net [get_bd_pins rx_stats/gpio_io_o] [get_bd_pins sdr_core_0/mon_cmd]
connect_bd_net [get_bd_pins sdr_core_0/mon_data] [get_bd_pins rx_stats/gpio2_io_i]
connect_bd_net [get_bd_ports adc_data_in]   [get_bd_pins sdr_core_0/adc_data_in]
connect_bd_net [get_bd_ports adc_otr_in]    [get_bd_pins sdr_core_0/adc_otr_in]
connect_bd_net [get_bd_ports adc_clk_out]   [get_bd_pins sdr_core_0/adc_clk_out]
connect_bd_net [get_bd_ports led_heartbeat] [get_bd_pins sdr_core_0/led_heartbeat]

connect_bd_net [get_bd_pins axi_gpio_0/gpio_io_o] [get_bd_pins sdr_core_0/ctrl_in]
connect_bd_net [get_bd_pins sdr_core_0/live_sample] [get_bd_pins axi_gpio_0/gpio2_io_i]
connect_bd_net [get_bd_pins axi_gpio_1/gpio_io_o] [get_bd_pins sdr_core_0/phase_inc_in]
connect_bd_net [get_bd_pins sdr_core_0/iq_status] [get_bd_pins axi_gpio_1/gpio2_io_i]

connect_bd_intf_net [get_bd_intf_pins sdr_core_0/m_axis]      [get_bd_intf_pins axis_fifo_wb/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins axis_fifo_wb/M_AXIS]    [get_bd_intf_pins axi_dma_0/S_AXIS_S2MM]

connect_bd_intf_net [get_bd_intf_pins sdr_core_0/m_iq_axis]   [get_bd_intf_pins axis_fifo_iq/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins axis_fifo_iq/M_AXIS]    [get_bd_intf_pins axi_fifo_iq/AXI_STR_RXD]

# AXI Automation
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 -config {make_external "FIXED_IO, DDR" Master "Disable" Slave "Disable"} $ps7
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/axi_dma_0/S_AXI_LITE} intc_ip {New AXI Interconnect} master_apm {0}} [get_bd_intf_pins axi_dma_0/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/axi_gpio_0/S_AXI} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_gpio_0/S_AXI]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/axi_gpio_1/S_AXI} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_gpio_1/S_AXI]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/rx_stats/S_AXI} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins rx_stats/S_AXI]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/axi_fifo_iq/S_AXI} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins axi_fifo_iq/S_AXI]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/axi_dma_0/M_AXI_S2MM} Slave {/ps7/S_AXI_HP0} intc_ip {New AXI SmartConnect} master_apm {0}} [get_bd_intf_pins ps7/S_AXI_HP0]

apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/zoom_dma/S_AXI_LITE} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins zoom_dma/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/ps7/M_AXI_GP0} Slave {/zoom_ctrl/S_AXI} intc_ip {Auto} master_apm {0}} [get_bd_intf_pins zoom_ctrl/S_AXI]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config {Clk_master {/ps7/FCLK_CLK0 (100 MHz)} Clk_slave {/ps7/FCLK_CLK0 (100 MHz)} Clk_xbar {/ps7/FCLK_CLK0 (100 MHz)} Master {/zoom_dma/M_AXI_S2MM} Slave {/ps7/S_AXI_HP1} intc_ip {New AXI SmartConnect} master_apm {0}} [get_bd_intf_pins ps7/S_AXI_HP1]
validate_bd_design
save_bd_design

puts "=== ADDRESS MAP ==="
foreach seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces ps7/Data]] {
    puts "  $seg -> [get_property OFFSET $seg] ([get_property RANGE $seg])"
}

make_wrapper -files [get_files ./proj/ebaz_sdr_ddc.srcs/sources_1/bd/design_1/design_1.bd] -top
add_files -norecurse ./proj/ebaz_sdr_ddc.gen/sources_1/bd/design_1/hdl/design_1_wrapper.v
set_property top design_1_wrapper [current_fileset]

launch_runs impl_1 -to_step route_design -jobs 4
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
write_bitstream -force ad9226_v4.bit
report_utilization -file utilization.rpt
file copy -force $hwh ./ad9226_v4.hwh
report_cdc -details -file cdc.rpt
