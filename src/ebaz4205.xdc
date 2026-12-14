# Ethernet PHY 25MHz Clock & MII
set_property -dict { PACKAGE_PIN U18 IOSTANDARD LVCMOS33 } [get_ports {CLK25M}]
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports {ENET0_GMII_RX_CLK_0}]
set_property -dict { PACKAGE_PIN U15 IOSTANDARD LVCMOS33 } [get_ports {ENET0_GMII_TX_CLK_0}]
set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets {ENET0_GMII_TX_CLK_0_IBUF}]

set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 } [get_ports {enet0_rxd[0]}]
set_property -dict { PACKAGE_PIN V16 IOSTANDARD LVCMOS33 } [get_ports {enet0_rxd[1]}]
set_property -dict { PACKAGE_PIN V17 IOSTANDARD LVCMOS33 } [get_ports {enet0_rxd[2]}]
set_property -dict { PACKAGE_PIN Y17 IOSTANDARD LVCMOS33 } [get_ports {enet0_rxd[3]}]
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 } [get_ports {ENET0_GMII_RX_DV_0}]

set_property -dict { PACKAGE_PIN W18 IOSTANDARD LVCMOS33 } [get_ports {enet0_txd[0]}]
set_property -dict { PACKAGE_PIN Y18 IOSTANDARD LVCMOS33 } [get_ports {enet0_txd[1]}]
set_property -dict { PACKAGE_PIN V18 IOSTANDARD LVCMOS33 } [get_ports {enet0_txd[2]}]
set_property -dict { PACKAGE_PIN Y19 IOSTANDARD LVCMOS33 } [get_ports {enet0_txd[3]}]
set_property -dict { PACKAGE_PIN W19 IOSTANDARD LVCMOS33 } [get_ports {ENET0_GMII_TX_EN_0[0]}]

set_property -dict { PACKAGE_PIN W15 IOSTANDARD LVCMOS33 } [get_ports {MDIO_ETHERNET_0_1_mdc}]
set_property -dict { PACKAGE_PIN Y14 IOSTANDARD LVCMOS33 } [get_ports {MDIO_ETHERNET_0_1_mdio_io}]

# Green LED heartbeat
set_property -dict { PACKAGE_PIN W13 IOSTANDARD LVCMOS33 } [get_ports {led_heartbeat}]

# AD9226 on black extension board P5
set_property -dict { PACKAGE_PIN M19 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[0]}]
set_property -dict { PACKAGE_PIN M17 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[1]}]
set_property -dict { PACKAGE_PIN P18 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[2]}]
set_property -dict { PACKAGE_PIN P20 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[3]}]
set_property -dict { PACKAGE_PIN N17 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[4]}]
set_property -dict { PACKAGE_PIN R19 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[5]}]
set_property -dict { PACKAGE_PIN R18 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[6]}]
set_property -dict { PACKAGE_PIN T20 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[7]}]
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[8]}]
set_property -dict { PACKAGE_PIN T19 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[9]}]
set_property -dict { PACKAGE_PIN U20 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[10]}]
set_property -dict { PACKAGE_PIN U19 IOSTANDARD LVCMOS33 } [get_ports {adc_data_in[11]}]
set_property -dict { PACKAGE_PIN N20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {adc_clk_out}]
set_property -dict { PACKAGE_PIN V20 IOSTANDARD LVCMOS33 } [get_ports {adc_otr_in}]

# AD9226 switching specifications, tOD = 3.5..7 ns.
# Assumed total clock + data flight time 0..2.5 ns including connectors.
# Verify this budget on the actual jumper harness before hardware signoff.
create_generated_clock -name adc_forward -source [get_pins -hier -filter {NAME =~ */u_oddr_clk/C}] -divide_by 1 [get_ports adc_clk_out]
set_input_delay -clock adc_forward -min 3.500 [get_ports {adc_data_in[*] adc_otr_in}]
set_input_delay -clock adc_forward -max 9.500 [get_ports {adc_data_in[*] adc_otr_in}]

# IP101G-DS-R01 section 7.4 MII 100M. Assumptions to verify on the
# fitted PHY: RX clock/data skew within +/-1 ns, TX round trip 0..2 ns.
# RX tCO 20..26 ns. TX setup 10 ns, hold 0 ns. Clock goes PHY -> FPGA.
create_clock -name mii_rx -period 40.000 [get_ports ENET0_GMII_RX_CLK_0]
create_clock -name mii_tx -period 40.000 [get_ports ENET0_GMII_TX_CLK_0]
set_input_delay -clock mii_rx -min 19.000 [get_ports {enet0_rxd[*] ENET0_GMII_RX_DV_0}]
set_input_delay -clock mii_rx -max 27.000 [get_ports {enet0_rxd[*] ENET0_GMII_RX_DV_0}]
set_output_delay -clock mii_tx -min 0.000 [get_ports {enet0_txd[*] ENET0_GMII_TX_EN_0[*]}]
set_output_delay -clock mii_tx -max 12.000 [get_ports {enet0_txd[*] ENET0_GMII_TX_EN_0[*]}]
# The heartbeat drives a standalone LED, with no external sampling clock.
set_false_path -to [get_ports led_heartbeat]
