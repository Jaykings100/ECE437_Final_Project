############################################################################
# cmv300_lvds.xdc - CMV300 LVDS pairs on Bank 34 (2.5 V, LVDS_25)
# Included by vivado/build.tcl when building the LVDS variant (--lvds).
############################################################################

# MC1-19 / MC1-21
set_property PACKAGE_PIN R6 [get_ports {CVM300_Out1_P}]
set_property PACKAGE_PIN T6 [get_ports {CVM300_Out1_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out1_P CVM300_Out1_N}]

# MC1-15 / MC1-17
set_property PACKAGE_PIN W9 [get_ports {CVM300_Out2_P}]
set_property PACKAGE_PIN Y9 [get_ports {CVM300_Out2_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out2_P CVM300_Out2_N}]

# MC1-31 / MC1-33
set_property PACKAGE_PIN AA5 [get_ports {CVM300_Out3_P}]
set_property PACKAGE_PIN AB5 [get_ports {CVM300_Out3_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out3_P CVM300_Out3_N}]

# MC1-27 / MC1-29
set_property PACKAGE_PIN T5 [get_ports {CVM300_Out4_P}]
set_property PACKAGE_PIN U5 [get_ports {CVM300_Out4_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out4_P CVM300_Out4_N}]

# MC1-23 / MC1-25
set_property PACKAGE_PIN U6 [get_ports {CVM300_Out_ctrl_P}]
set_property PACKAGE_PIN V5 [get_ports {CVM300_Out_ctrl_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out_ctrl_P CVM300_Out_ctrl_N}]

# MC1-32 / MC1-34 (MRCC clock-capable pair in Bank 34)
set_property PACKAGE_PIN R4 [get_ports {CVM300_Out_clk_P}]
set_property PACKAGE_PIN T4 [get_ports {CVM300_Out_clk_N}]
set_property IOSTANDARD LVDS_25 [get_ports {CVM300_Out_clk_P CVM300_Out_clk_N}]

# 240 MHz DDR bit clock (480 Mbit/s per lane at 40 MHz CLK_IN, 4.167 ns period)
create_clock -name clk_lvds -period 4.167 [get_ports CVM300_Out_clk_P]
set_clock_groups -asynchronous -group [get_clocks -include_generated_clocks sys_clk] \
                               -group [get_clocks {mmcm0_clk0 okUH0}] \
                               -group [get_clocks -include_generated_clocks clk_lvds]
