# sta.tcl - post-synthesis static timing analysis of NTX at 2.0 GHz (E2).
#   Inputs (environment): ASAP7, NETLIST (prepared by prep_sta_netlist.py), BBDIR (SRAM black boxes).
#   Constraints: 0.50 ns clock, 50 ps setup / 20 ps hold uncertainty, 0.10 / 0.05 ns I/O delay,
#   wire RC of ASAP7 M2-M3. repair_design fixes slew and fanout; repair_timing is repeated until
#   the worst slack stops improving (at most 10 passes).
set LIB $env(ASAP7)/asap7sc7p5t_28
read_lef $LIB/techlef_misc/asap7_tech_1x_201209.lef
read_lef $LIB/LEF/asap7sc7p5t_28_R_1x_220121a.lef
read_lef $LIB/LEF/asap7sc7p5t_28_L_1x_220121a.lef
read_lef $LIB/LEF/asap7sc7p5t_28_SL_1x_220121a.lef
read_liberty $LIB/LIB/NLDM/asap7sc7p5t_FULL_RVT_TT_merged.lib
foreach f {rx_pkt_sram cmd_sram cc_wrcur_sram cxl_rxq_sram} { read_verilog $env(BBDIR)/${f}_bb.v }
read_verilog $env(NETLIST)
link_design ntx_top

set_cmd_units -time ns
create_clock -name core_clk -period 0.500 [get_ports clk]
set_clock_uncertainty -setup 0.05 [get_clocks core_clk]
set_clock_uncertainty -hold  0.02 [get_clocks core_clk]
set_input_delay  -clock core_clk -max 0.10 [all_inputs]
set_input_delay  -clock core_clk -min 0.05 [all_inputs]
set_output_delay -clock core_clk -max 0.10 [all_outputs]
set_output_delay -clock core_clk -min 0.05 [all_outputs]
set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports {cq_in_valid cq_in_data cq_in_last}]
set_wire_rc -resistance 0.0025 -capacitance 0.00016

repair_design
repair_timing -setup
set w [sta::worst_slack -max]
puts [format "repair pass 1  WNS %.4f ns  TNS %.2f ns" $w [sta::total_negative_slack -max]]
for {set i 2} {$i <= 10} {incr i} {
    repair_timing -setup
    set w2 [sta::worst_slack -max]
    puts [format "repair pass %d  WNS %.4f ns  TNS %.2f ns" $i $w2 [sta::total_negative_slack -max]]
    if {$w2 <= $w + 0.0002} { break }
    set w $w2
}
puts [format "SETUP WNS %.4f ns  TNS %.2f ns" [sta::worst_slack -max] [sta::total_negative_slack -max]]
puts [format "HOLD  WNS %.4f ns" [sta::worst_slack -min]]
report_design_area
report_checks -path_delay max -digits 4 -format summary -group_path_count 10
exit
