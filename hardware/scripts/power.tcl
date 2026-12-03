# power.tcl - NTX logic power from a gate-level VCD (E3).
#   Inputs (environment): ASAP7, NETLIST (prepared by prep_sta_netlist.py), BBDIR (SRAM black boxes),
#   POWER_VCD (window recorded by the gate-level simulation), PWR_SCOPE (DUT scope in the VCD).
#   The VCD is recorded with the 10 ns testbench clock, so switching activity is annotated at that
#   period and dynamic power is scaled by 20 to the 0.5 ns (2.0 GHz) clock; leakage is not scaled.
#   ASAP7 RVT TT cells, wire RC of ASAP7 M2-M3, pre-layout (no clock tree), SRAM macros excluded.
#   Cells are grouped as in E1: RX (u_rx*), command queues (g_cmdq*) and TX (the rest).
set LIB $env(ASAP7)/asap7sc7p5t_28
read_lef $LIB/techlef_misc/asap7_tech_1x_201209.lef
foreach f {R L SL} { read_lef $LIB/LEF/asap7sc7p5t_28_${f}_1x_220121a.lef }
read_liberty $LIB/LIB/NLDM/asap7sc7p5t_FULL_RVT_TT_merged.lib
foreach f {rx_pkt_sram cmd_sram cc_wrcur_sram cxl_rxq_sram} { read_verilog $env(BBDIR)/${f}_bb.v }
read_verilog $env(NETLIST)
link_design ntx_top
set_wire_rc -resistance 0.0025 -capacitance 0.00016

set fscale 20
create_clock -name core_clk -period 10000 [get_ports clk]
puts "read_vcd -scope $env(PWR_SCOPE) $env(POWER_VCD)"
read_vcd -scope $env(PWR_SCOPE) $env(POWER_VCD)

puts "==== design total (testbench clock, unscaled) ===="
report_power -digits 6

set corner [sta::cmd_corner]
array set gi {} ; array set gs {} ; array set gl {} ; array set gn {}
foreach c [get_cells -hierarchical *] {
  set parts [split [get_full_name $c] /]
  if {[llength $parts] > 1} { set g [lindex $parts 0] } else { set g "(top)" }
  regsub {\[[0-9]+\]} $g {[*]} g
  if {[catch {set p [::sta::instance_power $c $corner]}]} { continue }
  lassign $p pi ps pl
  if {![info exists gi($g)]} { set gi($g) 0.0; set gs($g) 0.0; set gl($g) 0.0; set gn($g) 0 }
  set gi($g) [expr {$gi($g)+$pi}]; set gs($g) [expr {$gs($g)+$ps}]; set gl($g) [expr {$gl($g)+$pl}]
  incr gn($g)
}
puts "==== per instance group at 2.0 GHz (W) ===="
array set cat {RX 0.0 TX 0.0 CMDQ 0.0}
foreach g [lsort [array names gi]] {
  set w [expr {($gi($g)+$gs($g))*$fscale + $gl($g)}]
  puts [format "%-36s %8d cells %12.6e" $g $gn($g) $w]
  if {[string match "u_rx*" $g]} { set k RX } elseif {[string match "g_cmdq*" $g]} { set k CMDQ } else { set k TX }
  set cat($k) [expr {$cat($k)+$w}]
}
puts "----"
puts [format "RX_W    %.6f" $cat(RX)]
puts [format "TX_W    %.6f" $cat(TX)]
puts [format "CMDQ_W  %.6f" $cat(CMDQ)]
puts [format "TOTAL_W %.6f" [expr {$cat(RX)+$cat(TX)+$cat(CMDQ)}]]
exit
