# Slowest path of a placed or routed design, plus the slowest path into each register group.
# Run by report.sh; ODB, SDC and SPEF (optional) come from the environment.
read_liberty /OpenROAD-flow-scripts/flow/platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib
read_db $::env(ODB)
read_sdc $::env(SDC)
if {[info exists ::env(SPEF)]} {
  read_spef $::env(SPEF)
} else {
  source /OpenROAD-flow-scripts/flow/platforms/sky130hd/setRC.tcl
  estimate_parasitics -placement
}
report_worst_slack -max
report_worst_slack -min
report_checks -path_delay max -format full -fields {net}
