# Reports the power of a layout with recorded activity. Run by power.sh.
read_liberty /OpenROAD-flow-scripts/flow/platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib
read_db $::env(LAYOUT).odb
read_sdc $::env(SDC)
source /OpenROAD-flow-scripts/flow/platforms/sky130hd/setRC.tcl
estimate_parasitics -placement
foreach program $::env(PROGRAMS) {
    puts "== $program"
    read_vcd -scope power_tb/core $::env(WORK)/$program.vcd
    report_activity_annotation
    report_power
}
exit
