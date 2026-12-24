# Timing constraints. CLK_PERIOD (ns) comes from run.sh.
set period $::env(CLK_PERIOD)
create_clock -name clk -period $period [get_ports clk]

# The memories are outside the core and run on the same clock (as the virtual clock clk_io).
# They get 20% of the cycle on each side: their data arrives 20% into the cycle, and
# requests must be ready 20% before its end.
create_clock -name clk_io -period $period
set inputs [all_inputs -no_clocks]
set_input_delay  [expr {0.2 * $period}] -clock clk_io $inputs
set_output_delay [expr {0.2 * $period}] -clock clk_io [all_outputs]

# The clock tree needs about 1 ns to reach the registers. Assume the same for the memories;
# otherwise every path to a memory would seem 1 ns slower than it is.
set_clock_latency 1.0 [get_clocks {clk clk_io}]
