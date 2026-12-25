# Timing constraints of a cache on its own. CLK_PERIOD (ns) comes from run.sh.
set period $::env(CLK_PERIOD)
create_clock -name clk -period $period [get_ports clk]
create_clock -name clk_io -period $period

# The other side of constraints.sdc: the core takes the first 80% of the cycle for its requests
# and expects the answers 20% into the cycle. The memory behind the cache is as the core's was.
set core_in  [get_ports {valid addr[*] wdata[*] wstrb[*]}]
set core_out [get_ports {ready rvalid rdata[*]}]
set mem_in   [get_ports {rst_n m_ready m_rvalid m_rdata[*]}]
set mem_out  [get_ports {m_valid m_addr[*] m_wdata[*] m_wstrb[*]}]
set_input_delay  [expr {0.8 * $period}] -clock clk_io $core_in
set_output_delay [expr {0.8 * $period}] -clock clk_io $core_out
set_input_delay  [expr {0.2 * $period}] -clock clk_io $mem_in
set_output_delay [expr {0.2 * $period}] -clock clk_io $mem_out

# See constraints.sdc
set_clock_latency 1.0 [get_clocks {clk clk_io}]
