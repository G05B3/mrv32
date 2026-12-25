# Timing constraints of a cache on its own. CLK_PERIOD (ns) comes from run.sh.
set period $::env(CLK_PERIOD)
create_clock -name clk -period $period [get_ports clk]
create_clock -name clk_io -period $period

# The other side of constraints.sdc: the core expects the answers 20% into the cycle, and takes
# the first 80% for its requests. That is true for instructions. Requests for data come almost
# directly from registers, before 50% (measured on v1.61), so run.sh sets 60% for a data cache.
# The memory behind the cache is as the core's was.
set core_in  [get_ports {valid addr[*] wdata[*] wstrb[*]}]
set core_out [get_ports {ready rvalid rdata[*]}]
set late     $::env(REQUESTS)
set mem_in   [get_ports {rst_n flush m_ready m_rvalid m_rdata[*]}]
set mem_out  [get_ports {dirty m_valid m_addr[*] m_wdata[*] m_wstrb[*] m_write m_last}]
set_input_delay  [expr {$late * $period}] -clock clk_io $core_in
set_output_delay [expr {0.8 * $period}] -clock clk_io $core_out
set_input_delay  [expr {0.2 * $period}] -clock clk_io $mem_in
set_output_delay [expr {0.2 * $period}] -clock clk_io $mem_out

# See constraints.sdc
set_clock_latency 1.0 [get_clocks {clk clk_io}]
