# OpenROAD-flow-scripts configuration, shared by synthesis and place and route.
# Runs inside the container started by run.sh, with the repository mounted at /mrv32.
export PLATFORM        = sky130hd
export DESIGN_NAME     = mrv32_core
export DESIGN_NICKNAME = mrv32_$(CORE)

export VERILOG_FILES      = $(filter-out %/mrv32_cache.sv %/mrv32_cache_ram.sv,$(sort $(wildcard $(CORE_DIR)/mrv32_*.sv)))
ifneq ($(wildcard $(CORE_DIR)/mrv32_clock_gate.sv),)
export VERILOG_FILES     := $(filter-out %/mrv32_clock_gate.sv %/mrv32_latch.sv,$(VERILOG_FILES)) /mrv32/HW/Synth/cells_sky130.sv
endif
export SYNTH_HDL_FRONTEND = slang
# The RTL declares some signals after their first use, and mrv32_lsu.sv relies on the
# package import of another file. Icarus accepts both; slang needs these options.
export SYNTH_SLANG_ARGS   = --single-unit --allow-use-before-declare
export VERILOG_TOP_PARAMS = $(CORE_PARAMS)
export SDC_FILE           = /mrv32/HW/Synth/constraints.sdc

# 1 from v1.8 on, and for older cores with _cg at the end of their name
export INFER_CLKGATES = $(CLOCK_GATES)

# Registers that share a branch of the clock network, and how far apart they may be (µm). The
# default of the tool makes groups of one or two, and copies every clock gate for each group.
export CTS_CLUSTER_SIZE     ?= 50
export CTS_CLUSTER_DIAMETER ?= 400

# Signals must stay stable this much longer (ns) than needed after a clock edge. Without it, routing
# used up what little was left, and a slower clock does not help against that
export HOLD_SLACK_MARGIN ?= 0.05

export CORE_UTILIZATION       = 45
export PLACE_DENSITY_LB_ADDON = 0.2
