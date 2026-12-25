# OpenROAD-flow-scripts configuration, shared by synthesis and place and route.
# Runs inside the container started by run.sh, with the repository mounted at /mrv32.
export PLATFORM        = sky130hd
export DESIGN_NAME     = mrv32_core
export DESIGN_NICKNAME = mrv32_$(CORE)

export VERILOG_FILES      = $(filter-out %/mrv32_cache.sv %/mrv32_cache_ram.sv,$(sort $(wildcard $(CORE_DIR)/mrv32_*.sv)))
export SYNTH_HDL_FRONTEND = slang
# The RTL declares some signals after their first use, and mrv32_lsu.sv relies on the
# package import of another file. Icarus accepts both; slang needs these options.
export SYNTH_SLANG_ARGS   = --single-unit --allow-use-before-declare
export VERILOG_TOP_PARAMS = $(CORE_PARAMS)
export SDC_FILE           = /mrv32/HW/Synth/constraints.sdc

export CORE_UTILIZATION       = 45
export PLACE_DENSITY_LB_ADDON = 0.2
