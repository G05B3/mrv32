# Like config.mk, for one cache on its own with its data in an SRAM block (run.sh cache_2k2w)
export PLATFORM        = sky130hd
export DESIGN_NAME     = mrv32_cache
export DESIGN_NICKNAME = mrv32_$(CORE)

export VERILOG_FILES      = $(CORE_DIR)/mrv32_pkg.sv $(CORE_DIR)/mrv32_cache.sv /mrv32/HW/Synth/cache_ram_sky130.sv
export SYNTH_HDL_FRONTEND = slang
export SYNTH_SLANG_ARGS   = --single-unit --allow-use-before-declare
export VERILOG_TOP_PARAMS = $(CORE_PARAMS)
export SDC_FILE           = /mrv32/HW/Synth/cache.sdc

ram = $(PLATFORM_DIR)/../sky130ram/$(SRAM)/$(SRAM)
export ADDITIONAL_LEFS = $(ram).lef
export ADDITIONAL_LIBS = $(ram)_TT_1p8V_25C.lib
export ADDITIONAL_GDS  = $(ram).gds

# Room for the block (1041 x 403 or 1142 x 632 um), with the logic above it
ifeq ($(SRAM),sky130_sram_1rw1r_64x256_8)
export DIE_AREA  = 0 0 1160 640
export CORE_AREA = 20 20 1140 620
else
export DIE_AREA  = 0 0 1260 880
export CORE_AREA = 20 20 1240 860
endif
export PLACE_DENSITY_LB_ADDON = 0.1
export MACRO_PLACEMENT_TCL    = /mrv32/HW/Synth/cache_macro.tcl
export PDN_TCL                = /mrv32/HW/Synth/cache_pdn.tcl
