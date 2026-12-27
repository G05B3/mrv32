# MRV32 - thin wrapper around Tests/mrvtest.py. Everything is written to build/.
#
#   make test                          run every test on the working copy
#   make test SUITE=benchmarks         run one suite
#   make test CORES="v1.0 work"        compare core versions
#   make test SUITE=coremark           CoreMark, several minutes (downloads it on first use)
#   make memtest                       random and directed tests on memories with other timings
#   make cachetest [SEED=2]            random requests to the cache alone
#   make run PROG=dotprod              run one program (name or path)
#   make run PROG=x.c REF=spike        ... compared with Spike instead of the ISS (CSRs, traps)
#   make sim PROG=x.c                  just run a program on the RTL and show what it prints
#   make pipeline PROG=vadd [AT=100:40]  show how instructions move through the pipeline
#   make wave PROG=dotprod             run one program and open GTKWave
#   make suites                        list the suites
#   make spike                         build Spike, the reference for CSR tests (once, some minutes)
#   make synth CORES=v1.3 PERIOD=5.0  synthesise and place (clock and area estimate); needs podman
#   make pnr CORES=v1.3 PERIOD=6.5    full place and route, down to the GDS layout
#   make gatesim CORES=v1.3 PERIOD=5.0  compare the netlist with the RTL on random programs
#   make power CORES=v1.8 PERIOD=4.0  energy per cycle on parts of CoreMark; after make synth
#                                     ... of any program or suite: PROG="matmul crc32", SUITE=benchmarks
#   make timing [BENCH=<report.json>] summarise clock, area and, with a benchmark report, real speed
#   make clean                         delete build/

SUITE ?= all
CORES ?=
REF   ?=
ARGS  ?=
RUN   := python3 Tests/mrvtest.py
CORE_FLAGS := $(foreach c,$(CORES),-c $(c)) $(if $(REF),--ref $(REF))

RISCV_TESTS_DIR := third_party/riscv-tests
RISCV_TESTS_REV := d11abcf43810c3f3abcb3e033d4b7de165cd07e7

COREMARK_DIR := third_party/coremark
COREMARK_REV := 96a71e474305e2ba177bcc5427a46f5429582bc8

SPIKE_SRC  := third_party/riscv-isa-sim
SPIKE_REV  := 78cc59e5ef665e37cb397f14d32713a85f56bde3
SPIKE_BIN  := third_party/spike/bin/spike
SPIKE_JOBS ?= 3

# What a suite needs before it can run
NEEDS := $(if $(filter coremark power,$(SUITE)),coremark) $(if $(filter all rv32ui rv32um rv32mi,$(SUITE)),riscv-tests) $(if $(SPIKE),,$(if $(filter iss,$(REF)),,spike))

.PHONY: help test memtest cachetest run sim pipeline wave suites riscv-tests coremark spike synth pnr gatesim power timing clean

help:
	@sed -n 's/^#   //p' Makefile

test: $(NEEDS)
	$(RUN) $(SUITE) $(CORE_FLAGS) $(ARGS)

# Memories that answer after 1 or 5 cycles, after a random time, or slowly and one at a time
memtest: SHELL := /bin/bash -o pipefail
memtest: $(if $(SPIKE),,$(if $(filter iss,$(REF)),,spike))
	set -e; for memory in "--mem-latency 1" "--mem-latency 5" --random-memory "--slow-memory 6"; do \
	  echo "== $$memory"; $(RUN) directed random irq $(CORE_FLAGS) $(ARGS) $$memory | tail -1; done

# The cache alone, with random requests
cachetest:
	@Tests/cachetest.sh $(SEED)

run: $(if $(SPIKE),,$(if $(filter iss,$(REF)),,spike))
	$(if $(PROG),,$(error usage: make run PROG=<name or path>))
	$(RUN) $(PROG) $(CORE_FLAGS) $(ARGS)

sim:
	$(if $(PROG),,$(error usage: make sim PROG=<name or path>))
	@$(RUN) $(PROG) $(CORE_FLAGS) --sim $(ARGS)

AT ?=
pipeline:
	$(if $(PROG),,$(error usage: make pipeline PROG=<name or path> [AT=<first>:<count>]))
	@$(RUN) $(PROG) $(CORE_FLAGS) --sim --pipeline "$(AT)" $(ARGS)

wave: $(if $(SPIKE),,$(if $(filter iss,$(REF)),,spike))
	$(if $(PROG),,$(error usage: make wave PROG=<name or path>))
	$(RUN) $(PROG) $(CORE_FLAGS) --wave $(ARGS)

# Physical flow, see HW/Synth/README.md
PERIOD ?= 5.0
BENCH  ?=
FLOW_CORES := $(or $(CORES),work)
GATE_TESTS := $(foreach n,1 2 3 4 5,random_$(n)_300 random_csr_$(n)_300 random_m_$(n)_300 random_wfi_$(n)_300 random_irq_$(n)_300)

synth:
	set -e; $(foreach c,$(FLOW_CORES),HW/Synth/run.sh $(c) cts $(PERIOD);) python3 HW/Synth/report.py

pnr:
	set -e; $(foreach c,$(FLOW_CORES),HW/Synth/run.sh $(c) finish $(PERIOD);) python3 HW/Synth/report.py

# Uses the routed netlist if there is one. The programs come from the random and csr suites.
gatesim:
	set -e; $(foreach c,$(FLOW_CORES),HW/Synth/gatesim.sh $(c) $(PERIOD) $(GATE_TESTS);)

# Of the parts of CoreMark, or of PROG="matmul crc32", or of a suite: SUITE=benchmarks
POWER_TARGETS := $(or $(PROG),$(if $(filter command line,$(origin SUITE)),$(SUITE),power))
power: $(if $(filter power coremark,$(POWER_TARGETS)),coremark) $(if $(SPIKE),,spike)
	HW/Synth/power.py -p $(PERIOD) $(if $(LEN),-l $(LEN)) $(foreach c,$(FLOW_CORES),-c $(c)) $(POWER_TARGETS)

timing:
	python3 HW/Synth/report.py $(BENCH)

suites:
	@$(RUN) --list

riscv-tests: $(RISCV_TESTS_DIR)/.rev-$(RISCV_TESTS_REV)

# Pinned revision, downloaded once
$(RISCV_TESTS_DIR)/.rev-$(RISCV_TESTS_REV):
	mkdir -p $(RISCV_TESTS_DIR)
	git init -q $(RISCV_TESTS_DIR)
	git -C $(RISCV_TESTS_DIR) fetch -q --depth 1 https://github.com/riscv-software-src/riscv-tests $(RISCV_TESTS_REV)
	git -C $(RISCV_TESTS_DIR) checkout -q FETCH_HEAD
	git -C $(RISCV_TESTS_DIR) submodule update -q --init --depth 1 env
	touch $@

coremark: $(COREMARK_DIR)/.rev-$(COREMARK_REV)

$(COREMARK_DIR)/.rev-$(COREMARK_REV):
	mkdir -p $(COREMARK_DIR)
	git init -q $(COREMARK_DIR)
	git -C $(COREMARK_DIR) fetch -q --depth 1 https://github.com/eembc/coremark $(COREMARK_REV)
	git -C $(COREMARK_DIR) checkout -q FETCH_HEAD
	touch $@

spike: $(SPIKE_BIN)

$(SPIKE_BIN):
	@command -v dtc >/dev/null || { echo "Spike needs dtc: sudo apt install device-tree-compiler"; exit 1; }
	mkdir -p $(SPIKE_SRC)/build $(dir $@)
	git init -q $(SPIKE_SRC)
	git -C $(SPIKE_SRC) fetch -q --depth 1 https://github.com/riscv-software-src/riscv-isa-sim $(SPIKE_REV)
	git -C $(SPIKE_SRC) checkout -q FETCH_HEAD
	git -C $(SPIKE_SRC) submodule update -q --init --depth 1
	cd $(SPIKE_SRC)/build && ../configure > configure.log
	$(MAKE) -C $(SPIKE_SRC)/build -j$(SPIKE_JOBS) spike > $(SPIKE_SRC)/build/make.log
	strip -o $@ $(SPIKE_SRC)/build/spike

clean:
	rm -rf build
