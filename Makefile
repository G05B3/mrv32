# MRV32 - thin wrapper around Tests/mrvtest.py. Everything is written to build/.
#
#   make test                          run every test on the working copy
#   make test SUITE=benchmarks         run one suite
#   make test CORES="v1.0 work"        compare core versions
#   make run PROG=dotprod              run one program (name or path)
#   make wave PROG=dotprod             ... and open GTKWave
#   make suites                        list the suites
#   make clean                         delete build/

SUITE ?= all
CORES ?=
ARGS  ?=
RUN   := python3 Tests/mrvtest.py
CORE_FLAGS := $(foreach c,$(CORES),-c $(c))

RISCV_TESTS_DIR := third_party/riscv-tests
RISCV_TESTS_REV := d11abcf43810c3f3abcb3e033d4b7de165cd07e7

.PHONY: help test run wave suites riscv-tests clean

help:
	@sed -n 's/^#   //p' Makefile

test: $(if $(filter all rv32ui,$(SUITE)),$(RISCV_TESTS_DIR)/.rev-$(RISCV_TESTS_REV))
	$(RUN) $(SUITE) $(CORE_FLAGS) $(ARGS)

run:
	$(if $(PROG),,$(error usage: make run PROG=<name or path>))
	$(RUN) $(PROG) $(CORE_FLAGS) $(ARGS)

wave:
	$(if $(PROG),,$(error usage: make wave PROG=<name or path>))
	$(RUN) $(PROG) $(CORE_FLAGS) --wave $(ARGS)

suites:
	@$(RUN) --list

riscv-tests: $(RISCV_TESTS_DIR)/.rev-$(RISCV_TESTS_REV)

# Pinned revision, downloaded once
$(RISCV_TESTS_DIR)/.rev-$(RISCV_TESTS_REV):
	mkdir -p $(RISCV_TESTS_DIR)
	git init -q $(RISCV_TESTS_DIR)
	git -C $(RISCV_TESTS_DIR) fetch -q --depth 1 https://github.com/riscv-software-src/riscv-tests $(RISCV_TESTS_REV)
	git -C $(RISCV_TESTS_DIR) checkout -q FETCH_HEAD
	touch $@

clean:
	rm -rf build
