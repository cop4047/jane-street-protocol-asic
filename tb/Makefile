# cocotb testbenches (Icarus Verilog), run under Linux or WSL2 from this directory:
#   make                 every RTL test; `make -j8` runs the parts side by side
#   make core            proto_core against model/emu_model.py, every register in every clock
#   make units           the signal units: time base, learner and CRC hunter, compared in the same way
#   make protocols       the programs of examples/ with devices on the pins, the RTL compared with the model in every clock
#   make mutate          changes every instruction of examples/ and expects a failure (model only)
#   make top             the Tiny Tapeout top level through its pins only
#   make random          random boards of tb/fuzz.py on proto_core, and random SPI traffic on the pins of the top level
#   make adversarial     what no limit promises: unknown rates, bouncing edges, noise, protocols that change in the middle of a bit, damaged frames
#   make fuzz            many more random boards, on the model alone
#   make mutate-rtl      changes every operator of the RTL and expects a failure; takes hours of processor time (MUTATION_FLAGS="--sample 40")
#   make area            synthesis for the IHP cells, compared with the budget (YOSYS=path)
#   make gates           the pin-level tests on build/netlist.v (scripts/fetch_cells.sh and scripts/synth_yosys.ys first)
#   make timing LAYOUT=dir   the same tests on the routed netlist with the delays of its wires and cells, in three corners; dir is `final` of a LibreLane run (OSS CAD Suite)
#   make record LAYOUT=dir   every net of the layout while the programs of examples/ run, into build/record, for scripts/power.tcl and scripts/ir_drop.tcl; KEEP=1 keeps the VCD files for scripts/peak_drop.py; RECORD_CORNER=fast for another corner
#   make lint            Verilator -Wall
#   make formal          the proofs of formal/, and known mistakes that they have to notice (OSS CAD Suite on the PATH or in OSS_CAD_SUITE)
#   make same            changes of the RTL that are listed as making no difference: proven side by side with the original, the unit or the whole chip
# CORE_SHARDS=n CORE_PROGRAMS=n   how many independent random runs, and how many programs in each
# RANDOM_SHARDS=n RANDOM_CLOCKS=n RANDOM_TRANSACTIONS=n FUZZ_BOARDS=n   the same for `make random` and `make fuzz`
SHELL       := /bin/bash
ROOT        := $(abspath $(CURDIR)/..)
CORE_SHARDS ?= 8
CORE_PROGRAMS ?= 300
RTL := $(addprefix $(ROOT)/src/,proto_sync2.sv proto_rst_sync.sv proto_fifo.sv proto_imem.sv proto_dpll.sv proto_learner.sv crc_hunter.sv \
         rule_dict.sv proto_race.sv do_stream.sv thread_bridge.sv \
         proto_thread.sv proto_core.sv proto_host_spi.sv tt_um_cop4047_proto_emu.v sram_bb.v)
SHARDS := $(addprefix core-,$(shell seq 1 $(CORE_SHARDS)))
RUN     = cd $(ROOT)/tb && python3 run.py
export CORE_PROGRAMS

.PHONY: all core units protocols random adversarial formal same fuzz mutate mutate-rtl area top gates timing lint directed $(SHARDS)
all: lint core units protocols random adversarial top
core: directed $(SHARDS)
directed:
	$(RUN) core 'directed.*' 0
$(SHARDS): core-%:
	$(RUN) core random_programs $*
UNIT_SHARDS ?= 2
UNIT_TESTS  := $(shell sed -n 's/^async def test_\(.*\)(dut):/\1/p' $(ROOT)/tb/test_units.py)
units: $(foreach s,$(shell seq 1 $(UNIT_SHARDS)),$(addsuffix .$(s),$(addprefix units-,$(UNIT_TESTS))))
units-%:
	$(RUN) units test_$(basename $*) $(subst .,,$(suffix $*))
# PROTOCOL_SEEDS="0 1 2"   the scenarios have random data, pauses and delays
PROTOCOL_SEEDS ?= 0
PROTOCOLS := $(shell cd $(ROOT)/tb && python3 board.py)
protocols: $(foreach s,$(PROTOCOL_SEEDS),$(addsuffix .$(s),$(addprefix protocols-,$(PROTOCOLS))))
protocols-%:
	$(RUN) protocols test_$(basename $*) $(subst .,,$(suffix $*))
RANDOM_SHARDS ?= 4
FUZZ_BOARDS   ?= 2000
random: $(foreach s,$(shell seq 1 $(RANDOM_SHARDS)),boards-$(s) link-$(s))
boards-%:
	$(RUN) random test_boards $*
link-%:
	$(RUN) link test_host_link $*
gates-link-%:
	$(RUN) gates-link test_host_link $*
ADVERSARIAL_SHARDS ?= 3
ATTACKS := unknown_baud noisy_edges line_storm hostile_learner hot_shift malformed_do hostile_race stalled_host hostile_bridge hostile_rules hostile_target hostile_stop hostile_load hostile_writers hostile_burst
adversarial: $(foreach s,$(shell seq 1 $(ADVERSARIAL_SHARDS)),$(addsuffix .$(s),$(addprefix adversarial-,$(ATTACKS))))
adversarial-%:
	$(RUN) adversarial test_$(basename $*) $(subst .,,$(suffix $*))
formal:
	cd $(ROOT) && python3 formal/run.py && python3 formal/run.py --faults
same:
	cd $(ROOT) && python3 formal/same.py
fuzz:
	cd $(ROOT)/tb && python3 fuzz.py $(FUZZ_BOARDS)
mutate-rtl:
	cd $(ROOT)/tb && python3 mutation_test.py $(MUTATION_FLAGS)
area:
	cd $(ROOT) && python3 scripts/area_report.py
mutate:
	cd $(ROOT)/tb && python3 mutate_examples.py
# one process per test: they do not depend on each other, and the netlist is slow
TOP_TESTS := $(shell sed -n 's/^async def test_\(.*\)(dut):/\1/p' $(ROOT)/tb/test_top.py)
top: $(addprefix top-,$(TOP_TESTS))
gates: $(addprefix gates-,$(filter-out every_program_word,$(TOP_TESTS)) $(addprefix program_words_,0 1 2 3 4 5 6 7) $(addprefix link-,1 2 3 4))
CORNERS ?= slow typ fast
TIMED   := $(filter-out every_program_word,$(TOP_TESTS)) $(addprefix program_words_,0 1 2 3 4 5 6 7) $(addprefix link-,1 2 3 4)
timing: $(foreach c,$(CORNERS),$(addprefix timing-$(c)-,$(TIMED)))
define TIMING
.PHONY: timing-build-$(1)
timing-build-$(1):
	export CORNER=$(1) && $(RUN) timing-build
timing-$(1)-link-%: timing-build-$(1)
	export CORNER=$(1) && $(RUN) timing-link test_host_link $$*
timing-$(1)-%: timing-build-$(1)
	export CORNER=$(1) && $(RUN) timing $$* 0
endef
$(foreach c,$(CORNERS),$(eval $(call TIMING,$(c))))
record: $(patsubst example_%,record-%,$(filter example_%,$(TOP_TESTS)))
RECORD_CORNER ?= typ
record-%: timing-build-$(RECORD_CORNER)
	mkdir -p $(ROOT)/build/record
	export CORNER=$(RECORD_CORNER) RECORD=$(ROOT)/build/record/$*.vcd && $(RUN) timing example_$* 0
	cd $(ROOT)/build/record && python3 $(ROOT)/scripts/activity.py $*.vcd > $*.txt $(if $(KEEP),,&& rm $*.vcd)
top-%:
	$(RUN) top $* 0
gates-%:
	$(RUN) gates $* 0
lint:
	verilator --lint-only -Wall --quiet --top-module tt_um_cop4047_proto_emu $(RTL)
	verilator --lint-only -Wall --quiet -DSYNTHESIS --top-module tt_um_cop4047_proto_emu $(RTL)
