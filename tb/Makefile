# cocotb testbenches (Icarus Verilog), run under Linux or WSL2 from this directory:
#   make                 every RTL test; `make -j8` runs the parts side by side
#   make core            proto_core against model/emu_model.py, every register in every clock
#   make protocols       the programs of examples/ with devices on the pins, the RTL compared with the model in every clock
#   make mutate          changes every instruction of examples/ and expects a failure (model only)
#   make top             the Tiny Tapeout top level through its pins only
#   make gates           the same pin-level tests on build/netlist.v (scripts/fetch_cells.sh and scripts/synth_yosys.ys first)
#   make lint            Verilator -Wall
# CORE_SHARDS=n CORE_PROGRAMS=n   how many independent random runs, and how many programs in each
SHELL       := /bin/bash
ROOT        := $(abspath $(CURDIR)/..)
CORE_SHARDS ?= 8
CORE_PROGRAMS ?= 120
RTL := $(addprefix $(ROOT)/src/,proto_sync2.sv proto_rst_sync.sv proto_fifo.sv proto_imem.sv proto_thread.sv proto_core.sv \
         proto_host_spi.sv tt_um_cop4047_proto_emu.v)
SHARDS := $(addprefix core-,$(shell seq 1 $(CORE_SHARDS)))
RUN     = cd $(ROOT)/tb && python3 run.py
export CORE_PROGRAMS

.PHONY: all core protocols mutate top gates lint directed $(SHARDS)
all: lint core protocols top
core: directed $(SHARDS)
directed:
	$(RUN) core 'directed.*' 0
$(SHARDS): core-%:
	$(RUN) core random_programs $*
# PROTOCOL_SEEDS="0 1 2"   the scenarios have random data, pauses and delays
PROTOCOL_SEEDS ?= 0
PROTOCOLS := $(shell cd $(ROOT)/tb && python3 board.py)
protocols: $(foreach s,$(PROTOCOL_SEEDS),$(addsuffix .$(s),$(addprefix protocols-,$(PROTOCOLS))))
protocols-%:
	$(RUN) protocols test_$(basename $*) $(subst .,,$(suffix $*))
mutate:
	cd $(ROOT)/tb && python3 mutate_examples.py
# one process per test: they do not depend on each other, and the netlist is slow
TOP_TESTS := $(shell sed -n 's/^async def test_\(.*\)(dut):/\1/p' $(ROOT)/tb/test_top.py)
top: $(addprefix top-,$(TOP_TESTS))
gates: $(addprefix gates-,$(filter-out every_program_word,$(TOP_TESTS)) $(addprefix program_words_,0 1 2 3 4 5 6 7))
top-%:
	$(RUN) top $* 0
gates-%:
	$(RUN) gates $* 0
lint:
	verilator --lint-only -Wall --quiet --top-module tt_um_cop4047_proto_emu $(RTL)
	verilator --lint-only -Wall --quiet -DSYNTHESIS --top-module tt_um_cop4047_proto_emu $(RTL)
