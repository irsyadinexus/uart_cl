# ============================================================================
# UART controller - simulation & verification Makefile
# ----------------------------------------------------------------------------
# Targets:
#   make lint       - lint RTL with Verilator and syntax-check with Icarus
#   make iverilog   - build + run the full self-checking TB on Icarus Verilog
#   make verilator  - build + run the full self-checking TB on Verilator
#   make compat     - build + run the 16550-compatibility TB on both simulators
#   make random     - build + run the constrained-random TB (independent checker)
#   make demo       - build + run the short demo TB (small VCD for GTKWave)
#   make coverage   - Verilator line+toggle coverage build/run + annotated report
#   make waves      - open the demo waveform in GTKWave
#   make waves-full - open the full sweep waveform in GTKWave
#   make sim        - run on BOTH simulators (iverilog + verilator)
#   make all        - lint + both simulators + coverage
#   make clean      - remove all generated artifacts
# ============================================================================

RTL_DIR   := rtl
TB_DIR    := tb
SIM_DIR   := sim

# RTL sources (compile order for tools that need it; the TB also pulls them
# in via `include, so a single TB file is enough for a full build).
RTL := $(RTL_DIR)/uart_pkg.sv \
       $(RTL_DIR)/uart_fifo.sv \
       $(RTL_DIR)/uart_baud_gen.sv \
       $(RTL_DIR)/uart_tx.sv \
       $(RTL_DIR)/uart_rx.sv \
       $(RTL_DIR)/uart_top.sv \
       $(RTL_DIR)/uart_16550_bridge.sv

TB_TOP    := $(TB_DIR)/uart_top_tb.sv
TB_DEMO   := $(TB_DIR)/uart_demo_tb.sv
TB_COMPAT := $(TB_DIR)/uart_16550_tb.sv
TB_RAND   := $(TB_DIR)/uart_random_tb.sv

# ---- tool flags ------------------------------------------------------------
# Run builds: no -Wall (avoids the purely-informational `timescale/unique
# notes).  Lint uses the stricter flag set below.
IV_FLAGS      := -g2012 -I $(RTL_DIR) -I $(TB_DIR)
IV_LINT_FLAGS := -g2012 -Wall -I $(RTL_DIR)

# Benign Verilator warnings we intentionally waive (documentation params,
# int-vs-vector width in comparisons, filename==modulename).
VL_WAIVE := -Wno-DECLFILENAME -Wno-UNUSEDPARAM -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC
VL_FLAGS := --binary --timing --trace --top-module uart_top_tb +incdir+$(RTL_DIR) +incdir+$(TB_DIR) $(VL_WAIVE)
VL_COV_DEFINE := +define+UART_COVERAGE

# Some installs put verilator_coverage outside PATH even when the `verilator`
# wrapper is on PATH; derive it from the tool's own root, with a PATH fallback.
VERILATOR_ROOT ?= $(shell verilator --getenv VERILATOR_ROOT 2>/dev/null)
VERILATOR_COVERAGE ?= $(if $(wildcard $(VERILATOR_ROOT)/bin/verilator_coverage),\
                         $(VERILATOR_ROOT)/bin/verilator_coverage,verilator_coverage)

# Icarus prints harmless "sorry" notes for `unique case` and always_comb
# constant-select sensitivity; filter them so real messages stand out.
IV_FILTER := grep -viE 'unique/unique0 qualities|constant selects in always|inherited timescale|timescale for .* inherited' || true

.PHONY: all sim lint iverilog verilator compat random demo coverage fcov waves waves-full clean dirs

all: lint sim coverage

sim: iverilog verilator compat random

dirs:
	@mkdir -p $(SIM_DIR)

# ---------------------------------------------------------------------------
# Lint / syntax
# ---------------------------------------------------------------------------
lint: dirs
	@echo "== Verilator lint (uart_top) =="
	verilator --lint-only -Wall $(VL_WAIVE) --top-module uart_top -I$(RTL_DIR) $(RTL)
	@echo "== Verilator lint (uart_16550_bridge) =="
	verilator --lint-only -Wall $(VL_WAIVE) --top-module uart_16550_bridge -I$(RTL_DIR) $(RTL)
	@echo "== Icarus syntax check =="
	iverilog $(IV_LINT_FLAGS) -s uart_top -o $(SIM_DIR)/_lint.vvp $(RTL_DIR)/uart_top.sv 2>&1 | $(IV_FILTER)
	iverilog $(IV_LINT_FLAGS) -s uart_16550_bridge -o $(SIM_DIR)/_lint_bridge.vvp $(RTL_DIR)/uart_16550_bridge.sv 2>&1 | $(IV_FILTER)
	@echo "Lint OK"

# ---------------------------------------------------------------------------
# Icarus Verilog
# ---------------------------------------------------------------------------
iverilog: dirs
	@echo "== Icarus: build =="
	@iverilog $(IV_FLAGS) -o $(SIM_DIR)/uart_top_tb.vvp $(TB_TOP) \
	    > $(SIM_DIR)/uart_top_tb.build.log 2>&1 || \
	    ( $(IV_FILTER) < $(SIM_DIR)/uart_top_tb.build.log; echo "Icarus build FAILED"; exit 1 )
	@$(IV_FILTER) < $(SIM_DIR)/uart_top_tb.build.log || true
	@echo "== Icarus: run =="
	vvp $(SIM_DIR)/uart_top_tb.vvp
	@echo "VCD: $(SIM_DIR)/uart_top_tb.vcd"

# ---------------------------------------------------------------------------
# Verilator
# ---------------------------------------------------------------------------
verilator: dirs
	@echo "== Verilator: build =="
	verilator $(VL_FLAGS) --Mdir $(SIM_DIR)/obj_vl -o Vuart_top_tb $(TB_TOP)
	@echo "== Verilator: run =="
	./$(SIM_DIR)/obj_vl/Vuart_top_tb
	@echo "VCD: $(SIM_DIR)/uart_top_tb.vcd"

# ---------------------------------------------------------------------------
# 16550 compatibility TB (Icarus + Verilator)
# ---------------------------------------------------------------------------
compat: dirs
	@echo "== 16550 compat TB (Icarus) =="
	@iverilog $(IV_FLAGS) -o $(SIM_DIR)/uart_16550_tb.vvp $(TB_COMPAT) \
	    > $(SIM_DIR)/uart_16550_tb.build.log 2>&1 || \
	    ( $(IV_FILTER) < $(SIM_DIR)/uart_16550_tb.build.log; echo "compat build FAILED"; exit 1 )
	@$(IV_FILTER) < $(SIM_DIR)/uart_16550_tb.build.log || true
	vvp $(SIM_DIR)/uart_16550_tb.vvp
	@echo "== 16550 compat TB (Verilator) =="
	verilator --binary --timing --top-module uart_16550_tb \
	    +incdir+$(RTL_DIR) +incdir+$(TB_DIR) $(VL_WAIVE) \
	    --Mdir $(SIM_DIR)/obj_compat -o Vuart_compat $(TB_COMPAT)
	./$(SIM_DIR)/obj_compat/Vuart_compat
	@echo "VCD: $(SIM_DIR)/uart_16550_tb.vcd"

# ---------------------------------------------------------------------------
# Constrained-random TB with the independent transmitter checker
# ---------------------------------------------------------------------------
random: dirs
	@echo "== Random TB (Icarus) =="
	@iverilog $(IV_FLAGS) -o $(SIM_DIR)/uart_random_tb.vvp $(TB_RAND) \
	    > $(SIM_DIR)/uart_random_tb.build.log 2>&1 || \
	    ( $(IV_FILTER) < $(SIM_DIR)/uart_random_tb.build.log; echo "random build FAILED"; exit 1 )
	@$(IV_FILTER) < $(SIM_DIR)/uart_random_tb.build.log || true
	vvp $(SIM_DIR)/uart_random_tb.vvp
	@echo "== Random TB (Verilator) =="
	verilator --binary --timing --top-module uart_random_tb \
	    +incdir+$(RTL_DIR) +incdir+$(TB_DIR) $(VL_WAIVE) \
	    --Mdir $(SIM_DIR)/obj_rand -o Vuart_random $(TB_RAND)
	./$(SIM_DIR)/obj_rand/Vuart_random

# ---------------------------------------------------------------------------
# Demo (small, visually inspectable waveform)
# ---------------------------------------------------------------------------
demo: dirs
	@echo "== Demo TB (Icarus) =="
	@iverilog $(IV_FLAGS) -o $(SIM_DIR)/uart_demo_tb.vvp $(TB_DEMO) \
	    > $(SIM_DIR)/uart_demo_tb.build.log 2>&1 || \
	    ( $(IV_FILTER) < $(SIM_DIR)/uart_demo_tb.build.log; echo "Demo build FAILED"; exit 1 )
	@$(IV_FILTER) < $(SIM_DIR)/uart_demo_tb.build.log || true
	vvp $(SIM_DIR)/uart_demo_tb.vvp
	@echo "VCD: $(SIM_DIR)/uart_demo_tb.vcd"

# ---------------------------------------------------------------------------
# Coverage (Verilator line + toggle)
# ---------------------------------------------------------------------------
coverage: dirs
	@echo "== Verilator coverage build (custom map) =="
	verilator --binary --coverage --assert --timing --top-module uart_top_tb \
	    $(VL_COV_DEFINE) +incdir+$(RTL_DIR) +incdir+$(TB_DIR) $(VL_WAIVE) \
	    --Mdir $(SIM_DIR)/obj_cov -o Vuart_cov_custom $(TB_TOP)
	@echo "== Verilator coverage build (16550 bridge) =="
	verilator --binary --coverage --assert --timing --top-module uart_16550_tb \
	    $(VL_COV_DEFINE) +incdir+$(RTL_DIR) +incdir+$(TB_DIR) $(VL_WAIVE) \
	    --Mdir $(SIM_DIR)/obj_cov_bridge -o Vuart_cov_bridge $(TB_COMPAT)
	@echo "== Coverage run (custom map) =="
	./$(SIM_DIR)/obj_cov/Vuart_cov_custom
	mv coverage.dat coverage_custom.dat
	@echo "== Coverage run (16550 bridge) =="
	./$(SIM_DIR)/obj_cov_bridge/Vuart_cov_bridge
	mv coverage.dat coverage_bridge.dat
	@echo "== Merge coverage databases (functional bins) =="
	$(VERILATOR_COVERAGE) --write coverage.dat coverage_custom.dat coverage_bridge.dat
	@echo
	@echo "== Structural coverage: controller (custom-map TB) =="
	$(VERILATOR_COVERAGE) --annotate $(SIM_DIR)/cov_annotated --annotate-min 1 coverage_custom.dat
	@echo "== Structural coverage: 16550 bridge TB =="
	$(VERILATOR_COVERAGE) --annotate $(SIM_DIR)/cov_annotated_bridge --annotate-min 1 coverage_bridge.dat
	@echo "Annotated sources in $(SIM_DIR)/cov_annotated{,_bridge}/ (look for '%00' markers)"
	@echo "NOTE: structural points are keyed by instance hierarchy, so the two"
	@echo "      binaries are reported separately; coverage.dat unions the"
	@echo "      functional (user) bins by name."
	@$(MAKE) --no-print-directory fcov

# Functional-coverage bin report (requires a prior 'make coverage' run)
fcov:
	@python3 scripts/fcov_report.py coverage.dat

# ---------------------------------------------------------------------------
# Waveform viewing
# ---------------------------------------------------------------------------
waves: demo
	gtkwave $(SIM_DIR)/uart_demo_tb.vcd scripts/uart_demo.gtkw &

waves-full:
	gtkwave $(SIM_DIR)/uart_top_tb.vcd &

# ---------------------------------------------------------------------------
clean:
	rm -rf $(SIM_DIR)/obj_vl $(SIM_DIR)/obj_cov $(SIM_DIR)/obj_cov_bridge \
	       $(SIM_DIR)/obj_compat $(SIM_DIR)/obj_rand
	rm -f  coverage_custom.dat coverage_bridge.dat
	rm -f  $(SIM_DIR)/*.vvp $(SIM_DIR)/*.vcd $(SIM_DIR)/*.log
	rm -f  coverage.dat
	rm -rf $(SIM_DIR)/cov_annotated $(SIM_DIR)/cov_annotated_bridge
	@echo "clean done"
