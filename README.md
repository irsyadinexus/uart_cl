# Full-Duplex UART Controller (BMC-class)

**v0.1.1** (2026-12-08) · see [CHANGELOG.md](CHANGELOG.md)

A fully synthesizable, register-configurable full-duplex UART controller written
in SystemVerilog, targeted at server **Baseboard Management Controller (BMC)**
applications. Baud rate, data-bit width, parity mode and stop-bit count are all
programmable through an addressable register file, and all standard line errors
are detected and captured in a sticky, write-1-to-clear status register.

The controller has parameterized RX and TX FIFOs, hardware CTS/RTS flow control,
shadowed (mid-frame-safe) configuration, and a hardened APB4 interface.  An
additive **16550-compatible bridge** exposes the classic eight-register map for
unmodified 16550 drivers, while `uart_top` keeps its native 32-bit map.

The design is verified on **both Icarus Verilog and Verilator** with four
self-checking testbenches (directed regressions, a 16550 compatibility suite, a
constrained-random suite with an independent transmitter checker) plus
functional and structural coverage, and emits **GTKWave-viewable VCD**
waveforms.

---

## Features

| Capability            | Detail                                                            |
|-----------------------|-------------------------------------------------------------------|
| Host interface        | **APB4 slave** (PSTRB byte writes, PSLVERR, zero wait states)      |
| Duplex                | Independent transmit and receive datapaths (true full duplex)     |
| Data bits             | 5, 6, 7 or 8 (software selectable)                                 |
| Parity                | None / Even / Odd                                                  |
| Stop bits             | 1, 1.5 or 2                                                        |
| Baud rate             | Programmable divisor, 16× oversampling receiver                    |
| Buffering             | Parameterized RX and TX FIFOs (default 16 entries, valid 1–32)     |
| Back-to-back TX       | FIFO keeps the transmitter fed with zero inter-frame gaps         |
| Flow control          | Hardware RTS/CTS (active low), watermark-triggered, off at reset   |
| Error detection       | Parity, framing, overrun, break                                   |
| Noise immunity        | Two-stage RX synchronizer + 4-sample start-bit glitch filter      |
| Self-test             | Internal TX→RX loopback mode                                       |
| Interrupt             | Level output, six sources (error, TX room, RX data, RX busy, RX level, TX level) |
| Config safety         | CONFIG/BAUD are shadowed and applied only when both directions idle |
| APB hardening         | PSLVERR on unmapped, misaligned and read-only-write accesses       |
| 16550 compatibility   | Additive bridge: RBR/THR, IER, IIR/FCR, LCR, MCR, LSR, MSR, SCR    |
| Synthesizable         | No `initial`, no delays, no unbounded loops in RTL                 |

---

## Directory layout

```
uart_cl/
├── rtl/
│   ├── uart_pkg.sv         # parameters, types, register-map constants
│   ├── uart_fifo.sv        # generic synchronous FIFO (RX and TX queues)
│   ├── uart_baud_gen.sv    # programmable 16x oversample tick generator
│   ├── uart_tx.sv          # transmitter shift engine
│   ├── uart_rx.sv          # receiver (16x oversampling, error detection)
│   ├── uart_top.sv         # FIFOs, flow control, register file (top level)
│   └── uart_16550_bridge.sv# additive 16550-compatible register front-end
├── tb/
│   ├── uart_top_tb.sv      # directed self-checking regression (Parts A-J)
│   ├── uart_16550_tb.sv    # 16550 compatibility testbench
│   ├── uart_random_tb.sv   # constrained-random TB + independent TX checker
│   ├── uart_tx_checker.sv  # independent UART transmitter checker
│   ├── uart_fcov.sv        # functional-coverage monitor (SVA cover, Verilator)
│   └── uart_demo_tb.sv     # short demo TB -> small, readable waveform
├── scripts/
│   └── uart_demo.gtkw      # GTKWave save file for the demo waveform
├── docs/
│   └── register_map.md     # detailed register documentation
├── sim/                    # build & simulation artifacts (generated)
├── CHANGELOG.md            # release history
└── Makefile
```

---

## Architecture

```
                    APB4 slave (hardened decode, PSLVERR)
                              |
                +-------------v--------------------------------------+
                |  register file: CTRL/CONFIG/BAUD/STATUS/ERROR/   |
                |  IEN/RXDATA/TXDATA/FIFO levels/FCR/FLOW          |
                +----+------------------+------------------+------+
      cfg_active     |                  |                  |
   (shadowed)        v                  v                  v
             +--------------+    +--------------+   +--------------+
 baud_div -> |  baud_gen    |--->|   uart_tx    |-->|   uart_rx    |<-- rxd
 (shadowed)  | (16x os_tick)|    | (shift reg)  |   | (16x sample) |
             +--------------+    +------^-------+   +------+-------+
                                       |                  |
                                  +----+----+        +----v----+
                                  | TX FIFO |        | RX FIFO |
                                  +----^----+        +----+----+
                                       |                  |
                                  TXDATA write       RXDATA read
                                  CTS-gated pop      RTS watermark
```

* **APB4 slave adapter** bridges the AMBA APB4 bus onto the internal
  register file: zero wait states, `PSTRB` byte writes, and `PSLVERR` on
  unmapped, misaligned, or read-only-write accesses.  A rejected access has no
  side effect.
* **`uart_baud_gen`** divides the system clock to produce a single-cycle
  `os_tick` at 16× the target baud rate, from the *shadowed* divisor.
* **`uart_fifo`** is one generic synchronous FIFO module used for both
  directions.  A push is accepted when the FIFO is not full **or** an entry is
  popped in the same cycle, so a full FIFO with a concurrent pop never drops
  the new byte.  `clear` has priority over push and pop.
* **`uart_tx`** serializes `START | DATA(LSB-first) | [PARITY] | STOP(1/1.5/2)`.
  It is fed from the TX FIFO head, so back-to-back frames need no software
  turnaround.  With `CTRL.FLOW_EN=1` a byte is released only while `cts_n` is
  low.
* **`uart_rx`** applies a 2-stage synchronizer and a 4-sample start-bit glitch
  filter, validates the start bit at its centre, samples each subsequent bit
  one full bit-period later, checks parity and stop framing, and flags parity /
  framing / overrun / break conditions (break via a line-idle-low timer,
  ~12.5 bit periods, independent of frame framing).  Its byte is always
  acknowledged, so a full RX FIFO reports an overrun instead of stalling the
  receiver.
* **`uart_16550_bridge`** is an additive wrapper that translates the classic
  16550 byte register file onto the controller core.  See below.

### Baud-rate programming

```
os_tick frequency = f_clk / BAUD_DIV
baud rate         = f_clk / (BAUD_DIV × 16)

  =>  BAUD_DIV = round( f_clk / (baud × 16) )
```

Example: for `f_clk = 50 MHz`, `115200` baud → `BAUD_DIV = round(50e6/(115200*16)) = 27`.

---

## Register map (APB4 slave, 32-bit, byte offsets)

Accessed through a standard **APB4** slave port (`PSEL/PENABLE/PWRITE/PADDR/
PWDATA/PSTRB/PPROT → PRDATA/PREADY/PSLVERR`). The slave is zero-wait-state
(`PREADY` tied high) and honours byte strobes (`PSTRB`) on writes. `PSLVERR` is
asserted for unmapped offsets, misaligned addresses (`PADDR[1:0] != 0`) and
writes to read-only registers, and a rejected access has no side effect
(no register update, no FIFO push or pop). Reading `RXDATA` pops one byte from
the RX FIFO.


| Offset | Name            | Access | Description                                             |
|-------:|-----------------|--------|---------------------------------------------------------|
| `0x00` | `CTRL`          | R/W    | `[0]`TX_EN `[1]`RX_EN `[2]`LOOPBACK `[3]`RST_ERR (strobe) `[4]`FLOW_EN |
| `0x04` | `CONFIG`        | R/W    | `[1:0]`DATA(0→5..3→8) `[3:2]`PARITY(0N/1E/2O) `[5:4]`STOP(0→1,1→1.5,2→2) — shadowed |
| `0x08` | `BAUD`          | R/W    | Baud divisor (clocks per oversample tick) — shadowed     |
| `0x0C` | `STATUS`        | RO     | `[0]`TX_BUSY `[1]`TX_READY `[2]`RX_VALID `[3]`RX_BUSY `[4]`CFG_PENDING `[5]`RX_FIFO_FULL `[6]`TX_FIFO_FULL |
| `0x10` | `TXDATA`        | WO     | Push a byte into the TX FIFO (dropped when full)         |
| `0x14` | `RXDATA`        | RO     | Pop the oldest RX byte                                   |
| `0x18` | `ERROR`         | R/W1C  | `[0]`PARITY `[1]`FRAME `[2]`OVERRUN `[3]`BREAK           |
| `0x1C` | `IEN`           | R/W    | Interrupt enable: `[0]`ERR `[1]`TX_READY `[2]`RX_VALID `[3]`RX_BUSY `[4]`RX_LEVEL `[5]`TX_LEVEL |
| `0x20` | `RX_FIFO_LEVEL` | RO     | Bytes in the RX FIFO (`0..RX_FIFO_DEPTH`)                |
| `0x24` | `TX_FIFO_LEVEL` | RO     | Bytes in the TX FIFO (`0..TX_FIFO_DEPTH`)                |
| `0x28` | `FCR`           | WO     | `[0]`RX clear (pulse) `[1]`TX clear (pulse) `[3:2]`RX watermark index `[5:4]`TX watermark index |
| `0x2C` | `FLOW`          | RO     | `[0]`cts_sync `[1]`rts_n `[2]`flow_en                  |

See [docs/register_map.md](docs/register_map.md) for full field-level detail.

### Typical software sequence

```
BAUD   = round(f_clk / (baud * 16))       // e.g. 27 for 50MHz @115200
CONFIG = 0b00_00_11                        // 8 data bits, no parity, 1 stop (8N1)
CTRL   = 0b011                             // RX_EN | TX_EN  (| 0b10000 for flow control)
while (STATUS[CFG_PENDING]) ;              // wait until the new format is active

// transmit:  poll STATUS[TX_READY] then write TXDATA (FIFO: up to DEPTH bytes)
// receive:   poll STATUS[RX_VALID] then read  RXDATA
// levels:    RX_FIFO_LEVEL / TX_FIFO_LEVEL, raise or lower RTS via the watermark
// errors:    read ERROR; write 1s to clear the bits you handled
```

## Hardware flow control and FIFOs

* `RX_FIFO_DEPTH` / `TX_FIFO_DEPTH` are module parameters (default 16, valid
  1–32; out-of-range values fail elaboration rather than silently truncating).
* `cts_n` and `rts_n` are **active low**.  With `CTRL.FLOW_EN=1` the
  transmitter releases a byte only while `cts_n` is low, and `rts_n` is
  asserted until the RX FIFO reaches its watermark (`FCR[3:2]`: 1, 4, 8,
  depth-2) so the peer stops before an overrun.
* Flow control is off at reset, so a peer that ties `cts_n` high and ignores
  `rts_n` is unaffected.
* A byte arriving from the receiver while the RX FIFO is full is dropped and
  reported as `ERROR.OVERRUN`; the receiver itself is always acknowledged.

## 16550-compatible wrapper (additive)

`uart_16550_bridge` keeps `uart_top` as the default module and adds the classic
byte-wide 16550 register file on the same APB4 port:

| Offset | Register | Notes |
|-------:|----------|-------|
| `0x00` | RBR / THR / DLL | byte lane from `PADDR[1:0]`; DLAB (`LCR[7]`) selects DLL |
| `0x01` | IER / DLM | IER mapped onto `IEN` (`[0]`→RX data, `[1]`→TX empty, `[2]`→line status) |
| `0x02` | IIR / FCR | IIR priority `0x6` line > `0x4` RX data > `0x2` THR empty; FCR clear bits map to the FIFO flushes |
| `0x03` | LCR | format programming; break bit not implemented |
| `0x04` | MCR | bit 4 = internal loopback, bit 1 = automatic flow control |
| `0x05` | LSR | DR / overrun / parity / framing / break / THRE / TEMT |
| `0x06` | MSR | bit 4 = synchronized CTS |
| `0x07` | SCR | 8-bit scratch |
| other | — | `PSLVERR`, no side effect |

Reading LSR clears the sticky line-error bits, as on a real 16550.  Documented
deviations (MCR bit 1 reused for automatic flow control, no break generation,
FIFO enable hardwired, trigger levels mapped to watermark indexes) are listed in
[docs/register_map.md](docs/register_map.md).

---

## Building & running

Requires `iverilog`, `verilator`, and (for viewing) `gtkwave`.

```bash
make lint         # Verilator lint (uart_top + bridge) + Icarus syntax checks
make iverilog     # build + run the directed TB on Icarus Verilog
make verilator    # build + run the directed TB on Verilator
make compat       # 16550 compatibility TB on both simulators
make random       # constrained-random TB + independent TX checker, both simulators
make sim          # iverilog + verilator + compat + random
make coverage     # merged functional + line/toggle coverage report
make demo         # short demo -> sim/uart_demo_tb.vcd (small, readable)
make waves        # run demo and open it in GTKWave
make all          # lint + all simulators + coverage
make clean
```

Each suite prints its own verdict on both simulators:

```
 RESULT: <N> passed, 0 failed
ALL TESTS PASSED
...
 16550 TB RESULT: <N> passed, 0 failed
16550 TB PASSED
...
RANDOM TB PASSED: 200 frames
```

A failed compile is a hard error: every build is logged to `sim/*.build.log`
and a non-zero compiler exit stops the target instead of silently running a
stale binary.

---

## Testbench coverage

`tb/uart_top_tb.sv` is fully self-checking (non-zero exit on any mismatch):

* **Part A – configuration sweep:** every combination of
  `data{5,6,7,8} × parity{N,E,O} × stop{1,1.5,2}` (36 configurations), each driven
  with 12 data patterns including **all-zeros (`0x00`)**, **all-ones (`0xFF`)**,
  alternating (`0x55`,`0xAA`), and common byte streams. TX is looped back to RX
  so the entire datapath is exercised end-to-end.
* **Part B – error detection:** parity error, framing error, break, and overrun
  are injected at the bit level and verified against the `ERROR` register,
  including a 2-stop-bit framing case and the write-1-to-clear behaviour.
* **Part C – register/feature tests:** `CTRL[RST_ERR]` bulk clear, `IEN` and the
  level interrupt output, internal loopback mode, and the 2-stop-bit error paths.
* **Part D – datapath toggles:** full-width divisor read/write and baud-counter
  wrap-around, single-bit write-1-to-clear.
* **Part E – bus and glitch filter:** `PSLVERR` on an unmapped offset (`0x38`),
  no error on a valid read, and rejection of a 2-clock line spike.
* **Part F – byte-lane gating:** `PSTRB` lane selection for `TXDATA` and `ERROR`.
* **Part G – RX FIFO:** fill to `RX_FIFO_DEPTH` without reading, verify
  `RX_FIFO_LEVEL`, `STATUS.RX_FIFO_FULL`, ordered read-out, and that the
  `DEPTH+1`-th byte is dropped with `ERROR.OVERRUN`.
* **Part H – TX FIFO and flow control:** fill the TX FIFO under CTS stall, prove
  the extra write is dropped and nothing leaves the FIFO while stalled, release
  CTS and check ordered reception, verify a write that lands on the *same cycle*
  as a FIFO pop is accepted (not lost), and check the RX-watermark RTS
  deassertion.
* **Part I – shadowing and APB hardening:** a CONFIG write mid-frame leaves
  `cfg_active_o` unchanged until both directions drain, then applies; writes to
  every read-only register are rejected with `PSLVERR` and change nothing;
  misaligned and unmapped accesses are rejected; `CTRL[RST_ERR]` always reads 0.
* **Part J – FCR watermarks and FIFO clears:** all four RX/TX watermark indexes
  are decoded and the TX-level interrupt threshold follows them; `FCR` writes
  that do not strobe byte lane 0 change nothing; the RX and TX clear pulses
  empty their FIFOs. The final suite reports **1093 checks, 0 failures**.

`tb/uart_16550_tb.sv` checks the compatibility wrapper: DLAB/DLL/DLM, THR→RBR
through the internal loopback, LSR DR/THRE/TEMT/parity bits, IER→IIR priority
and the `irq` output, FCR FIFO clears, MCR loopback/flow control, MSR/CTS, SCR,
and the `PSLVERR` contract.

`tb/uart_random_tb.sv` drives 200 deterministic-LFSR frames with random data
widths (5–8 bits), parity (none/even/odd), stop bits (1/1.5/2), idle gaps,
back-to-back writes, and random CTS toggling with flow control enabled.  A
separate `tb/uart_tx_checker.sv` samples the serial line on its own (it does not
reuse the DUT's internal state), reconstructs every frame from the queued
expectation, and counts checked frames and mismatches; an RX scoreboard checks
every looped-back byte.

**Structural coverage** (Verilator 5.054, `make coverage`), measured on the
controller testbench that instruments the whole controller:

| Metric  | Result |
|---------|--------|
| line    | **100 %** (89/89) |
| toggle  | **88.7 %** (1453/1638) |
| branch  | **100 %** (150/150) |
| expr    | **94.8 %** (239/252) |

The 16550 bridge is measured from its own testbench, per module:

| Metric  | `uart_16550_bridge` | whole bridge TB |
|---------|---------------------|-----------------|
| line    | **100 %** (35/35)   | 88.7 % (110/124) |
| toggle  | 58.6 % (404/690)    | 55.5 % (1292/2328) |
| branch  | **100 %** (34/34)   | 89.1 % (164/184) |
| expr    | **100 %** (87/87)   | 87.9 % (298/339) |

The bridge testbench only reaches `uart_top` through the eight byte-wide 16550
registers, so the controller's other register paths stay uncovered in that
build, and its 32-bit bus lanes are barely toggled by byte accesses.

`make coverage` therefore reports the two structural summaries separately and
merges only the functional bins: `verilator_coverage` keys structural points by
instance hierarchy, so points from two different testbench top levels stay
distinct instead of unioning. The testbench harness itself is excluded from
instrumentation (`// verilator coverage_off`) and structurally unreachable code
(parameter-dependent watermark clamps, the transmitter core's overrun guard that
the always-acknowledging top level makes dead, the exhaustive `default:` arms)
is annotated as such.

**Functional coverage:** [tb/uart_fcov.sv](tb/uart_fcov.sv) is a monitor that
expresses functional-coverage goals as SVA `cover property` points (Verilator
user coverage; guarded with `` `ifdef VERILATOR `` so Icarus compiles it as an
empty module, since these open tools do not support SystemVerilog covergroups).
Its stimulus inputs are explicit ports driven from the controller's
observability outputs, so it needs no hierarchical references. It reports
**59/59 bins, 100 % functional coverage**:

* **36/36** frame configurations — every `data{5,6,7,8} × parity{N,E,O} ×
  stop{1,1.5,2}` combination is confirmed transmitted (bins `cp_d<bits>_<N|E|O>_s<n>`);
* **5/5** received data patterns — all-zero, all-one, `0x55`, `0xAA`, mixed;
* **4/4** error events — parity, frame, overrun, break;
* **4/4** FIFO occupancy / level interrupts — both FIFOs full, RX level at the
  8-entry watermark, TX FIFO empty;
* **2/2** hardware flow control — CTS-held bytes, RTS deasserted at watermark;
* **2/2** configuration shadowing — pending raised, update applied;
* **2/2** APB hardening — read-only write and misaligned access;
* **4/4** 16550 bridge — IIR line-status / RX-data / THR-empty and LSR.TEMT.

After `make coverage`, per-bin hit counts are in `coverage.dat`
(`grep cp_ coverage.dat`) and annotated under `sim/cov_annotated/` and
`sim/cov_annotated_bridge/`.

---

## Waveforms

`make demo` writes `sim/uart_demo_tb.vcd` (a compact 8-N-1 run transmitting
`"BMC"` plus `0x00`/`0xFF`). Open it with the provided preset:

```bash
gtkwave sim/uart_demo_tb.vcd scripts/uart_demo.gtkw
# or simply:
make waves
```

The save file groups the clock/reset, APB4 bus, transmitter (`tx_core_*` nets,
`txd`, TX FIFO occupancy), receiver (`rx_core_*` nets, `rx_busy`, RX FIFO
occupancy), flow control (`flow_en`, `cts_sync`, `rts_n`), the sticky error
register, the shadowed active format and the baud tick, so the full transaction
can be confirmed visually. `make waves-full` opens the complete
configuration-sweep waveform.

---

## Notes on tool warnings

* **Icarus** prints informational `sorry: unique/unique0 ... ignored` and
  `constant selects in always_*` notes. Both are benign — `unique` qualifiers
  are simulation hints, and the constant-select note only affects the implicit
  `always_comb` sensitivity list (all bits are included, which is what we want).
  These are filtered from the `make` output.
* Bit indices inside procedural blocks use **literal constants** rather than the
  named field parameters, because Icarus does not support parameter-named
  constant bit-selects in `always` blocks. The field parameters remain in
  `uart_pkg` for documentation and testbench/software use.

---

## Architectural & Verification Analysis

A comprehensive technical analysis of the design and verification environment reveals several key architectural characteristics, implementation strengths, and practical BMC integration considerations:

### 1. Hardware Module Decomposition
* **`uart_pkg.sv`**: Defines central protocol constants (`OVERSAMPLE = 16`), word-aligned 32-bit register offsets, type-safe SystemVerilog enums for parity (`parity_e`) and stop bits (`stop_e`), and hardware decoding functions (`data_bits_of`).
* **`uart_baud_gen.sv`**: Drives a single-cycle `os_tick` at $16\times$ baud. Incorporates hardware clamping for `div == 0` or `1` so simulation never divides by zero or locks up, generating a continuous tick stream when needed.
* **`uart_tx.sv`**: Implements a two-tier buffer architecture (`hold_data` holding register + `shreg` shift register). The holding register asserts `tx_ready` whenever empty, allowing host software to write the subsequent frame while the current frame serializes, guaranteeing zero inter-frame idle delay for back-to-back streaming.
* **`uart_rx.sv`**:
  * **Clock Synchronization**: 2-stage synchronizer (`rxd_meta` $\to$ `rxd_sync`) on the asynchronous RX input prevents metastability.
  * **Majority-Vote Glitch Filter**: A 4-sample shift window rejects transient low pulses (must sample low on at least 3 out of 4 consecutive clocks) before initiating start-bit evaluation.
  * **Mid-Bit Center Sampling**: Aligns to bit centers at sample tick 7 (`OS_MID = (16/2) - 1`); start-bit validation and every subsequent data, parity, and stop-bit sample use that same `OS_MID` tick.
  * **Autonomous Break Detection**: Independent 8-bit timer (`break_tmr`) counts low periods across frame boundaries; asserts `err_break` upon reaching 200 oversample ticks ($\approx 12.5$ bit periods), reliably separating line breaks from framed zero bytes (`0x00`).
* **`uart_top.sv`**: Seamlessly integrates the AMBA APB4 bus slave adapter with zero wait states (`PREADY = 1`). Incorporates combinational read-modify-write byte-lane masking (`PSTRB`), decode validation generating `PSLVERR` on unmapped offsets, a sticky Write-1-to-Clear (W1C) error register (`err_reg`), and a level-sensitive interrupt line (`irq`) masked by `IEN`.

### 2. Verification & Coverage Metrics
* **Regression suites** (all self-checking, non-zero exit on any mismatch, each run on Icarus Verilog *and* Verilator):
  * **Directed regression** ([tb/uart_top_tb.sv](tb/uart_top_tb.sv)): **1093 check assertions, 0 failures**. Part A sweeps all 36 permutations of $4\text{ data widths} \times 3\text{ parity modes} \times 3\text{ stop modes}$ over 12 data patterns; Part B injects bit-level parity/framing/break/overrun faults; Part C covers `CTRL.RST_ERR`, `IEN`, internal loopback and 1.5/2-stop edge cases; Part D drives wide-divisor and counter toggles; Part E checks `PSLVERR`, the glitch filter and byte-lane gating; Part G fills the RX FIFO to its depth and proves the `DEPTH+1`-th byte overruns; Part H stalls the transmitter with CTS, proves the extra write is dropped, releases CTS, proves a write on the same cycle as a FIFO pop is accepted, and checks RX-watermark RTS; Part I proves mid-frame `CONFIG` writes are deferred, that read-only/misaligned/unmapped accesses are rejected without side effects, and that `CTRL.RST_ERR` reads 0; Part J checks every `FCR` watermark index and both FIFO clear pulses.
  * **16550 compatibility** ([tb/uart_16550_tb.sv](tb/uart_16550_tb.sv)): **72 assertions, 0 failures** — DLAB/DLL/DLM, LCR formats (8E1, 8N2), THR→RBR through internal loopback, LSR DR/THRE/TEMT/parity/framing/break/overrun, IER→IIR priority, FCR clears, MCR loopback/flow control, MSR/CTS, SCR, byte-lane rules and the `PSLVERR` contract.
  * **Constrained random** ([tb/uart_random_tb.sv](tb/uart_random_tb.sv)): **200 frames** from a fixed-seed LFSR (random width/parity/stop/data/gaps/CTS) with **428 scoreboard checks**, `uart_tx_checker` reconstructing every frame from the serial line alone (`checked_cnt == 200`, 0 errors), and a deliberate expectation corruption proving exactly one error pulse.
* **Coverage Results**:
  * **Functional Coverage**: **59/59 bins (100 %)** reported by [tb/uart_fcov.sv](tb/uart_fcov.sv) and [scripts/fcov_report.py](scripts/fcov_report.py) over the merged bin database of the two coverage builds.
  * **Structural Coverage** (controller testbench): **100 % line** (89/89), **88.7 % toggle** (1453/1638), **100 % branch** (150/150), **94.8 % expression** (239/252). Bridge module: 100 % line/branch/expression.

### 3. BMC Deployment Considerations
* **Buffer Depth vs. Latency**: the RX FIFO is parameterized (`RX_FIFO_DEPTH`, default 16 entries) so a BMC can trade area for interrupt-servicing latency; `STATUS.RX_VALID` and `RX_FIFO_LEVEL` let software drain bursts, `STATUS.RX_FIFO_FULL` gives early warning, and the RTS watermark lets hardware throttle the peer before an overrun instead of relying on software polling.
* **Flow control**: with `CTRL.FLOW_EN` set, CTS gates the transmitter byte by byte and RTS is generated from the RX watermark, so a slow BMC service loop throttles the far end without software involvement. Both pins are active low and flow control is off at reset.
* **Single Clock Domain**: Entire controller runs synchronous to `PCLK`. A 16-bit divisor accommodates standard baud rates (from 300 baud up to 1.5+ Mbaud) given common BMC bus frequencies (50 MHz – 100 MHz).
* **Boot compatibility**: `uart_16550_bridge` lets unmodified 16550 drivers bind to the same core, while the custom map stays available for firmware that wants FIFO levels, watermark control and hardware flow control.

---

## Release history

| Version | Date | Summary |
|---------|------|---------|
| **v0.1.1** | 2026-12-08 | Parameterized RX/TX FIFOs, hardware CTS/RTS flow control, shadowed `CONFIG`/`BAUD`, hardened APB4 responses (`PSLVERR` on misaligned and read-only writes), additive 16550-compatible bridge, independent transmitter checker and 200-frame constrained-random regression; 1093 + 72 + 428 checks and 59/59 functional bins. |
| v0.1.0 | initial | Single-entry-hold UART: APB4 register file, 36 frame configurations, sticky error register, level interrupt; 910 checks, 45/45 bins. |

See [CHANGELOG.md](CHANGELOG.md) for details, and
[docs/register_map.md](docs/register_map.md) for the field-level register
documentation.
