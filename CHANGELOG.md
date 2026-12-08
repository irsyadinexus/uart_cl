# Changelog

All notable changes to the UART controller. Versions follow semantic
versioning; the register map of `uart_top` is additive within a minor series
and `uart_16550_bridge` is a separate additive top level.

## [0.1.1] — 2026-12-08

BMC-integration release: FIFOs, hardware flow control, config shadowing, APB
hardening, an additive 16550 front end, and independent/constrained-random
verification.

### Added

- `rtl/uart_fifo.sv`: one parameterized synchronous circular FIFO
  (`DATA_W`, `DEPTH`, default 16, valid 1–32) used for both directions. A push
  is accepted when the FIFO is not full **or** an entry is popped in the same
  cycle; `clear` wins over push and pop.
- RX FIFO in `uart_top` (`RX_FIFO_DEPTH`): the receiver core is always
  acknowledged, `RXDATA` pops one entry, and a byte arriving with a full FIFO is
  dropped and reported as `ERROR.OVERRUN`.
- TX FIFO in `uart_top` (`TX_FIFO_DEPTH`): `TXDATA` enqueues, the shift engine
  is fed from the FIFO head, so back-to-back frames need no software turnaround.
- Hardware flow control: `CTRL[4]` (`FLOW_EN`), active-low `cts_n`/`rts_n`
  ports, two-flop CTS synchronizer, CTS-gated TX pops, and RTS deassertion at
  the RX FIFO watermark. Off at reset.
- Registers `0x20 RX_FIFO_LEVEL`, `0x24 TX_FIFO_LEVEL`, `0x28 FCR` (RX/TX flush
  pulses, RX/TX watermark indexes) and `0x2C FLOW` (`cts_sync`, `rts_n`,
  `flow_en`); `STATUS[4] CFG_PENDING`, `STATUS[5] RX_FIFO_FULL`,
  `STATUS[6] TX_FIFO_FULL`; `IEN[5:0]` with RX-level and TX-level sources.
- Configuration shadowing: `CONFIG`/`BAUD` writes update the software-visible
  value and raise `STATUS.CFG_PENDING`; the active copy is latched only when
  both directions are idle with empty FIFOs, so a frame is never corrupted
  mid-character. `cfg_active_o` exposes the value in force.
- `rtl/uart_16550_bridge.sv`: additive APB4 wrapper presenting the classic
  byte-wide 16550 register file (RBR/THR, IER, IIR/FCR, LCR, MCR, LSR, MSR, SCR)
  and translating accesses onto the custom map. Reading LSR clears the sticky
  line-status errors as on a real 16550. `uart_top` remains the default module
  and keeps its register map.
- `tb/uart_16550_tb.sv`: 72 self-checking compatibility assertions on both
  simulators (DLAB/DLL/DLM, 8E1/8N2, loopback THR→RBR, LSR DR/THRE/TEMT and
  parity/framing/break/overrun, IER→IIR priority, FCR clears, MCR, MSR/CTS,
  SCR, byte-lane rules, `PSLVERR`).
- `tb/uart_tx_checker.sv` + `tb/uart_random_tb.sv`: independent serial-line
  checker with a per-frame format queue, driven by 200 fixed-seed LFSR frames
  (random width/parity/stop/data/gaps, back-to-back writes, random CTS) with an
  RX scoreboard and a deliberate-corruption self-test.
- Makefile targets `compat` and `random`, bridge lint, a merged coverage flow
  (`coverage_custom.dat` + `coverage_bridge.dat`), and build logs that fail the
  target instead of silently running a stale binary.
- `docs/register_map.md`: full custom-map and 16550 field documentation,
  PSLVERR contract, shadowing rules and documented compatibility deviations.

### Changed

- `PSLVERR` now also covers misaligned addresses and writes to read-only
  registers; such accesses have no side effect. New output `apb_illegal_o`.
- `STATUS.TX_READY` means "TX FIFO has room" rather than "holding register
  empty"; software may now queue up to `TX_FIFO_DEPTH` bytes.
- `CTRL` widened to 5 bits (bit 4 = flow control); `CTRL.RST_ERR` is cleared in
  the same clocked block as the vector write so it always reads back 0.
- `tb/uart_fcov.sv` rewritten around explicit push strobes and observability
  ports; functional coverage grew from 45 to 59 bins (all covered).

### Fixed

- `CTRL[RST_ERR]` readback: the strobe bit was overwritten by the subsequent
  full-vector assignment and read back as 1.
- Coverage/regression testbenches now sample `PRDATA` and `PSLVERR` on the
  ACCESS-completing clock edge, matching real APB4 masters (an `RXDATA` read
  previously returned the next FIFO entry).
- Testbench build failures no longer pass silently through a shell pipeline.

### Verification

- `make lint` clean (Verilator `-Wall` for both tops, Icarus syntax checks).
- `make iverilog` / `make verilator`: 1093 checks, 0 failures.
- `make compat`: 72 checks, 0 failures, both simulators.
- `make random`: 200 frames, checker count 200, 0 errors, both simulators.
- `make coverage`: 59/59 functional bins (100 %); controller structural line
  100 %, toggle 88.7 %, branch 100 %, expr 94.8 %; bridge module 100 %
  line/branch/expr.

## [0.1.0] — initial

- Single-clock APB4 UART: programmable baud divisor, 5–8 data bits, none/even/odd
  parity, 1/1.5/2 stop bits, 16× oversampling receiver, two-flop RX
  synchronizer, 4-sample start-bit glitch filter, timer-based break detection,
  sticky write-1-to-clear error register, level interrupt with per-source
  enable, internal loopback.
- One-byte RX buffer and a double-buffered transmitter (holding + shift).
- Directed self-checking testbench: 910 checks across 36 frame configurations;
  functional coverage 45/45 bins.

[0.1.1]: https://github.com/irsyadinexus/uart_cl/compare/v0.1.0...v0.1.1
