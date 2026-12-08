# UART Controller — Register Map

Two software interfaces are available, both on the same **AMBA APB4 slave** port:

1. **Custom 32-bit map** (`uart_top`) — the native register file, offsets
   `0x00`–`0x2C`. Fully documented below.
2. **16550-compatible byte map** (`uart_16550_bridge`) — an additive wrapper that
   presents the classic eight 16550 registers on offsets `0x00`–`0x07` and
   forwards translated accesses to `uart_top`.

| APB signal | Dir | Notes |
|------------|-----|-------|
| `PCLK`, `PRESETn` | in  | Bus clock and active-low reset |
| `PSEL`, `PENABLE`, `PWRITE` | in | Standard APB SETUP/ACCESS control |
| `PADDR[7:0]` | in | Register byte offset (word-aligned in the custom map) |
| `PWDATA[31:0]`, `PSTRB[3:0]` | in | Write data with byte-lane strobes |
| `PPROT[2:0]` | in | Protection type (accepted, ignored) |
| `PRDATA[31:0]` | out | Read data (valid in the ACCESS phase) |
| `PREADY` | out | Tied high — zero-wait-state slave |
| `PSLVERR` | out | Error response, see the PSLVERR contract |

* **Write:** SETUP (`PSEL=1,PENABLE=0`) then ACCESS (`PENABLE=1`); the write
  commits on the ACCESS-phase clock edge. `PSTRB` selects which byte lanes are
  updated (unstrobed bytes retain their current value). A write with
  `PSTRB==0` performs no register update.
* **Read:** `PRDATA` is combinational from `PADDR` and valid during ACCESS; the
  master samples it on the edge that completes ACCESS. Reading `RXDATA`
  additionally pops one byte from the receive FIFO on that edge.

## PSLVERR contract

`PSLVERR` is asserted for the whole ACCESS phase when the access is rejected.
A rejected access has **no side effect**: no register update, no FIFO push or
pop, no error-flag clear.

| Condition | Example |
|-----------|---------|
| Offset not implemented | `0x38` in the custom map |
| Misaligned address: `PADDR[1:0] != 0` | `0x21`, `0x05` |
| Write to a read-only register | writing `STATUS`, `RXDATA`, `RX_FIFO_LEVEL`, `TX_FIFO_LEVEL`, `FLOW` |
| 16550 map: write without `PSTRB[lane]` | `PSTRB=4'h1` while `PADDR[1:0]==1` |
| 16550 map: write to LSR/MSR | writing offset `0x05`/`0x06` |

`apb_illegal_o` mirrors the same condition as an output for verification and
debug.

Unused upper bits read as 0.

---

# Custom 32-bit register map

## 0x00 — CTRL (Read / Write)

| Bit | Name     | Access | Reset | Description                                              |
|----:|----------|--------|:-----:|----------------------------------------------------------|
| 0   | TX_EN    | R/W    | 0     | Enable the transmitter.                                  |
| 1   | RX_EN    | R/W    | 0     | Enable the receiver.                                     |
| 2   | LOOPBACK | R/W    | 0     | Internal TX→RX loopback (self-test); RX ignores the pin. |
| 3   | RST_ERR  | W1S*   | 0     | Write 1 to clear **all** `ERROR` flags. Self-clearing.   |
| 4   | FLOW_EN  | R/W    | 0     | Enable hardware CTS/RTS flow control.                    |

\* `RST_ERR` is a strobe: it always reads back 0, even in the cycle after a
write that set it. The reset value is the `CTRL_RESET` parameter (default
`5'h0`; the 16550 bridge instantiates it as `5'h3` = TX_EN|RX_EN).

## 0x04 — CONFIG (Read / Write)

| Bits | Name      | Reset | Description                                             |
|-----:|-----------|:-----:|---------------------------------------------------------|
| 1:0  | DATA_BITS | 3     | Data-bit count. `0→5, 1→6, 2→7, 3→8` (bits = value + 5).|
| 3:2  | PARITY    | 0     | `0→None, 1→Even, 2→Odd, 3→None`.                         |
| 5:4  | STOP      | 0     | `0→1`, `1→1.5`, `2→2` stop bits (`3` reserved → 1).      |

Reset value `0b00_00_11` = **8-N-1**.

**Shadowing:** a write updates this register (software-visible immediately) and
raises `STATUS.CFG_PENDING`. The new format is latched into the datapath only
when the transmitter is idle with an empty TX FIFO *and* the receiver is idle
with an empty RX FIFO. Software must poll `STATUS.CFG_PENDING` before relying
on the new format; `cfg_active_o` exposes the value in force.

## 0x08 — BAUD (Read / Write)

| Bits  | Name     | Reset | Description                                            |
|------:|----------|:-----:|--------------------------------------------------------|
| 15:0  | BAUD_DIV | 0     | Clocks per oversample tick. `baud = f_clk/(DIV×16)`.   |

`BAUD_DIV = round( f_clk / (baud × 16) )`. A value of 0 is treated as 1
(tick every clock) for fast simulation. This register is shadowed exactly like
`CONFIG` (same `STATUS.CFG_PENDING` handshake).

## 0x0C — STATUS (Read only)

| Bit | Name         | Description                                                     |
|----:|--------------|-----------------------------------------------------------------|
| 0   | TX_BUSY      | A frame is shifting out, or bytes are queued in the TX FIFO.     |
| 1   | TX_READY     | The TX FIFO has room for at least one more byte.                 |
| 2   | RX_VALID     | The RX FIFO holds at least one unread byte.                      |
| 3   | RX_BUSY      | The receiver is shifting in a frame.                             |
| 4   | CFG_PENDING  | A programmed `CONFIG`/`BAUD` value has not been applied yet.     |
| 5   | RX_FIFO_FULL | The RX FIFO is full (writing another byte raises `ERROR.OVERRUN`).|
| 6   | TX_FIFO_FULL | The TX FIFO is full (`TXDATA` writes are dropped).               |

`status_o[6:0]` mirrors this register.

## 0x10 — TXDATA (Write only)

| Bits | Name    | Description                                             |
|-----:|---------|---------------------------------------------------------|
| 7:0  | TX_DATA | Byte pushed into the TX FIFO. Accepted when the FIFO is not full, or when the core pops the head entry in the same cycle; otherwise the write is dropped. Byte lane 0 (`PSTRB[0]`) only. |

## 0x14 — RXDATA (Read only)

| Bits | Name    | Description                                             |
|-----:|---------|---------------------------------------------------------|
| 7:0  | RX_DATA | Oldest unread byte from the RX FIFO. Reading pops one entry; a read of an empty FIFO pops nothing. |

## 0x18 — ERROR (Read / Write-1-to-Clear)

Sticky flags; each is set when the receiver detects the condition and stays set
until cleared by writing a 1 to that bit (or via `CTRL.RST_ERR`).

| Bit | Name    | Description                                                     |
|----:|---------|-----------------------------------------------------------------|
| 0   | PARITY  | Received parity bit did not match the expected parity.          |
| 1   | FRAME   | Stop bit(s) were not high (framing error).                      |
| 2   | OVERRUN | A byte was dropped because the RX FIFO was full (with no read in the same cycle). |
| 3   | BREAK   | RX line held low longer than ~12.5 bit periods (timer-based).   |

A byte with a parity error is still delivered to `RXDATA` (flag set). A pure
framing error / break does **not** deliver data. `error_o[3:0]` mirrors this
register.

## 0x1C — IEN (Read / Write)

Per-source enable mask for the level-sensitive `irq` output
(`irq = OR(IEN & sources)`).

| Bit | Name         | Interrupt source |
|----:|--------------|------------------|
| 0   | IE_ERR       | Any `ERROR` flag set |
| 1   | IE_TX_READY  | `STATUS.TX_READY` (`TX_FIFO_FULL == 0`) |
| 2   | IE_RX_VALID  | `STATUS.RX_VALID` (`RX_FIFO_FULL` irrelevant) |
| 3   | IE_RX_BUSY   | `STATUS.RX_BUSY` |
| 4   | IE_RX_LEVEL  | RX FIFO level ≥ RX watermark |
| 5   | IE_TX_LEVEL  | Transmitter enabled and TX FIFO level ≤ TX watermark (default watermark 0 → "FIFO empty", i.e. THRE) |

## 0x20 — RX_FIFO_LEVEL (Read only)

| Bits | Name | Description |
|-----:|------|-------------|
| 4:0  | LEVEL| Number of bytes currently in the RX FIFO (`0..RX_FIFO_DEPTH`) |

## 0x24 — TX_FIFO_LEVEL (Read only)

| Bits | Name | Description |
|-----:|------|-------------|
| 4:0  | LEVEL| Number of bytes currently in the TX FIFO (`0..TX_FIFO_DEPTH`) |

## 0x28 — FCR (Write only, control)

| Bits | Name        | Reset | Description |
|-----:|-------------|:-----:|-------------|
| 0    | RX_CLR      | 0     | Write 1: flush the RX FIFO on this cycle (pulse, not stored). |
| 1    | TX_CLR      | 0     | Write 1: flush the TX FIFO on this cycle (pulse, not stored). |
| 3:2  | RX_WM       | 0     | RX watermark index: `0→1`, `1→4`, `2→8`, `3→DEPTH-2` (clamped to the depth). |
| 5:4  | TX_WM       | 0     | TX watermark index: `0→0`, `1→1`, `2→4`, `3→DEPTH-2`. |

Clear has priority over push and pop: a byte arriving from the receive core in
the same cycle as `RX_CLR` is discarded (and acknowledged, so the core never
stalls). The clear bits are strobes and always read back 0.

## 0x2C — FLOW (Read only)

| Bit | Name      | Description |
|----:|-----------|-------------|
| 0   | CTS_SYNC  | Synchronized `cts_n` pin. `0` = clear to send, `1` = transmit stalled. |
| 1   | RTS_N     | Current `rts_n` output level. |
| 2   | FLOW_EN   | Flow control enable (mirror of `CTRL[4]`). |

---

## Hardware flow control

Both pins are **active low**.

* **TX gating:** with `CTRL.FLOW_EN=1`, a byte is popped from the TX FIFO into
  the shift engine only while `cts_n` is low (clear-to-send asserted). `cts_n`
  is synchronized by two flops and resets to `1` (stalled).
* **RX signalling (`rts_n`):** asserted (`0`) while flow control is enabled,
  the receiver is enabled and `RX_FIFO_LEVEL < RX watermark`; deasserted (`1`)
  once the FIFO reaches the watermark, so the peer stops before it overruns.
* Flow control is **disabled at reset**, so a platform that ties `cts_n` high
  and ignores `rts_n` is unaffected.

## FIFO parameters

| Parameter | Default | Valid range | Notes |
|-----------|--------:|-------------|-------|
| `RX_FIFO_DEPTH` | 16 | 1–32 | Out-of-range values fail elaboration, never truncate. |
| `TX_FIFO_DEPTH` | 16 | 1–32 | Same. |

A push is accepted when the FIFO is not full **or** an entry is popped in the
same cycle, so a full FIFO with a concurrent pop never drops the new byte.

---

# 16550-compatible bridge (`uart_16550_bridge`)

The wrapper instantiates `uart_top` unchanged and translates the classic 16550
byte register file. Register offsets are decoded from `PADDR[2:0]`; anything
else (`PADDR[7:3] != 0`) asserts `PSLVERR` and accesses nothing.

## Byte-lane access rules

The 16550 file is byte-wide, so the addressed byte lane is `PADDR[1:0]`:

* write: `PWDATA[8*lane +: 8]` is used and `PSTRB[lane]` must be set —
  otherwise `PSLVERR` and no update;
* read: the byte is returned in `PRDATA[8*lane +: 8]`, all other lanes 0.

`DLAB` (`LCR[7]`) selects the divisor latches, exactly as on a 16550: while it
is set, offsets `0x00`/`0x01` are DLL/DLM and IER is not accessible.

## Register table

| Offset | DLAB | Read | Write |
|-------:|:----:|------|-------|
| `0x00` | 0 | RBR — pop RX FIFO | THR — push TX FIFO |
| `0x00` | 1 | DLL — `BAUD[7:0]` | DLL — `BAUD[7:0]` |
| `0x01` | 0 | IER — stored IER | IER — mapped to `IEN` |
| `0x01` | 1 | DLM — `BAUD[15:8]` | DLM — `BAUD[15:8]` |
| `0x02` | – | IIR | FCR |
| `0x03` | – | LCR | LCR |
| `0x04` | – | MCR | MCR |
| `0x05` | – | LSR | `PSLVERR` (read-only) |
| `0x06` | – | MSR | `PSLVERR` (read-only) |
| `0x07` | – | SCR | SCR |
| other | – | `PSLVERR` | `PSLVERR` |

### IER → IEN mapping

| 16550 IER bit | Meaning | Custom `IEN` bit |
|---------------|---------|------------------|
| 0 | Received data available | 2 (`RX_VALID`) |
| 1 | Transmitter holding register empty | 5 (`TX_LEVEL`, FIFO empty) |
| 2 | Receiver line status | 0 (`ERR`) |
| 3 | Modem status | not implemented (stored, no interrupt) |

### IIR

`IIR[3:0]` reports the highest-priority pending interrupt:

| Value | Source |
|------:|--------|
| `0x6` | Receiver line status (`IER[2]` and any `ERROR` flag) |
| `0x4` | Received data available (`IER[0]` and `RX_FIFO_LEVEL > 0`) |
| `0x2` | THR empty (`IER[1]` and `TX_FIFO_LEVEL == 0`) |
| `0x1` | No interrupt pending |

### FCR

| FCR bit | Meaning | Effect |
|--------:|---------|--------|
| 0 | FIFO enable | hardwired on (the FIFOs always exist) |
| 1 | RX FIFO reset | pulse on custom `FCR[0]` (`RX_CLR`) |
| 2 | TX FIFO reset | pulse on custom `FCR[1]` (`TX_CLR`) |
| 7:6 | RX trigger level | custom RX watermark index 0/1/2/3 (1/4/8/depth-2) |

### LCR

| LCR bits | Field | Mapping |
|---------:|-------|---------|
| 1:0 | word length (5/6/7/8) | `CONFIG.DATA_BITS` (same encoding) |
| 2 | stop bits (1 / 2) | `CONFIG.STOP` (0→1, 1→2). 1.5 stop bits are not encodable |
| 3 | parity enable | `CONFIG.PARITY` 0 = none |
| 4 | even parity select | even when 1, odd when 0 |
| 6 | break control | **not implemented**, reads back 0 |
| 7 | DLAB | stored; retained until software clears it |

### MCR

| MCR bit | Meaning | Effect |
|--------:|---------|--------|
| 0 | DTR | stored only (no pin) |
| 1 | RTS | **deviation:** enables automatic CTS/RTS flow control (`CTRL.FLOW_EN`) |
| 2 | OUT1 | stored only |
| 3 | OUT2 | stored only |
| 4 | LOOPBACK | `CTRL.LOOPBACK` (internal TX→RX) |

### LSR

| LSR bit | Meaning | Source |
|--------:|---------|--------|
| 0 | Data ready | `RX_FIFO_LEVEL > 0` |
| 1 | Overrun error | `ERROR.OVERRUN` |
| 2 | Parity error | `ERROR.PARITY` |
| 3 | Framing error | `ERROR.FRAME` |
| 4 | Break interrupt | `ERROR.BREAK` |
| 5 | THR empty (THRE) | `TX_FIFO_LEVEL == 0` |
| 6 | Transmitter empty (TEMT) | transmitter idle **and** `TX_FIFO_LEVEL == 0` |
| 7 | Error in RX FIFO | 0 (per-byte error tagging is not implemented) |

Reading LSR clears the sticky error flags, as on a real 16550. The bridge
issues a one-cycle write-1-to-clear to the controller's `ERROR` register on the
cycle after an LSR read (APB guarantees that cycle is a SETUP phase, so it can
never collide with a real transfer).

### MSR

| MSR bit | Meaning | Source |
|--------:|---------|--------|
| 4 | CTS | inverted `cts_sync_o` (asserted-low pin) |
| others | – | 0 (no modem-status interrupt sources) |

### Supported deviations (summary)

1. MCR bit 1 enables automatic flow control instead of manual RTS.
2. LCR break (bit 6) is not implemented and reads 0.
3. FCR bit 0 is hardwired on.
4. FIFO trigger levels map to the controller watermark indexes.
5. 1.5 stop bits are only reachable through the custom `CONFIG` register.
