// ============================================================================
// uart_top_tb.sv
// ----------------------------------------------------------------------------
// Comprehensive, self-checking testbench for uart_top.
//
//   Part A : Configuration sweep.  Every combination of
//              data bits {5,6,7,8} x parity {none,even,odd} x stop {1,1.5,2}
//            (36 configurations) is exercised with a set of data patterns
//            that include all-zeros, all-ones and common streams.  TX is
//            looped back to RX externally so the whole datapath is verified.
//
//   Part B : Error-detection tests.  The RX line is driven directly to inject
//            parity, framing, break and overrun conditions, and the ERROR
//            register is checked.
//
// Works on both Icarus Verilog and Verilator (VCD via $dumpvars).  A non-zero
// exit code is produced on any mismatch so it is CI friendly.
// ============================================================================
`timescale 1ns/1ps
`include "uart_pkg.sv"
`include "uart_top.sv"
`include "uart_fcov.sv"

module uart_top_tb;
  import uart_pkg::*;

  // Coverage measures the DUT, not this harness.  coverage_off is lexical
  // (this file only); the instantiated RTL in other files stays instrumented.
  // verilator coverage_off

  // --------------------------------------------------------------------------
  // Parameters
  // --------------------------------------------------------------------------
  localparam int DIV_W    = 16;
  localparam int DIV      = 4;              // clocks per oversample tick
  localparam int BIT_CLKS = OVERSAMPLE*DIV; // clocks per serial bit (=64)
  localparam int TIMEOUT  = 20*BIT_CLKS;    // watchdog for a single transfer
  // Multi-frame waits (e.g. a whole FIFO draining over the serial line) need
  // far more poll iterations than a single transfer.
  localparam int LONG_TIMEOUT = 8*TIMEOUT;
  localparam int RX_FIFO_DEPTH = 16;
  localparam int TX_FIFO_DEPTH = 16;

  // --------------------------------------------------------------------------
  // Clock / reset
  // --------------------------------------------------------------------------
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;                     // 100 MHz

  // --------------------------------------------------------------------------
  // DUT connections
  // --------------------------------------------------------------------------
  // APB4 slave bus
  logic        psel, penable, pwrite;
  logic [7:0]  paddr;
  logic [31:0] pwdata, prdata;
  logic [3:0]  pstrb;
  logic        pready, pslverr;
  logic        txd, irq, rts_n;
  logic [6:0]  status_o;
  logic [3:0]  error_o;
  logic [$clog2(RX_FIFO_DEPTH+1)-1:0] rx_level_o;
  logic [$clog2(TX_FIFO_DEPTH+1)-1:0] tx_level_o;
  logic        cts_sync_o, flow_en_o, apb_illegal_o;
  logic [5:0]  cfg_active_o;
  logic        cts_n = 1'b1;         // clear-to-send (active-low), idle = 1

  // RX source select: loopback from TX, or direct injection for error tests
  logic        inject_mode = 1'b0;
  logic        rx_inject   = 1'b1;   // idle high
  wire         rxd = inject_mode ? rx_inject : txd;

  uart_top #(
    .DIV_W         (DIV_W),
    .RX_FIFO_DEPTH (RX_FIFO_DEPTH),
    .TX_FIFO_DEPTH (TX_FIFO_DEPTH)
  ) dut (
    .PCLK      (clk),
    .PRESETn   (rst_n),
    .PSEL      (psel),
    .PENABLE   (penable),
    .PWRITE    (pwrite),
    .PADDR     (paddr),
    .PWDATA    (pwdata),
    .PSTRB     (pstrb),
    .PPROT     (3'b000),
    .PRDATA    (prdata),
    .PREADY    (pready),
    .PSLVERR   (pslverr),
    .rxd       (rxd),
    .txd       (txd),
    .cts_n     (cts_n),
    .rts_n     (rts_n),
    .status_o  (status_o),
    .error_o   (error_o),
    .rx_level_o(rx_level_o),
    .tx_level_o(tx_level_o),
    .cts_sync_o(cts_sync_o),
    .flow_en_o (flow_en_o),
    .cfg_active_o(cfg_active_o),
    .apb_illegal_o(apb_illegal_o),
    .irq       (irq)
  );

  // Functional-coverage monitor.  All observability inputs come from the
  // controller's explicit outputs; only the two FIFO push strobes (which are
  // internal by design) are tapped here.
  wire tb_illegal_ro = psel && penable && pwrite &&
                       ((paddr == ADDR_STATUS)      ||
                        (paddr == ADDR_RXDATA)      ||
                        (paddr == ADDR_RX_FIFO_LEVEL) ||
                        (paddr == ADDR_TX_FIFO_LEVEL) ||
                        (paddr == ADDR_FLOW));
  wire tb_illegal_mis = psel && penable && (paddr[1:0] != 2'b00);

  uart_fcov u_fcov (
    .clk         (clk),
    .rst_n       (rst_n),
    .cfg_data    (cfg_active_o[1:0]),
    .cfg_parity  (cfg_active_o[3:2]),
    .cfg_stop    (cfg_active_o[5:4]),
    .tx_push     (dut.tx_fifo_push),
    .rx_push     (dut.rx_fifo_push),
    .rx_data     (dut.rx_core_data),
    .e_par       (dut.e_par),
    .e_frm       (dut.e_frm),
    // The reported overrun condition is "core overrun OR RX FIFO full drop"
    // (the same condition that sets ERROR[2]); the core alone never overruns
    // because its byte is always acknowledged.
    .e_ovr       (dut.e_ovr || dut.fifo_overrun),
    .e_brk       (dut.e_brk),
    .rx_level    (rx_level_o),
    .tx_level    (tx_level_o),
    .rx_full     (status_o[ST_RX_FIFO_FULL_BIT]),
    .tx_full     (status_o[ST_TX_FIFO_FULL_BIT]),
    .cfg_pending (status_o[ST_CFG_PENDING_BIT]),
    .flow_en     (flow_en_o),
    .cts_sync    (cts_sync_o),
    .rts_n       (rts_n),
    .apb_illegal (apb_illegal_o),
    .illegal_ro  (tb_illegal_ro),
    .illegal_mis (tb_illegal_mis),
    .iir_byte    (8'h01),      // 16550 bridge not instantiated in this TB
    .lsr_byte    (8'h00)
  );

  // --------------------------------------------------------------------------
  // Scoreboard counters
  // --------------------------------------------------------------------------
  integer pass_cnt = 0;
  integer fail_cnt = 0;

  task automatic check(input logic cond, input string msg);
    if (cond) begin
      pass_cnt = pass_cnt + 1;
    end else begin
      fail_cnt = fail_cnt + 1;
      $display("  [FAIL] %s  (t=%0t)", msg, $time);
    end
  endtask

  // --------------------------------------------------------------------------
  // APB4 access tasks (SETUP then ACCESS phase; zero-wait-state slave).
  // Stimulus driven on negedge to avoid races with the posedge-sampled DUT.
  // --------------------------------------------------------------------------
  task automatic bus_write_strb(input logic [7:0] a, input logic [31:0] d,
                                input logic [3:0] strb);
    @(negedge clk);                 // SETUP phase
    psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
    paddr = a; pwdata = d; pstrb = strb;
    @(negedge clk);                 // ACCESS phase asserted
    penable = 1'b1;
    @(negedge clk);                 // one posedge with PSEL&PENABLE -> write done
    psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;
  endtask

  task automatic bus_write(input logic [7:0] a, input logic [31:0] d);
    bus_write_strb(a, d, 4'hF);
  endtask

  // Same timing, but also report PSLVERR sampled while ACCESS completes.
  task automatic bus_write_chk(input logic [7:0] a, input logic [31:0] d,
                               input logic [3:0] strb, output logic err);
    @(negedge clk);
    psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
    paddr = a; pwdata = d; pstrb = strb;
    @(negedge clk);
    penable = 1'b1;
    @(posedge clk);
    err = pslverr;
    @(negedge clk);
    psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;
  endtask

  task automatic bus_read_chk(input logic [7:0] a, output logic [31:0] d,
                              output logic err);
    @(negedge clk);
    psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
    @(negedge clk);
    penable = 1'b1;
    @(posedge clk);
    d = prdata;
    err = pslverr;
    @(negedge clk);
    psel = 1'b0; penable = 1'b0;
  endtask

  task automatic bus_read(input logic [7:0] a, output logic [31:0] d);
    @(negedge clk);                 // SETUP phase
    psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
    @(negedge clk);                 // ACCESS phase starts
    penable = 1'b1;
    @(posedge clk);                 // transfer completes on this edge: PRDATA
    d = prdata;                     // must be sampled *before* the edge's updates
    @(negedge clk);                 // (an RXDATA read pops the FIFO on that edge)
    psel = 1'b0; penable = 1'b0;
  endtask

  // --------------------------------------------------------------------------
  // Helpers
  // --------------------------------------------------------------------------
  function automatic logic [7:0] dmask(input int nbits);
    return 8'hFF >> (8 - nbits);
  endfunction

  // parity bit a *correct* transmitter would send for this payload
  function automatic logic gen_parity(input logic [7:0] d, input int nbits,
                                      input logic [1:0] pmode);
    logic p;
    p = 1'b0;
    for (int i = 0; i < 8; i++)
      if (i < nbits) p = p ^ d[i];
    return (pmode == PAR_ODD) ? ~p : p;
  endfunction

  // Map the nstop argument to the 2-bit CONFIG.STOP field.
  //   nstop = 1 -> 1 stop bit, 2 -> 2 stop bits, 3 -> 1.5 stop bits (sentinel)
  function automatic logic [1:0] stopsel(input int nstop);
    case (nstop)
      2:       return STOP_2;    // 2'd2
      3:       return STOP_1_5;  // 2'd1
      default: return STOP_1;    // 2'd0
    endcase
  endfunction

  // Wait until a programmed CONFIG/BAUD update has become active.  The new
  // value is only latched when both directions are idle with empty FIFOs, so
  // software must observe STATUS.CFG_PENDING before using the new format.
  task automatic wait_cfg_applied(input string tag);
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (rd[ST_CFG_PENDING_BIT] && wd < LONG_TIMEOUT);
    check(rd[ST_CFG_PENDING_BIT] === 1'b0,
          $sformatf("%s: CONFIG/BAUD never became active", tag));
  endtask

  // Read out any buffered RX byte(s) so the FIFO starts empty.
  task automatic drain_rx();
    logic [31:0] rd;
    integer g;
    g = 0;
    bus_read(ADDR_STATUS, rd);
    while (rd[ST_RX_VALID_BIT] && g < RX_FIFO_DEPTH) begin
      bus_read(ADDR_RXDATA, rd);
      bus_read(ADDR_STATUS, rd);
      g = g + 1;
    end
  endtask

  // Configure the controller: data bits (5..8), parity mode, stop bits.
  task automatic configure(input int nbits, input logic [1:0] pmode,
                           input int nstop);
    logic [5:0] cfg;
    logic [1:0] dsel;
    dsel = 2'(nbits - 5);
    cfg  = {stopsel(nstop), pmode, dsel};
    drain_rx();                              // a full RX FIFO blocks the apply
    bus_write(ADDR_BAUD,   DIV);
    bus_write(ADDR_CONFIG, {26'h0, cfg});
    bus_write(ADDR_ERROR,  32'hF);           // clear any stale error flags
    bus_write(ADDR_CTRL,   (1 << CTRL_RX_EN_BIT) | (1 << CTRL_TX_EN_BIT));
    wait_cfg_applied("configure");
  endtask

  // --------------------------------------------------------------------------
  // Part A : send one byte through TX, receive via loopback, self-check
  // --------------------------------------------------------------------------
  task automatic send_check(input logic [7:0] data, input int nbits,
                            input string tag);
    logic [31:0] rd;
    logic [7:0]  exp, got;
    integer      wd;
    exp = data & dmask(nbits);

    // wait for TX ready
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_TX_READY_BIT] && wd < TIMEOUT);

    bus_write(ADDR_TXDATA, {24'h0, data});

    // wait for RX to present a byte
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_RX_VALID_BIT] && wd < TIMEOUT);

    if (wd >= TIMEOUT) begin
      check(1'b0, $sformatf("%s: RX_VALID timeout (data=%02h)", tag, data));
    end else begin
      bus_read(ADDR_RXDATA, rd);
      got = rd[7:0];
      check(got === exp,
            $sformatf("%s: got %02h exp %02h (data=%02h nbits=%0d)",
                      tag, got, exp, data, nbits));

      // verify no spurious errors on a clean transfer
      bus_read(ADDR_ERROR, rd);
      check(rd[3:0] === 4'h0,
            $sformatf("%s: unexpected error flags %01h", tag, rd[3:0]));
    end
  endtask

  // FCR value: {tx_wm_idx, rx_wm_idx, tx_clear, rx_clear}
  function automatic logic [31:0] fcr(input logic [1:0] tx_wm,
                                      input logic [1:0] rx_wm,
                                      input logic tx_clr, input logic rx_clr);
    return {26'h0, tx_wm, rx_wm, tx_clr, rx_clr};
  endfunction

  // Queue one byte for transmission: poll TX_READY, then write TXDATA.
  // Unlike send_check() this does not wait for the byte to be received.
  task automatic push_byte(input logic [7:0] data);
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_TX_READY_BIT] && wd < TIMEOUT);
    bus_write(ADDR_TXDATA, {24'h0, data});
  endtask

  // Wait for at least one byte to be available in the RX FIFO.
  task automatic recv_ready();
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_RX_VALID_BIT] && wd < TIMEOUT);
    check(rd[ST_RX_VALID_BIT] === 1'b1, "recv_ready: RX timeout");
  endtask

  // Wait for a received byte and compare it against the expected value.
  task automatic recv_check(input logic [7:0] exp, input string tag);
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_RX_VALID_BIT] && wd < TIMEOUT);
    if (wd >= TIMEOUT) begin
      check(1'b0, $sformatf("%s: RX timeout, exp %02h", tag, exp));
    end else begin
      bus_read(ADDR_RXDATA, rd);
      check(rd[7:0] === exp, $sformatf("%s: got %02h exp %02h", tag, rd[7:0], exp));
    end
  endtask

  // --------------------------------------------------------------------------
  // Part B : bit-level RX injection for error tests
  // --------------------------------------------------------------------------
  task automatic serial_bit(input logic b);
    rx_inject = b;
    repeat (BIT_CLKS) @(posedge clk);
  endtask

  task automatic serial_half(input logic b);  // half bit period
    rx_inject = b;
    repeat (BIT_CLKS/2) @(posedge clk);
  endtask

  // Drive a full frame directly onto RX with optional corruption.
  //   nstop: 1 -> 1 stop, 2 -> 2 stop, 3 -> 1.5 stop (full + half)
  task automatic inject_frame(input logic [7:0] data, input int nbits,
                              input logic [1:0] pmode, input int nstop,
                              input logic bad_parity, input logic bad_stop);
    logic par;
    serial_bit(1'b0);                        // start
    for (int i = 0; i < nbits; i++)
      serial_bit(data[i]);                   // data LSB first
    if (pmode == PAR_EVEN || pmode == PAR_ODD) begin
      par = gen_parity(data, nbits, pmode);
      if (bad_parity) par = ~par;
      serial_bit(par);
    end
    // stop bit(s)
    serial_bit(bad_stop ? 1'b0 : 1'b1);      // first stop bit
    if (nstop == 2)      serial_bit(1'b1);   // second full stop bit
    else if (nstop == 3) serial_half(1'b1);  // trailing half stop bit (1.5)
    rx_inject = 1'b1;                         // return to idle
  endtask

  // Drive a break: hold the line low well beyond the receiver's break
  // threshold (~12.5 bit periods).  16 bit periods (256 oversample ticks)
  // clears the 200-tick threshold with margin.  (nbits/pmode/nstop are kept
  // for call-site compatibility; a break is independent of frame format.)
  task automatic inject_break(input int nbits, input logic [1:0] pmode,
                              input int nstop);
    if (nbits == 0 && pmode == 0 && nstop == 0) ; // silence unused warnings
    rx_inject = 1'b0;
    repeat (16*BIT_CLKS) @(posedge clk);
    rx_inject = 1'b1;
    repeat (3*BIT_CLKS) @(posedge clk);      // idle recovery
  endtask

  // wait for the RX engine to finish and errors to settle
  task automatic settle(input int nbits, input int nstop);
    int total;
    total = 2 + nbits + nstop + 4;
    repeat (total*BIT_CLKS) @(posedge clk);
  endtask

  // --------------------------------------------------------------------------
  // Data patterns: all-0, all-1 and common streams
  // --------------------------------------------------------------------------
  localparam int NPAT = 12;
  logic [7:0] pat [0:NPAT-1];
  initial begin
    pat[0]  = 8'h00;  // all zeros
    pat[1]  = 8'hFF;  // all ones
    pat[2]  = 8'h55;  // alternating
    pat[3]  = 8'hAA;  // alternating
    pat[4]  = 8'hA5;
    pat[5]  = 8'h5A;
    pat[6]  = 8'h0F;
    pat[7]  = 8'hF0;
    pat[8]  = 8'h3C;
    pat[9]  = 8'h81;
    pat[10] = 8'h55; // "U"
    pat[11] = 8'h54; // "T"
  end

  // --------------------------------------------------------------------------
  // Main stimulus
  // --------------------------------------------------------------------------
  integer nbits, nstop, pidx, sidx;
  logic [1:0] pmode;
  logic [31:0] rd;
  string cfgtag;

  initial begin
    // waveform dump
    $dumpfile("sim/uart_top_tb.vcd");
    $dumpvars(0, uart_top_tb);

    psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
    paddr = 8'h0; pwdata = 32'h0; pstrb = 4'h0;

    // reset
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (5) @(negedge clk);

    $display("==============================================================");
    $display(" UART controller testbench  (DIV=%0d, BIT_CLKS=%0d)", DIV, BIT_CLKS);
    $display("==============================================================");

    // ---------------- Part A : configuration sweep ----------------
    $display("-- Part A: configuration sweep (loopback) --");
    inject_mode = 1'b0;
    for (nbits = 5; nbits <= 8; nbits++) begin
      for (pmode = 0; pmode <= 2; pmode++) begin
        // stop bits: 1, 1.5 (sentinel 3), 2
        for (sidx = 0; sidx < 3; sidx++) begin
          nstop = (sidx == 0) ? 1 : (sidx == 1) ? 3 : 2;
          cfgtag = $sformatf("cfg d%0d %s s%s", nbits,
                     (pmode==0)?"N":((pmode==1)?"E":"O"),
                     (nstop==1)?"1":(nstop==3)?"1.5":"2");
          configure(nbits, pmode[1:0], nstop);
          for (pidx = 0; pidx < NPAT; pidx++)
            send_check(pat[pidx], nbits, cfgtag);
        end
      end
    end

    // ---------------- Part B : error detection ----------------
    $display("-- Part B: error-detection tests --");

    // Use a representative 8-bit even-parity, 1 stop config
    inject_mode = 1'b1;
    rx_inject   = 1'b1;
    configure(8, PAR_EVEN, 1);
    repeat (4) @(negedge clk);

    // (1) parity error
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h5A, 8, PAR_EVEN, 1, /*bad_parity*/1'b1, /*bad_stop*/1'b0);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_PARITY_BIT] === 1'b1, "parity error not flagged");
    check(rd[ERR_FRAME_BIT]  === 1'b0, "unexpected frame error w/ parity");

    // (2) framing error (stop bit low)
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h3C, 8, PAR_EVEN, 1, 1'b0, /*bad_stop*/1'b1);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b1, "framing error not flagged");

    // (3) break condition
    bus_write(ADDR_ERROR, 32'hF);
    inject_break(8, PAR_EVEN, 1);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_BREAK_BIT] === 1'b1, "break not flagged");

    // (4) overrun: deliver RX_FIFO_DEPTH frames without reading any of them,
    //     then one more frame.  The FIFO absorbs the first DEPTH bytes and the
    //     surplus byte is dropped, setting ERROR[OVERRUN].
    bus_write(ADDR_ERROR, 32'hF);
    drain_rx();
    for (int i = 0; i < RX_FIFO_DEPTH; i++) begin
      inject_frame(8'h40 + i[7:0], 8, PAR_EVEN, 1, 1'b0, 1'b0);
      settle(8, 1);
    end
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_FIFO_FULL_BIT] === 1'b1, "RX FIFO not full after RX_FIFO_DEPTH frames");
    inject_frame(8'h42, 8, PAR_EVEN, 1, 1'b0, 1'b0);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_OVERRUN_BIT] === 1'b1, "overrun not flagged");

    // (5) W1C: clearing ERROR actually clears it
    bus_write(ADDR_ERROR, 32'hF);
    bus_read(ADDR_ERROR, rd);
    check(rd[3:0] === 4'h0, "W1C failed to clear error register");

    // (6) 2-stop-bit framing error (first stop bit low)
    configure(8, PAR_NONE, 2);
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h55, 8, PAR_NONE, 2, 1'b0, /*bad_stop*/1'b1);
    settle(8, 2);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b1, "2-stop framing error not flagged");

    // ---------------- Part C : register / feature coverage ----------------
    $display("-- Part C: register and feature tests --");

    // (C1) CTRL[RST_ERR] clears all error flags in one shot
    configure(8, PAR_NONE, 1);
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h00, 8, PAR_NONE, 1, 1'b0, /*bad_stop*/1'b1); // framing error
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[3:0] !== 4'h0, "expected error flags before RST_ERR");
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|(1<<CTRL_RST_ERR_BIT));
    bus_read(ADDR_ERROR, rd);
    check(rd[3:0] === 4'h0, "CTRL[RST_ERR] did not clear error flags");

    // (C2) IEN register read/write and level interrupt on RX_VALID
    inject_mode = 1'b0;                        // back to loopback
    configure(8, PAR_NONE, 1);
    drain_rx();                                // ensure RX buffer empty
    bus_write(ADDR_IEN, 32'h4);                // enable RX_VALID interrupt
    bus_read(ADDR_IEN, rd);
    check(rd[3:0] === 4'h4, "IEN register readback mismatch");
    check(irq === 1'b0, "IRQ asserted unexpectedly (idle)");
    send_check(8'hC3, 8, "irq-src");
    // send_check drains RXDATA, so rx_valid (and thus irq) is deasserted again
    check(irq === 1'b0, "IRQ stuck after RXDATA read");
    bus_write(ADDR_IEN, 32'h0);

    // (C3) internal loopback mode (CTRL[LOOPBACK]) delivers TX->RX internally
    inject_mode = 1'b1;                        // force external line idle-high
    rx_inject   = 1'b1;
    bus_write(ADDR_BAUD,   DIV);
    bus_write(ADDR_CONFIG, {26'h0, 6'b00_00_11});
    bus_write(ADDR_ERROR,  32'hF);
    bus_write(ADDR_CTRL,   (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|(1<<CTRL_LOOPBACK_BIT));
    wait_cfg_applied("int-loopback");
    send_check(8'h96, 8, "int-loopback");
    send_check(8'hFF, 8, "int-loopback");
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)); // leave loopback
    inject_mode = 1'b0;

    // (C4) 2-stop-bit + parity: bad parity is flagged (delivered byte)
    configure(8, PAR_ODD, 2);
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'hA5, 8, PAR_ODD, 2, /*bad_parity*/1'b1, 1'b0);
    settle(8, 2);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_PARITY_BIT] === 1'b1, "2-stop parity error not flagged");

    // (C5) 2-stop-bit break: both stop bits low -> frame + break on 2nd stop
    bus_write(ADDR_ERROR, 32'hF);
    inject_break(8, PAR_ODD, 2);
    settle(8, 2);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b1, "2-stop frame error (break) not flagged");
    check(rd[ERR_BREAK_BIT] === 1'b1, "2-stop break not flagged");

    // (C5b) 1.5-stop injection: a good frame is received cleanly, and a frame
    //       whose stop bit is low is flagged as a framing error.
    configure(8, PAR_EVEN, 3);                 // 1.5 stop bits
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h96, 8, PAR_EVEN, 3, 1'b0, 1'b0);   // clean 1.5-stop frame
    settle(8, 3);
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_VALID_BIT] === 1'b1, "1.5-stop frame not received");
    bus_read(ADDR_RXDATA, rd);
    check(rd[7:0] === 8'h96, "1.5-stop frame data wrong");
    bus_read(ADDR_ERROR, rd);
    check(rd[3:0] === 4'h0, "1.5-stop clean frame flagged an error");
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h96, 8, PAR_EVEN, 3, 1'b0, /*bad_stop*/1'b1);
    settle(8, 3);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b1, "1.5-stop framing error not flagged");
    inject_mode = 1'b0;

    // (C6) drive TX fully to idle with nothing pending (stop -> IDLE path)
    inject_mode = 1'b0;
    configure(8, PAR_NONE, 1);
    drain_rx();
    send_check(8'h5A, 8, "tx-idle");
    begin
      integer wd2;
      wd2 = 0;
      do begin bus_read(ADDR_STATUS, rd); wd2 = wd2 + 1; end
        while (rd[ST_TX_BUSY_BIT] && wd2 < TIMEOUT);
      check(rd[ST_TX_BUSY_BIT] === 1'b0, "TX did not return to idle");
    end

    // ---------------- Part D : datapath toggle coverage ----------------
    // Drive the wide buses with varied values so their upper bits toggle.
    $display("-- Part D: datapath toggle coverage --");
    inject_mode = 1'b0;

    // (D1) full-width BAUD_DIV register read/write (toggles all 16 divisor bits)
    bus_write(ADDR_BAUD, 32'h0000FFFF);
    wait_cfg_applied("baud-wide");
    bus_read (ADDR_BAUD, rd);
    check(rd[15:0] === 16'hFFFF, "BAUD_DIV wide readback");
    bus_write(ADDR_BAUD, 32'h0000AAAA);
    wait_cfg_applied("baud-alt");
    bus_read (ADDR_BAUD, rd);
    check(rd[15:0] === 16'hAAAA, "BAUD_DIV alt readback");

    // (D2) run the baud counter at a large divisor so its high bits toggle.
    //      The generator free-runs while enabled, so no transfer is needed.
    configure(8, PAR_NONE, 1);
    bus_write(ADDR_BAUD, 16'd512);        // cnt counts 0..511 -> toggles [8:0]
    wait_cfg_applied("baud-slow");
    repeat (1100) @(posedge clk);         // let the counter wrap a few times
    bus_write(ADDR_BAUD, DIV);            // restore fast divisor
    wait_cfg_applied("baud-restore");

    // (D3) single-bit W1C: clear only FRAME, leaving BREAK set.
    //      A break holds the line low long enough to raise BOTH a framing
    //      error (from the FSM) and a break (from the timer).
    configure(8, PAR_NONE, 1);
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    bus_write(ADDR_ERROR, 32'hF);
    inject_break(8, PAR_NONE, 1);
    settle(8, 1);
    bus_read (ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b1 && rd[ERR_BREAK_BIT] === 1'b1,
          "break did not raise both FRAME and BREAK");
    bus_write(ADDR_ERROR, 32'h2);         // W1C: clear FRAME bit only
    bus_read (ADDR_ERROR, rd);
    check(rd[ERR_FRAME_BIT] === 1'b0, "single-bit W1C did not clear FRAME");
    check(rd[ERR_BREAK_BIT] === 1'b1, "single-bit W1C wrongly cleared BREAK");
    bus_write(ADDR_ERROR, 32'hF);
    inject_mode = 1'b0;

    // ---------------- Part E : APB error response + glitch filter ----------
    $display("-- Part E: APB PSLVERR and glitch-filter tests --");

    // (E1) PSLVERR asserts on an unmapped offset, and not on a valid one
    //      0x38 stays unmapped (0x20..0x2C are the FIFO/flow registers).
    @(negedge clk); psel=1'b1; penable=1'b0; pwrite=1'b0; paddr=8'h38;
    @(negedge clk); penable=1'b1;
    @(negedge clk);
    check(pslverr === 1'b1, "PSLVERR not asserted on unmapped read");
    psel=1'b0; penable=1'b0;
    @(negedge clk); psel=1'b1; penable=1'b0; pwrite=1'b0; paddr=ADDR_STATUS;
    @(negedge clk); penable=1'b1;
    @(negedge clk);
    check(pslverr === 1'b0, "PSLVERR wrongly asserted on valid read");
    psel=1'b0; penable=1'b0;

    // (E2) glitch filter rejects a short low spike but still accepts a frame
    inject_mode = 1'b1; rx_inject = 1'b1;
    configure(8, PAR_NONE, 1);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);
    repeat (4) @(negedge clk);
    rx_inject = 1'b0; repeat (2) @(posedge clk); rx_inject = 1'b1;  // 2-clk spike
    settle(8, 1);
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_VALID_BIT] === 1'b0, "glitch spuriously started a frame");
    bus_read(ADDR_ERROR, rd);
    check(rd[3:0] === 4'h0, "glitch produced error flags");
    // a clean frame after the glitch is still received correctly
    inject_frame(8'h5A, 8, PAR_NONE, 1, 1'b0, 1'b0);
    settle(8, 1);
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_VALID_BIT] === 1'b1, "no RX after glitch (filter too aggressive)");
    bus_read(ADDR_RXDATA, rd);
    check(rd[7:0] === 8'h5A, "wrong byte after glitch");
    inject_mode = 1'b0;

    // ---------------- Part F : APB byte-lane gating ----------------
    $display("-- Part F: APB PSTRB lane gating --");

    // (F1) TXDATA is in byte lane 0.  A write that strobes only lane 1 must
    //      not start a transmission (and must not transmit the zero RMW data).
    configure(8, PAR_NONE, 1);
    drain_rx();
    bus_write_strb(ADDR_TXDATA, 32'h0000AA00, 4'h2);
    repeat (20*BIT_CLKS) @(posedge clk);
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_TX_BUSY_BIT] === 1'b0, "TXDATA upper-lane write started TX");
    check(rd[ST_RX_VALID_BIT] === 1'b0, "TXDATA upper-lane write transmitted data");
    drain_rx();
    send_check(8'hA5, 8, "pstrb-lane0-txdata");

    // (F2) ERROR is in byte lane 0.  A write that strobes only lane 1 must not
    //      clear sticky flags; a lane-0 write must still perform W1C.
    configure(8, PAR_EVEN, 1);
    inject_mode = 1'b1; rx_inject = 1'b1;
    repeat (4) @(negedge clk);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);
    inject_frame(8'h5A, 8, PAR_EVEN, 1, 1'b1, 1'b0);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_PARITY_BIT] === 1'b1, "PSTRB setup: parity error not set");
    bus_write_strb(ADDR_ERROR, 32'hF, 4'h2);   // lane 1 only: no clear
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_PARITY_BIT] === 1'b1,
          "ERROR upper-lane write spuriously cleared flags");
    bus_write_strb(ADDR_ERROR, 32'h1, 4'h1);   // lane 0: clear parity
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_PARITY_BIT] === 1'b0,
          "ERROR lane-0 W1C did not clear parity");
    drain_rx();
    inject_mode = 1'b0;

    // ---------------- Part G : RX FIFO depth, order and overrun -----------
    // A DEPTH-entry RX FIFO is a new capability: the old one-byte buffer could
    // not hold more than one byte, so this part cannot pass on the old design.
    $display("-- Part G: RX FIFO depth / level register --");
    inject_mode = 1'b0;                       // external TX->RX loopback
    configure(8, PAR_NONE, 1);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);

    // (G1) fill the FIFO without reading RXDATA
    for (int i = 0; i < RX_FIFO_DEPTH; i++)
      push_byte(8'h80 + i[7:0]);

    begin
      integer      wd;
      logic [31:0] lvl;
      wd  = 0;
      lvl = 32'h0;
      do begin
        bus_read(ADDR_RX_FIFO_LEVEL, lvl);
        wd = wd + 1;
      end while ((lvl != RX_FIFO_DEPTH) && (wd < LONG_TIMEOUT));
      check(lvl === RX_FIFO_DEPTH,
            $sformatf("RX_FIFO_LEVEL=%0d exp %0d", lvl, RX_FIFO_DEPTH));
      bus_read(ADDR_STATUS, rd);
      check(rd[ST_RX_FIFO_FULL_BIT] === 1'b1, "STATUS.RX_FIFO_FULL not set");
    end

    // (G2) one more byte while full: dropped, overrun flagged, level unchanged
    push_byte(8'hFE);
    settle(8, 1);
    bus_read(ADDR_ERROR, rd);
    check(rd[ERR_OVERRUN_BIT] === 1'b1, "17th RX byte did not set overrun");
    bus_read(ADDR_RX_FIFO_LEVEL, rd);
    check(rd === RX_FIFO_DEPTH, "RX level changed after dropped byte");

    // (G3) all DEPTH bytes arrive in order (FIFO, not a single buffer)
    for (int i = 0; i < RX_FIFO_DEPTH; i++) begin
      bus_read(ADDR_RXDATA, rd);
      check(rd[7:0] === (8'h80 + i[7:0]),
            $sformatf("RX FIFO order: got %02h exp %02h", rd[7:0], 8'h80 + i[7:0]));
    end
    bus_read(ADDR_RX_FIFO_LEVEL, rd);
    check(rd === 32'h0, "RX level not 0 after draining the FIFO");
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_FIFO_FULL_BIT] === 1'b0, "STATUS.RX_FIFO_FULL stuck");
    bus_write(ADDR_ERROR, 32'hF);

    // ---------------- Part H : TX FIFO + hardware flow control -------------
    $display("-- Part H: TX FIFO depth and hardware flow control --");
    inject_mode = 1'b0;                       // external TX->RX loopback
    configure(8, PAR_NONE, 1);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);

    // (H1) Hold CTS deasserted (cts_n=1 = "not clear to send") so the core
    //      cannot consume anything, then fill the TX FIFO.  DEPTH writes fit;
    //      the extra write while full must be dropped.
    cts_n = 1'b1;
    bus_write(ADDR_FCR,  32'h0);              // watermark index 0 (rx_wm=1)
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|
                         (1<<CTRL_FLOW_EN_BIT));
    repeat (4) @(negedge clk);
    for (int i = 0; i < TX_FIFO_DEPTH; i++)
      push_byte(8'h30 + i[7:0]);
    bus_write(ADDR_TXDATA, {24'h0, 8'hF0});   // FIFO full, no pop: dropped
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === TX_FIFO_DEPTH, $sformatf("TX level %0d exp %0d", rd, TX_FIFO_DEPTH));
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_TX_READY_BIT]    === 1'b0, "TX_READY set while TX FIFO full");
    check(rd[ST_TX_FIFO_FULL_BIT]=== 1'b1, "STATUS.TX_FIFO_FULL not set");
    check(status_o === rd[6:0], "status_o does not mirror STATUS");
    check(flow_en_o === 1'b1, "flow_en_o not set after CTRL.FLOW_EN");
    bus_read(ADDR_FLOW, rd);
    check(rd[2] === 1'b1, "FLOW.flow_en not set");
    check(rd[0] === 1'b1, "FLOW.cts_sync not following stalled cts_n");
    check(rd[1] === 1'b0, "FLOW.rts_n should be asserted (RX FIFO empty)");
    check(rts_n === 1'b0, "RTS not asserted while ready to receive");

    // (H2) CTS held deasserted for 20 bit periods: nothing may leave the FIFO
    repeat (20*BIT_CLKS) @(posedge clk);
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === TX_FIFO_DEPTH, "TX level decreased while CTS stalled");
    check(txd === 1'b1, "line left idle-high while CTS stalled");

    // (H3) CTS asserted (cts_n=0): every queued byte leaves, in order
    cts_n = 1'b0;
    for (int i = 0; i < TX_FIFO_DEPTH; i++)
      recv_check(8'h30 + i[7:0], "tx-fifo-flow");
    begin
      integer wd;
      wd = 0;
      do begin bus_read(ADDR_TX_FIFO_LEVEL, rd); wd = wd + 1; end
        while ((rd != 0) && (wd < LONG_TIMEOUT));
      check(rd === 32'h0, "TX FIFO not drained after flow-control release");
    end

    // (H4) A write that lands on the same cycle as a pop from a FULL FIFO
    //      must be accepted (the freed slot takes the new byte), not dropped.
    cts_n = 1'b1;
    repeat (4) @(negedge clk);
    for (int i = 0; i < TX_FIFO_DEPTH; i++)
      push_byte(8'h50 + i[7:0]);
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === TX_FIFO_DEPTH, "TX FIFO not full before same-cycle test");

    // cts_sync is registered, so the first pop happens two posedges after
    // cts_n falls.  Align the APB ACCESS phase onto exactly that edge.
    @(negedge clk); cts_n = 1'b0;             // N0
    @(posedge clk);                           // P1: cts_meta <- 0
    @(negedge clk);                           // APB SETUP
    psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
    paddr = ADDR_TXDATA; pwdata = 32'h0000_00E7; pstrb = 4'h1;
    @(posedge clk);                           // P2: cts_sync <- 0
    @(negedge clk); penable = 1'b1;           // APB ACCESS
    @(posedge clk);                           // P3: pop (core) + push (APB)
    @(negedge clk); psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === TX_FIFO_DEPTH,
          $sformatf("same-cycle push/pop: level %0d exp %0d", rd, TX_FIFO_DEPTH));
    for (int i = 0; i < TX_FIFO_DEPTH; i++)
      recv_check(8'h50 + i[7:0], "same-cycle-pushpop");
    recv_check(8'hE7, "same-cycle-pushpop");  // would be lost if dropped
    begin
      integer wd;
      wd = 0;
      do begin bus_read(ADDR_TX_FIFO_LEVEL, rd); wd = wd + 1; end
        while ((rd != 0) && (wd < LONG_TIMEOUT));
      check(rd === 32'h0, "TX FIFO not empty after same-cycle test");
    end

    // (H5) RX watermark drives RTS: with rx_wm==1 a single buffered byte must
    //      deassert RTS (drive it high) so the peer stops sending.
    drain_rx();
    bus_write(ADDR_FCR,  32'h0);              // RX watermark index 0 -> 1
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|
                         (1<<CTRL_FLOW_EN_BIT));
    repeat (4) @(negedge clk);
    check(rts_n === 1'b0, "RTS not asserted with empty RX FIFO");
    inject_mode = 1'b1; rx_inject = 1'b1;
    inject_frame(8'h7E, 8, PAR_NONE, 1, 1'b0, 1'b0);
    settle(8, 1);
    check(rts_n === 1'b1, "RTS did not deassert at the RX watermark");
    bus_read(ADDR_FLOW, rd);
    check(rd[1] === 1'b1, "FLOW.rts_n not deasserted at watermark");
    bus_read(ADDR_RX_FIFO_LEVEL, rd);
    check(rd === 32'h1, "RX level not 1 at watermark");
    drain_rx();
    repeat (2) @(posedge clk);
    check(rts_n === 1'b0, "RTS did not reassert after draining RX FIFO");

    // restore defaults: flow control off, CTS idle, FIFOs empty
    inject_mode = 1'b0;
    cts_n = 1'b1;
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT));
    bus_write(ADDR_ERROR, 32'hF);

    // ---------------- Part I : shadowing + APB hardening ------------------
    $display("-- Part I: config shadowing and APB hardening --");

    // (I1) A CONFIG write while a frame is in flight must be deferred: the
    //      programmed value changes immediately, the active value only once
    //      both directions are idle with empty FIFOs.
    configure(8, PAR_NONE, 2);                 // 8-N-2 (longer frame)
    push_byte(8'hA5);
    begin
      integer wd;
      wd = 0;
      do begin bus_read(ADDR_STATUS, rd); wd = wd + 1; end
        while (!rd[ST_TX_BUSY_BIT] && wd < TIMEOUT);
      check(rd[ST_TX_BUSY_BIT] === 1'b1, "TX not busy before mid-frame write");
    end
    bus_write(ADDR_CONFIG, {26'h0, 6'b10_01_10});   // 7 data bits, even, 2 stop
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_CFG_PENDING_BIT] === 1'b1, "STATUS.CFG_PENDING not raised");
    check(status_o[ST_CFG_PENDING_BIT] === 1'b1, "status_o CFG_PENDING not set");
    check(cfg_active_o === 6'b10_00_11,       // still 8-N-2 (not 7-E-2)
          $sformatf("cfg_active_o changed mid-frame: %b", cfg_active_o));
    bus_read(ADDR_CONFIG, rd);
    check(rd[5:0] === 6'b10_01_10, "CONFIG readback does not show new value");
    recv_check(8'hA5, "shadow-mid-frame");     // drains the looped-back byte
    wait_cfg_applied("shadow-mid-frame");
    check(cfg_active_o === 6'b10_01_10,
          $sformatf("cfg_active_o not updated when idle: %b", cfg_active_o));
    configure(8, PAR_NONE, 1);                 // restore 8-N-1

    // (I2) Writes to read-only registers are rejected with PSLVERR and have
    //      no side effect.
    begin
      logic [7:0]  ro_list [0:3];
      logic [31:0] before_v, after_v;
      logic        err_w, err_r;
      ro_list[0] = ADDR_STATUS;
      ro_list[1] = ADDR_RX_FIFO_LEVEL;
      ro_list[2] = ADDR_TX_FIFO_LEVEL;
      ro_list[3] = ADDR_FLOW;
      for (int k = 0; k < 4; k++) begin
        bus_read(ro_list[k], before_v);
        bus_write_chk(ro_list[k], 32'hDEAD_BEEF, 4'hF, err_w);
        check(err_w === 1'b1,
              $sformatf("no PSLVERR on RO write @%02h", ro_list[k]));
        check(apb_illegal_o === 1'b1,
              $sformatf("apb_illegal_o low during RO write @%02h", ro_list[k]));
        bus_read(ro_list[k], after_v);
        check(after_v === before_v,
              $sformatf("RO register @%02h changed by write", ro_list[k]));
      end
      // RXDATA is read-only too: an illegal write must not pop the FIFO
      push_byte(8'hC7);
      recv_ready();
      bus_read(ADDR_RX_FIFO_LEVEL, before_v);
      check(before_v === 32'h1, "RXDATA test: RX FIFO not holding one byte");
      bus_write_chk(ADDR_RXDATA, 32'h0000_0055, 4'hF, err_w);
      check(err_w === 1'b1, "no PSLVERR on RXDATA write");
      bus_read(ADDR_RX_FIFO_LEVEL, before_v);
      check(before_v === 32'h1, "illegal RXDATA write popped the FIFO");
      bus_read(ADDR_RXDATA, after_v);
      check(after_v[7:0] === 8'hC7, "RXDATA write corrupted the FIFO head");
      // a legal read must not raise PSLVERR
      bus_read_chk(ADDR_STATUS, after_v, err_r);
      check(err_r === 1'b0, "PSLVERR asserted on a legal read");
    end

    // (I3) Misaligned accesses are rejected without side effects.
    begin
      logic [31:0] before_v, after_v;
      logic        err;
      bus_read(ADDR_CONFIG, before_v);
      bus_write_chk(8'h05, 32'h0000_0000, 4'hF, err);   // CONFIG + 1
      check(err === 1'b1, "no PSLVERR on misaligned write");
      bus_read(ADDR_CONFIG, after_v);
      check(after_v === before_v, "misaligned write modified CONFIG");
      bus_read_chk(8'h21, after_v, err);                // misaligned read
      check(err === 1'b1, "no PSLVERR on misaligned read (0x21)");
      bus_write_chk(8'h38, 32'h0, 4'hF, err);           // still unmapped
      check(err === 1'b1, "no PSLVERR on unmapped write (0x38)");
    end

    // (I4) CTRL[RST_ERR] is a strobe and must read back 0.
    begin
      logic [31:0] before_v, after_v;
      bus_read(ADDR_CTRL, before_v);
      bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|
                           (1<<CTRL_RST_ERR_BIT));
      bus_read(ADDR_CTRL, after_v);
      check(after_v[3] === 1'b0, "CTRL.RST_ERR read back as 1");
      check(after_v[1:0] === before_v[1:0], "CTRL write corrupted TX_EN/RX_EN");
      configure(8, PAR_NONE, 1);
    end
    bus_write(ADDR_ERROR, 32'hF);

    // ---------------- Part J : FCR watermarks and FIFO clear pulses -------
    $display("-- Part J: FCR watermark indexes and FIFO clear pulses --");
    configure(8, PAR_NONE, 1);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);

    // (J1) The TX watermark index sets the TX-level interrupt threshold.
    //      Hold three bytes in the TX FIFO with flow control stalled.
    cts_n = 1'b1;
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT)|
                         (1<<CTRL_FLOW_EN_BIT));
    repeat (4) @(negedge clk);
    for (int i = 0; i < 3; i++) push_byte(8'h60 + i[7:0]);
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === 32'h3, $sformatf("TX level %0d (exp 3) before watermark test", rd));
    bus_write(ADDR_IEN, 32'h20);                     // TX-level source only
    bus_write(ADDR_FCR, fcr(2'd0, 2'd0, 1'b0, 1'b0));
    check(irq === 1'b0, "TX-level IRQ fired with 3 queued bytes at wm=0");
    bus_write(ADDR_FCR, fcr(2'd1, 2'd1, 1'b0, 1'b0));
    check(irq === 1'b0, "TX-level IRQ fired with 3 queued bytes at wm=1");
    bus_write(ADDR_FCR, fcr(2'd2, 2'd2, 1'b0, 1'b0));
    check(irq === 1'b1, "TX-level IRQ missing with 3 queued bytes at wm=4");
    bus_write(ADDR_FCR, fcr(2'd3, 2'd3, 1'b0, 1'b0));
    check(irq === 1'b1, "TX-level IRQ missing with 3 queued bytes at wm=14");
    // an FCR write that does not strobe byte lane 0 must change nothing
    bus_write_strb(ADDR_FCR, fcr(2'd0, 2'd0, 1'b0, 1'b0), 4'h2);
    check(irq === 1'b1, "FCR upper-lane write changed the watermark");
    bus_write(ADDR_IEN, 32'h0);

    // (J2) The RX watermark index sets the RTS threshold
    inject_mode = 1'b1; rx_inject = 1'b1;
    drain_rx();
    bus_write(ADDR_FCR, fcr(2'd0, 2'd0, 1'b0, 1'b0));   // rx_wm = 1
    repeat (2) @(negedge clk);
    check(rts_n === 1'b0, "RTS not asserted with an empty RX FIFO (wm=1)");
    inject_frame(8'h6A, 8, PAR_NONE, 1, 1'b0, 1'b0);
    settle(8, 1);
    check(rts_n === 1'b1, "RTS not deasserted at rx_wm=1");
    bus_write(ADDR_FCR, fcr(2'd0, 2'd2, 1'b0, 1'b0));   // rx_wm = 8
    repeat (2) @(negedge clk);
    check(rts_n === 1'b0, "RTS deasserted at rx_wm=8 with one byte");
    bus_read(ADDR_RX_FIFO_LEVEL, rd);
    check(rd === 32'h1, "RX level must remain 1 across the watermark change");

    // (J3) RX FIFO clear pulse
    bus_write(ADDR_FCR, fcr(2'd0, 2'd1, 1'b0, 1'b1));
    bus_read(ADDR_RX_FIFO_LEVEL, rd);
    check(rd === 32'h0, "FCR RX clear did not empty the RX FIFO");
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_RX_VALID_BIT] === 1'b0, "RX_VALID set after the RX clear");

    // (J4) TX FIFO clear pulse
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === 32'h3, $sformatf("TX level %0d (exp 3) before the TX clear", rd));
    bus_write(ADDR_FCR, fcr(2'd0, 2'd0, 1'b1, 1'b0));
    bus_read(ADDR_TX_FIFO_LEVEL, rd);
    check(rd === 32'h0, "FCR TX clear did not empty the TX FIFO");
    bus_read(ADDR_STATUS, rd);
    check(rd[ST_TX_READY_BIT] === 1'b1, "TX_READY not set after the TX clear");
    check(rd[ST_TX_FIFO_FULL_BIT] === 1'b0, "TX_FIFO_FULL stuck after the clear");

    // restore: flow control off, CTS idle, empty FIFOs
    inject_mode = 1'b0;
    cts_n = 1'b1;
    bus_write(ADDR_CTRL, (1<<CTRL_RX_EN_BIT)|(1<<CTRL_TX_EN_BIT));
    bus_write(ADDR_FCR, 32'h0);
    drain_rx();
    bus_write(ADDR_ERROR, 32'hF);

    // ---------------- summary ----------------
    $display("==============================================================");
    $display(" RESULT: %0d passed, %0d failed", pass_cnt, fail_cnt);
    $display("==============================================================");
    if (fail_cnt != 0)
      $fatal(1, "TESTBENCH FAILED");
    else
      $display("ALL TESTS PASSED");
    $finish;
  end

  // Global watchdog
  initial begin
    #(30000*BIT_CLKS*10);  // generous upper bound (ns)
    $display("[FATAL] global timeout");
    $fatal(1, "GLOBAL TIMEOUT");
  end

`ifdef VERILATOR
`ifdef UART_COVERAGE
  final begin
    $c("VerilatedCov::write(\"coverage.dat\");");
  end
`endif
`endif

endmodule : uart_top_tb
