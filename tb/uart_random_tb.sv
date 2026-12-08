// ============================================================================
// uart_random_tb.sv
// ----------------------------------------------------------------------------
// Constrained-random testbench for uart_top with an independent transmitter
// checker.
//
//   * deterministic 32-bit LFSR (no $urandom): reproducible on every run
//   * random frame formats (5-8 data bits, none/even/odd parity, 1/1.5/2 stop)
//   * random payloads, random idle gaps, random batch sizes
//   * hardware flow control enabled with random CTS toggling
//   * TX is looped back to RX; every received byte is compared against the
//     pushed value (scoreboard)
//   * every transmitted frame is independently reconstructed from the serial
//     line by tb/uart_tx_checker.sv, which is also given the frame format that
//     was in force when the byte was queued
//
// A deliberate expectation corruption at the end proves that the checker
// actually detects errors (exactly one error pulse and a checked-count delta of
// one); that frame is not mixed into the 200-frame count.
// ============================================================================
`timescale 1ns/1ps
`include "uart_pkg.sv"
`include "uart_top.sv"
`include "uart_tx_checker.sv"

module uart_random_tb;
  import uart_pkg::*;

  // verilator coverage_off

  localparam int DIV           = 4;
  localparam int BIT_CLKS      = OVERSAMPLE*DIV;   // 64
  localparam int NFRAMES       = 200;
  localparam int RX_FIFO_DEPTH = 16;
  localparam int TX_FIFO_DEPTH = 16;
  localparam int TIMEOUT       = 40*BIT_CLKS;

  // --------------------------------------------------------------------------
  // Clock / reset
  // --------------------------------------------------------------------------
  logic clk   = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  // --------------------------------------------------------------------------
  // DUT
  // --------------------------------------------------------------------------
  logic        psel, penable, pwrite;
  logic [7:0]  paddr;
  logic [31:0] pwdata, prdata;
  logic [3:0]  pstrb;
  logic        pready, pslverr;
  logic        txd, irq, rts_n;
  logic        cts_n = 1'b1;
  logic [6:0]  status_o;
  logic [3:0]  error_o;
  logic [$clog2(RX_FIFO_DEPTH+1)-1:0] rx_level_o;
  logic [$clog2(TX_FIFO_DEPTH+1)-1:0] tx_level_o;
  logic        cts_sync_o, flow_en_o, apb_illegal_o;
  logic [5:0]  cfg_active_o;

  wire rxd = txd;                       // external loopback

  uart_top #(
    .DIV_W         (16),
    .RX_FIFO_DEPTH (RX_FIFO_DEPTH),
    .TX_FIFO_DEPTH (TX_FIFO_DEPTH)
  ) dut (
    .PCLK        (clk),
    .PRESETn     (rst_n),
    .PSEL        (psel),
    .PENABLE     (penable),
    .PWRITE      (pwrite),
    .PADDR       (paddr),
    .PWDATA      (pwdata),
    .PSTRB       (pstrb),
    .PPROT       (3'b000),
    .PRDATA      (prdata),
    .PREADY      (pready),
    .PSLVERR     (pslverr),
    .rxd         (rxd),
    .txd         (txd),
    .cts_n       (cts_n),
    .rts_n       (rts_n),
    .status_o    (status_o),
    .error_o     (error_o),
    .rx_level_o  (rx_level_o),
    .tx_level_o  (tx_level_o),
    .cts_sync_o  (cts_sync_o),
    .flow_en_o   (flow_en_o),
    .cfg_active_o(cfg_active_o),
    .apb_illegal_o(apb_illegal_o),
    .irq         (irq)
  );

  // --------------------------------------------------------------------------
  // Independent transmitter checker
  // --------------------------------------------------------------------------
  logic        chk_exp_valid;
  logic [7:0]  chk_exp_data;
  logic [5:0]  chk_exp_cfg;
  logic        chk_busy, chk_error;
  int unsigned chk_cnt;

  int chk_err_pulses = 0;
  always @(posedge clk)
    if (chk_error) chk_err_pulses <= chk_err_pulses + 1;

  uart_tx_checker #(.BIT_CLKS(BIT_CLKS)) u_chk (
    .clk          (clk),
    .rst_n        (rst_n),
    .txd          (txd),
    .cfg          (cfg_active_o),
    .exp_valid    (chk_exp_valid),
    .exp_data     (chk_exp_data),
    .exp_cfg      (chk_exp_cfg),
    .checker_busy (chk_busy),
    .error        (chk_error),
    .checked_cnt  (chk_cnt)
  );

  // --------------------------------------------------------------------------
  // Scoreboard
  // --------------------------------------------------------------------------
  integer pass_cnt = 0;
  integer fail_cnt = 0;
  integer rx_mismatch = 0;

  task automatic check(input logic cond, input string msg);
    if (cond) pass_cnt = pass_cnt + 1;
    else begin
      fail_cnt = fail_cnt + 1;
      $display("  [FAIL] %s  (t=%0t)", msg, $time);
    end
  endtask

  // --------------------------------------------------------------------------
  // APB4 access (sample PRDATA on the completing edge, as a real master does)
  // --------------------------------------------------------------------------
  task automatic bus_write(input logic [7:0] a, input logic [31:0] d);
    @(negedge clk);
    psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
    paddr = a; pwdata = d; pstrb = 4'hF;
    @(negedge clk);
    penable = 1'b1;
    @(negedge clk);
    psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;
  endtask

  task automatic bus_read(input logic [7:0] a, output logic [31:0] d);
    @(negedge clk);
    psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
    @(negedge clk);
    penable = 1'b1;
    @(posedge clk);
    d = prdata;
    @(negedge clk);
    psel = 1'b0; penable = 1'b0;
  endtask

  // --------------------------------------------------------------------------
  // Deterministic LFSR
  // --------------------------------------------------------------------------
  logic [31:0] lfsr = 32'hC0FF_EE01;

  function automatic logic [31:0] lfsr_next(input logic [31:0] r);
    return {r[30:0], r[31] ^ r[21] ^ r[1] ^ r[0]};
  endfunction

  task automatic lfsr_step();
    lfsr = lfsr_next(lfsr);
  endtask

  function automatic logic [7:0] dmask(input int nb);
    return 8'hFF >> (8 - nb);
  endfunction

  function automatic logic [1:0] stopsel(input int nstop);
    case (nstop)
      2:       return STOP_2;
      3:       return STOP_1_5;
      default: return STOP_1;
    endcase
  endfunction

  // --------------------------------------------------------------------------
  // Scoreboard helpers
  // --------------------------------------------------------------------------
  int         cur_nbits  = 8;
  logic [1:0] cur_parity = PAR_NONE;

  task automatic drain_rx();
    logic [31:0] rd;
    integer      g;
    g = 0;
    bus_read(ADDR_STATUS, rd);
    while (rd[ST_RX_VALID_BIT] && g < RX_FIFO_DEPTH + 1) begin
      bus_read(ADDR_RXDATA, rd);
      bus_read(ADDR_STATUS, rd);
      g = g + 1;
    end
  endtask

  // CONFIG/BAUD are shadowed: wait until the programmed value is in force.
  task automatic wait_cfg_applied();
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (rd[ST_CFG_PENDING_BIT] && wd < 8*TIMEOUT);
    check(rd[ST_CFG_PENDING_BIT] === 1'b0, "CONFIG/BAUD never became active");
  endtask

  task automatic new_random_config();
    logic [5:0] cfg;
    drain_rx();
    lfsr_step();
    cur_nbits  = 5 + int'(lfsr[1:0]);
    lfsr_step();
    cur_parity = lfsr[3:2] % 3;                     // none / even / odd
    lfsr_step();
    cfg = {stopsel(1 + int'(lfsr[3:2])),             // 1, 1.5 or 2 stop bits
           cur_parity, 2'(cur_nbits - 5)};
    bus_write(ADDR_BAUD,   DIV);
    bus_write(ADDR_CONFIG, {26'h0, cfg});
    bus_write(ADDR_ERROR,  32'hF);
    bus_write(ADDR_CTRL,   (1 << CTRL_RX_EN_BIT) | (1 << CTRL_TX_EN_BIT) |
                           (1 << CTRL_FLOW_EN_BIT));   // flow control on
    wait_cfg_applied();
  endtask

  // --------------------------------------------------------------------------
  // Push one byte into the TX FIFO and queue the checker's expectation.
  // TX_READY is polled first, so the write is always accepted; the expectation
  // is queued on the same edge the DUT loads the byte, never after the frame
  // has already started.
  // --------------------------------------------------------------------------
  task automatic push_expect(input logic [7:0] data);
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_TX_READY_BIT] && wd < TIMEOUT);
    check(rd[ST_TX_READY_BIT] === 1'b1, "TX_READY never asserted");

    @(negedge clk);
    psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
    paddr = ADDR_TXDATA; pwdata = {24'h0, data}; pstrb = 4'h1;
    @(negedge clk);
    penable = 1'b1;
    chk_exp_valid = 1'b1;
    chk_exp_data  = data;
    chk_exp_cfg   = cfg_active_o;
    @(posedge clk);                   // byte accepted + expectation queued
    @(negedge clk);
    chk_exp_valid = 1'b0;
    psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;
  endtask

  // --------------------------------------------------------------------------
  // Receive one byte and compare it with the pushed value
  // --------------------------------------------------------------------------
  task automatic recv_check(input logic [7:0] exp);
    logic [31:0] rd;
    integer      wd;
    wd = 0;
    do begin
      bus_read(ADDR_STATUS, rd);
      wd = wd + 1;
    end while (!rd[ST_RX_VALID_BIT] && wd < TIMEOUT);
    if (wd >= TIMEOUT) begin
      rx_mismatch = rx_mismatch + 1;
      check(1'b0, $sformatf("RX timeout, expected %02h", exp));
    end else begin
      bus_read(ADDR_RXDATA, rd);
      if (rd[7:0] !== exp) begin
        rx_mismatch = rx_mismatch + 1;
        check(1'b0, $sformatf("RX mismatch: got %02h exp %02h", rd[7:0], exp));
      end else begin
        pass_cnt = pass_cnt + 1;
      end
    end
  endtask

  // --------------------------------------------------------------------------
  // Stimulus
  // --------------------------------------------------------------------------
  logic [7:0] batch [0:7];
  int         pushed, k, i, gap;
  logic [7:0] data;

  initial begin
    $dumpfile("sim/uart_random_tb.vcd");
    $dumpvars(0, uart_random_tb);

    psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
    paddr = 8'h00; pwdata = 32'h0; pstrb = 4'h0;
    chk_exp_valid = 1'b0; chk_exp_data = 8'h00; chk_exp_cfg = 6'h00;

    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (5) @(negedge clk);

    $display("==============================================================");
    $display(" Constrained-random UART TB (LFSR seed %08h)", 32'hC0FF_EE01);
    $display("==============================================================");

    new_random_config();              // start from a known random format
    pushed = 0;

    while (pushed < NFRAMES) begin
      // occasional format change (only legal while idle)
      if (lfsr[12]) new_random_config();

      // random batch size
      lfsr_step();
      k = 1 + int'(lfsr[2:0]);
      if (pushed + k > NFRAMES) k = NFRAMES - pushed;

      // random idle gap of 0..3 bit periods
      lfsr_step();
      gap = int'(lfsr[1:0]) * BIT_CLKS;
      if (gap > 0) repeat (gap) @(posedge clk);

      // ---- push a batch, toggling CTS randomly ----
      for (i = 0; i < k; i++) begin
        lfsr_step();
        data = lfsr[7:0] & dmask(cur_nbits);
        batch[i] = data;
        if (lfsr[15]) cts_n = ~cts_n;
        push_expect(data);
      end
      pushed = pushed + k;

      // ---- release CTS and read everything back ----
      cts_n = 1'b0;
      for (i = 0; i < k; i++)
        recv_check(batch[i]);
    end

    // Let the checker finish parsing the last frame
    begin
      integer wd;
      wd = 0;
      while (chk_busy && wd < TIMEOUT) begin
        @(posedge clk);
        wd = wd + 1;
      end
      check(!chk_busy, "checker still busy after the last frame");
    end
    repeat (4) @(posedge clk);

    $display("-- randomised run: %0d frames pushed, %0d received, checker saw %0d --",
             pushed, pushed, chk_cnt);
    check(chk_cnt == NFRAMES,
          $sformatf("checker count %0d (exp %0d)", chk_cnt, NFRAMES));
    check(chk_err_pulses == 0,
          $sformatf("checker reported %0d unexpected frame errors", chk_err_pulses));
    check(rx_mismatch == 0,
          $sformatf("RX scoreboard reported %0d mismatches", rx_mismatch));
    check(error_o === 4'h0,
          $sformatf("unexpected ERROR flags %01h during random traffic", error_o));

    // ---------------- checker self-test: corrupt one expectation ----------
    begin
      int unsigned cnt_before;
      integer      err_before;
      logic [7:0]  good;

      drain_rx();
      cnt_before = chk_cnt;
      err_before = chk_err_pulses;

      lfsr_step();
      good = lfsr[7:0] & dmask(cur_nbits);

      // push the byte, but tell the checker a corrupted payload
      @(negedge clk);
      psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
      paddr = ADDR_TXDATA; pwdata = {24'h0, good}; pstrb = 4'h1;
      @(negedge clk);
      penable = 1'b1;
      chk_exp_valid = 1'b1;
      chk_exp_data  = good ^ 8'h01;
      chk_exp_cfg   = cfg_active_o;
      @(posedge clk);
      @(negedge clk);
      chk_exp_valid = 1'b0;
      psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'h0;

      cts_n = 1'b0;
      recv_check(good);                    // the byte itself is still correct

      begin
        integer wd;
        wd = 0;
        while (chk_busy && wd < TIMEOUT) begin
          @(posedge clk);
          wd = wd + 1;
        end
      end
      repeat (4) @(posedge clk);

      check(chk_cnt == cnt_before + 1,
            $sformatf("corrupt frame not counted (%0d -> %0d)",
                      cnt_before, chk_cnt));
      check((chk_err_pulses - err_before) == 1,
            $sformatf("corrupted frame produced %0d error pulses (exp 1)",
                      chk_err_pulses - err_before));
    end

    // ---------------- summary --------------------------------------------
    $display("==============================================================");
    $display(" RANDOM TB: %0d passed, %0d failed", pass_cnt, fail_cnt);
    $display("==============================================================");
    if (fail_cnt != 0)
      $fatal(1, "RANDOM TB FAILED");
    else
      $display("RANDOM TB PASSED: %0d frames", NFRAMES);
    $finish;
  end

  // Global watchdog
  initial begin
    #(20000000);                       // 20 ms
    $display("[FATAL] random TB global timeout");
    $fatal(1, "RANDOM TB GLOBAL TIMEOUT");
  end

endmodule : uart_random_tb
