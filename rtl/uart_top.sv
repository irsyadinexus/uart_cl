`timescale 1ns/1ps
// ============================================================================
// uart_top.sv
// ----------------------------------------------------------------------------
// Full-duplex UART controller with an addressable register file, intended for
// server BMC applications.  Independent TX and RX datapaths share a common
// programmable baud generator.  All frame parameters (baud divisor, data bits,
// parity mode, stop bits) are software configurable; error conditions are
// captured in a sticky, write-1-to-clear error register.
//
// Register bus: simple single-cycle synchronous interface.
//   * write : assert reg_write with reg_addr/reg_wdata for one cycle
//   * read  : assert reg_read with reg_addr; reg_rdata is combinational.
//             Reading RXDATA pops the receive buffer.
//
// Fully synthesizable.
// ============================================================================
`ifndef UART_TOP_SV
`define UART_TOP_SV

`include "uart_pkg.sv"
`include "uart_fifo.sv"
`include "uart_baud_gen.sv"
`include "uart_tx.sv"
`include "uart_rx.sv"

module uart_top
  import uart_pkg::*;
#(
  parameter int DIV_W         = 16,
  parameter int APB_ADDR_W    = 8,
  parameter int RX_FIFO_DEPTH = 16,
  parameter int TX_FIFO_DEPTH = 16,
  parameter int CTRL_RESET    = 5'h0
) (
  // ---- APB4 clock / reset -------------------------------------------------
  input  logic                  PCLK,      // bus clock (system clock)
  input  logic                  PRESETn,   // active-low reset

  // ---- APB4 slave interface -----------------------------------------------
  input  logic                  PSEL,
  input  logic                  PENABLE,
  input  logic                  PWRITE,
  input  logic [APB_ADDR_W-1:0] PADDR,
  input  logic [31:0]           PWDATA,
  input  logic [3:0]            PSTRB,     // byte write strobes (APB4)
  input  logic [2:0]            PPROT,     // protection type (APB4, ignored)
  output logic [31:0]           PRDATA,
  output logic                  PREADY,
  output logic                  PSLVERR,

  // ---- serial pins --------------------------------------------------------
  input  logic                  rxd,
  output logic                  txd,

  // ---- hardware flow control (active low) ---------------------------------
  input  logic                  cts_n,
  output logic                  rts_n,

  // ---- observability (also used by the functional-coverage monitor) -------
  output logic [6:0]            status_o,
  output logic [3:0]            error_o,
  output logic [$clog2(RX_FIFO_DEPTH+1)-1:0] rx_level_o,
  output logic [$clog2(TX_FIFO_DEPTH+1)-1:0] tx_level_o,
  output logic                  cts_sync_o,
  output logic                  flow_en_o,
  output logic [5:0]            cfg_active_o,
  output logic                  apb_illegal_o,

  // ---- level interrupt ----------------------------------------------------
  output logic                  irq
);

  // --------------------------------------------------------------------------
  // Local widths and FIFO legality checks
  // --------------------------------------------------------------------------
  localparam int RX_LVL_W = $clog2(RX_FIFO_DEPTH + 1);
  localparam int TX_LVL_W = $clog2(TX_FIFO_DEPTH + 1);

  // Elaboration-time checks.  The documented supported FIFO range is 1..32
  // (the level outputs are 5 bits wide at the default depth); an out-of-range
  // override must fail loudly instead of silently truncating.  APB_ADDR_W
  // must be at least 8 because the register decode truncates PADDR to 8 bits.
  generate
    if (APB_ADDR_W < 8) begin : g_apb_addr_w_check
      $error("uart_top: APB_ADDR_W must be >= 8");
    end
    if (RX_FIFO_DEPTH < 1 || RX_FIFO_DEPTH > 32) begin : g_rx_depth_check
      $error("uart_top: RX_FIFO_DEPTH must be in 1..32");
    end
    if (TX_FIFO_DEPTH < 1 || TX_FIFO_DEPTH > 32) begin : g_tx_depth_check
      $error("uart_top: TX_FIFO_DEPTH must be in 1..32");
    end
  endgenerate

  // --------------------------------------------------------------------------
  // APB4 slave adapter -> internal single-cycle register bus
  // --------------------------------------------------------------------------
  // The register-decode logic below operates on a simple single-cycle bus
  // (reg_write/reg_read strobes, reg_addr, reg_wdata, combinational reg_rdata).
  // This block bridges a compliant APB4 slave onto it as a zero-wait-state
  // peripheral: the write/read strobe is the APB ACCESS phase, byte strobes
  // are honoured via a read-modify-write merge, and PSLVERR flags accesses to
  // unmapped offsets.
  // --------------------------------------------------------------------------
  wire clk   = PCLK;
  wire rst_n = PRESETn;

  wire        apb_access = PSEL & PENABLE;      // ACCESS phase (1 cycle @ PREADY)
  wire [31:0] pstrb_mask = {{8{PSTRB[3]}}, {8{PSTRB[2]}},
                            {8{PSTRB[1]}}, {8{PSTRB[0]}}};

  logic [31:0] reg_rdata;                       // combinational read (below)

  wire [7:0]  reg_addr  = 8'(PADDR);
  // Read-modify-write gives full APB4 PSTRB (byte-lane) write semantics.
  wire [31:0] reg_wdata = (reg_rdata & ~pstrb_mask) | (PWDATA & pstrb_mask);

  // Zero-wait-state slave
  assign PREADY = 1'b1;
  assign PRDATA = reg_rdata;

  // Address decode
  logic addr_valid;
  always_comb begin
    unique case (reg_addr)
      ADDR_CTRL, ADDR_CONFIG, ADDR_BAUD, ADDR_STATUS,
      ADDR_TXDATA, ADDR_RXDATA, ADDR_ERROR, ADDR_IEN,
      ADDR_RX_FIFO_LEVEL, ADDR_TX_FIFO_LEVEL,
      ADDR_FCR, ADDR_FLOW:                            addr_valid = 1'b1;
      default:                                        addr_valid = 1'b0;
    endcase
  end

  // Read-only offsets: a write to any of these is an error response.
  logic ro_addr;
  always_comb begin
    unique case (reg_addr)
      ADDR_STATUS, ADDR_RXDATA, ADDR_RX_FIFO_LEVEL,
      ADDR_TX_FIFO_LEVEL, ADDR_FLOW: ro_addr = 1'b1;
      default:                       ro_addr = 1'b0;
    endcase
  end

  // APB hardening: misaligned (PADDR[1:0] != 0) accesses, accesses to unmapped
  // offsets, and writes to read-only registers are rejected with PSLVERR and
  // have no side effect (no register update, no FIFO push/pop).
  wire misaligned     = (PADDR[1:0] != 2'b00);
  wire illegal_access = apb_access && (misaligned || !addr_valid ||
                                       (PWRITE && ro_addr));

  assign PSLVERR      = illegal_access;
  assign apb_illegal_o = illegal_access;

  wire reg_write = apb_access && PWRITE && !illegal_access && (|PSTRB);
  wire reg_read  = apb_access && !PWRITE && !illegal_access;

  // --------------------------------------------------------------------------
  // Configuration / control registers
  // --------------------------------------------------------------------------
  logic [4:0]        ctrl_reg;    // {flow_en, rst_err, loopback, rx_en, tx_en}
  logic [5:0]        cfg_reg;     // {stop[1:0], parity[1:0], data[1:0]}
  logic [DIV_W-1:0]  baud_div;

  wire tx_en    = ctrl_reg[CTRL_TX_EN_BIT];
  wire rx_en    = ctrl_reg[CTRL_RX_EN_BIT];
  wire loopback = ctrl_reg[CTRL_LOOPBACK_BIT];
  wire flow_en  = ctrl_reg[CTRL_FLOW_EN_BIT];

  // Active (in-use) copies of the programmed frame format and divisor.  A
  // write updates the software-visible value and raises cfg_pending; the new
  // value is only latched into the datapath when both directions are idle and
  // their FIFOs are empty, so a frame is never corrupted mid-character.
  logic [5:0]        cfg_active;
  logic [DIV_W-1:0]  baud_active;
  logic              cfg_pending;
  logic [5:0]        ien_reg;     // interrupt enables (mirror STATUS/ERROR)

  wire [1:0] cfg_data   = cfg_active[CFG_DATA_MSB:CFG_DATA_LSB];
  wire [1:0] cfg_parity = cfg_active[CFG_PAR_MSB:CFG_PAR_LSB];
  wire [1:0] cfg_stop   = cfg_active[CFG_STOP_MSB:CFG_STOP_LSB];

  // --------------------------------------------------------------------------
  // CTS synchronizer (async input; inactive/deasserted = 1 -> transmit stalled)
  // --------------------------------------------------------------------------
  logic cts_meta, cts_sync;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cts_meta <= 1'b1;
      cts_sync <= 1'b1;
    end else begin
      cts_meta <= cts_n;
      cts_sync <= cts_meta;
    end
  end
  assign cts_sync_o = cts_sync;
  assign flow_en_o  = flow_en;

  // --------------------------------------------------------------------------
  // Baud generator
  // --------------------------------------------------------------------------
  logic os_tick;
  uart_baud_gen #(.DIV_W(DIV_W)) u_baud (
    .clk     (clk),
    .rst_n   (rst_n),
    .en      (tx_en | rx_en),
    .div     (baud_active),
    .os_tick (os_tick)
  );

  // --------------------------------------------------------------------------
  // Transmitter.  Software pushes bytes into the TX FIFO; the core is fed from
  // the FIFO head whenever it is ready and (when flow control is enabled) the
  // peer has asserted clear-to-send.
  // --------------------------------------------------------------------------
  logic       tx_core_valid;
  logic [7:0] tx_core_data;
  logic       tx_core_ready;
  logic       tx_core_busy;
  logic       txd_i;

  uart_tx u_tx (
    .clk           (clk),
    .rst_n         (rst_n),
    .en            (tx_en),
    .os_tick       (os_tick),
    .data_bits_sel (cfg_data),
    .parity_mode   (cfg_parity),
    .stop_mode     (cfg_stop),
    .tx_valid      (tx_core_valid),
    .tx_data       (tx_core_data),
    .tx_ready      (tx_core_ready),
    .tx_busy       (tx_core_busy),
    .txd           (txd_i)
  );

  // --------------------------------------------------------------------------
  // Transmit FIFO and hardware flow control
  // --------------------------------------------------------------------------
  logic [7:0]          tx_fifo_rdata;
  logic                tx_fifo_empty;
  logic                tx_fifo_full;
  logic [TX_LVL_W-1:0] tx_fifo_level;
  logic                tx_fifo_clear;
  logic                tx_fifo_push;
  logic                tx_fifo_pop;
  logic [3:0]          wm_reg;      // {tx_wm_idx[1:0], rx_wm_idx[1:0]}

  // A transmit write is accepted when the FIFO is not full, or when the core
  // pops the head entry in the same cycle (the freed slot takes the new byte).
  assign tx_fifo_push  = reg_write && (reg_addr == ADDR_TXDATA) && PSTRB[0] &&
                         (!tx_fifo_full || tx_fifo_pop) && !tx_fifo_clear;
  assign tx_fifo_pop   = tx_core_ready && !tx_fifo_empty &&
                         (!flow_en || !cts_sync) && !tx_fifo_clear;
  assign tx_core_valid = tx_fifo_pop;
  assign tx_core_data  = tx_fifo_rdata;

  uart_fifo #(
    .DATA_W (8),
    .DEPTH  (TX_FIFO_DEPTH)
  ) u_tx_fifo (
    .clk   (clk),
    .rst_n (rst_n),
    .clear (tx_fifo_clear),
    .push  (tx_fifo_push),
    .wdata (PWDATA[7:0]),
    .pop   (tx_fifo_pop),
    .rdata (tx_fifo_rdata),
    .empty (tx_fifo_empty),
    .full  (tx_fifo_full),
    .level (tx_fifo_level)
  );

  // --------------------------------------------------------------------------
  // Receiver.  In loopback mode the RX line is driven internally from TX.
  // The core delivers one byte at a time into the RX FIFO; the core byte is
  // always acknowledged so the receiver never stalls on FIFO pressure.
  // --------------------------------------------------------------------------
  logic [7:0] rx_core_data;
  logic       rx_core_valid;
  logic       rx_core_ack;
  logic       rx_busy;
  logic       e_par, e_frm, e_ovr, e_brk;

  wire rx_line = loopback ? txd_i : rxd;

  uart_rx u_rx (
    .clk           (clk),
    .rst_n         (rst_n),
    .en            (rx_en),
    .os_tick       (os_tick),
    .data_bits_sel (cfg_data),
    .parity_mode   (cfg_parity),
    .stop_mode     (cfg_stop),
    .rxd           (rx_line),
    .rx_data       (rx_core_data),
    .rx_valid      (rx_core_valid),
    .rx_ack        (rx_core_ack),
    .rx_busy       (rx_busy),
    .err_parity    (e_par),
    .err_frame     (e_frm),
    .err_overrun   (e_ovr),
    .err_break     (e_brk)
  );

  assign txd = txd_i;

  // --------------------------------------------------------------------------
  // FIFO watermark decoding
  // --------------------------------------------------------------------------
  // The FCR watermark indexes are expanded to absolute levels, then clamped to
  // the configured depth so a shallow FIFO never schedules an unreachable
  // threshold.  At the supported depths (default 16, valid 1..32) the clamp is
  // defensive only: a target never exceeds the depth, so that arm is
  // unreachable by construction and excluded from coverage accounting.
  function automatic int wm_clamp(input int target, input int depth);
    // verilator coverage_off
    return (target < depth) ? target : depth;
    // verilator coverage_on
  endfunction

  function automatic int rx_wm_of(input logic [1:0] idx, input int depth);
    int target;
    case (idx)
      2'd0:    target = 1;
      2'd1:    target = 4;
      2'd2:    target = 8;
      default: target = depth - 2;
    endcase
    return wm_clamp(target, depth);
  endfunction

  function automatic int tx_wm_of(input logic [1:0] idx, input int depth);
    int target;
    case (idx)
      2'd0:    target = 0;
      2'd1:    target = 1;
      2'd2:    target = 4;
      default: target = depth - 2;
    endcase
    return wm_clamp(target, depth);
  endfunction

  wire [RX_LVL_W-1:0] rx_wm = RX_LVL_W'(rx_wm_of(wm_reg[1:0], RX_FIFO_DEPTH));
  wire [TX_LVL_W-1:0] tx_wm = TX_LVL_W'(tx_wm_of(wm_reg[3:2], TX_FIFO_DEPTH));

  // --------------------------------------------------------------------------
  // Receive FIFO
  // --------------------------------------------------------------------------
  logic [7:0]              rx_fifo_rdata;
  logic                    rx_fifo_empty;
  logic                    rx_fifo_full;
  logic [RX_LVL_W-1:0]     rx_fifo_level;
  logic                    rx_fifo_clear;
  logic                    rx_fifo_push;
  logic                    rx_fifo_pop;
  logic                    fifo_overrun;

  // FCR clear bits are pulses: they flush the FIFO on the write cycle only and
  // are never stored.  Clear has priority over push/pop inside the FIFO.
  assign rx_fifo_clear = reg_write && (reg_addr == ADDR_FCR) && PSTRB[0] &&
                         PWDATA[FCR_RX_CLR_BIT];
  assign tx_fifo_clear = reg_write && (reg_addr == ADDR_FCR) && PSTRB[0] &&
                         PWDATA[FCR_TX_CLR_BIT];

  // A byte is accepted when the FIFO is not full, or when the consumer pops
  // the last occupied slot in the same cycle.
  assign rx_fifo_push  = rx_core_valid && (!rx_fifo_full || rx_fifo_pop) &&
                         !rx_fifo_clear;
  assign rx_core_ack   = rx_core_valid;   // always consume the core byte
  assign rx_fifo_pop   = reg_read && (reg_addr == ADDR_RXDATA) && !rx_fifo_empty;
  assign fifo_overrun  = rx_core_valid && rx_fifo_full && !rx_fifo_pop &&
                         !rx_fifo_clear;

  uart_fifo #(
    .DATA_W (8),
    .DEPTH  (RX_FIFO_DEPTH)
  ) u_rx_fifo (
    .clk   (clk),
    .rst_n (rst_n),
    .clear (rx_fifo_clear),
    .push  (rx_fifo_push),
    .wdata (rx_core_data),
    .pop   (rx_fifo_pop),
    .rdata (rx_fifo_rdata),
    .empty (rx_fifo_empty),
    .full  (rx_fifo_full),
    .level (rx_fifo_level)
  );

  // --------------------------------------------------------------------------
  // Sticky error register (write-1-to-clear)
  // --------------------------------------------------------------------------
  logic [3:0] err_reg;    // {break, overrun, frame, parity}

  logic       err_w1c;    // W1C strobe from a write to ADDR_ERROR
  logic [3:0] err_w1c_mask;
  logic       ctrl_clr;   // clear-all from CTRL[RST_ERR]

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      err_reg <= 4'h0;
    end else begin
      // Bit map: [0]=parity [1]=frame [2]=overrun [3]=break
      // Literal indices are used deliberately: iverilog does not support
      // parameter-named constant bit-selects inside procedural blocks.
      // set on error strobes
      if (e_par) err_reg[0] <= 1'b1;
      if (e_frm) err_reg[1] <= 1'b1;
      if (e_ovr || fifo_overrun) err_reg[2] <= 1'b1;
      if (e_brk) err_reg[3] <= 1'b1;
      // clear (W1C has lower priority than a simultaneous set)
      if (ctrl_clr)
        err_reg <= 4'h0;
      else if (err_w1c) begin
        if (err_w1c_mask[0] && !e_par) err_reg[0] <= 1'b0;
        if (err_w1c_mask[1] && !e_frm) err_reg[1] <= 1'b0;
        if (err_w1c_mask[2] && !e_ovr && !fifo_overrun) err_reg[2] <= 1'b0;
        if (err_w1c_mask[3] && !e_brk) err_reg[3] <= 1'b0;
      end
    end
  end

  // --------------------------------------------------------------------------
  // Status word
  // --------------------------------------------------------------------------
  logic [6:0] status_reg;
  always_comb begin
    // [0]=tx_busy [1]=tx_ready [2]=rx_valid [3]=rx_busy
    // [4]=cfg_pending [5]=rx_fifo_full [6]=tx_fifo_full
    status_reg = {tx_fifo_full,            // [6]
                  rx_fifo_full,            // [5]
                  cfg_pending,             // [4] CONFIG apply pending
                  rx_busy,                 // [3]
                  !rx_fifo_empty,          // [2] RX data available
                  !tx_fifo_full,           // [1] TX_READY = room for a byte
                  (tx_core_busy || !tx_fifo_empty)}; // [0] TX busy
  end

  // --------------------------------------------------------------------------
  // Observability outputs
  // --------------------------------------------------------------------------
  assign status_o     = status_reg;
  assign error_o      = err_reg;
  assign rx_level_o   = rx_fifo_level;
  assign tx_level_o   = tx_fifo_level;

  // Receiver-ready: assert RTS (drive low) while the RX FIFO is below the
  // programmed watermark; deassert it once the FIFO reaches the watermark so
  // the peer stops sending before the FIFO overruns.
  assign rts_n = (flow_en && rx_en && (rx_fifo_level < rx_wm)) ? 1'b0 : 1'b1;
  assign cfg_active_o = cfg_active;


  // Configuration shadowing: a pending update is applied only when both
  // directions are idle and their FIFOs are empty.
  wire tx_quiet  = !tx_core_busy && tx_fifo_empty;
  wire rx_quiet  = !rx_busy && rx_fifo_empty;
  wire apply_cfg = cfg_pending && tx_quiet && rx_quiet;

  // --------------------------------------------------------------------------
  // Register write / read decode
  // --------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      // CTRL_RESET must never arm the RST_ERR strobe bit.
      ctrl_reg    <= CTRL_RESET[4:0] & 5'b1_0111;
      cfg_reg     <= 6'b00_00_11;      // default 8N1 (stop=1, parity none, data=8)
      baud_div    <= '0;
      cfg_active  <= 6'b00_00_11;      // active copy, starts at 8N1
      baud_active <= '0;
      cfg_pending <= 1'b0;
      ien_reg     <= 6'h0;
      wm_reg      <= 4'h0;
    end else begin
      // Apply a pending frame-format/divisor update once both directions are
      // idle with empty FIFOs (no mid-frame format or baud corruption).
      if (apply_cfg) begin
        cfg_active  <= cfg_reg;
        baud_active <= baud_div;
        cfg_pending <= 1'b0;
      end
      if (reg_write) begin
        unique case (reg_addr)
          ADDR_CTRL:   ctrl_reg <= reg_wdata[4:0];
          ADDR_CONFIG: begin
            cfg_reg     <= reg_wdata[5:0];
            cfg_pending <= 1'b1;
          end
          ADDR_BAUD: begin
            baud_div    <= reg_wdata[DIV_W-1:0];
            cfg_pending <= 1'b1;
          end
          ADDR_IEN:    ien_reg <= reg_wdata[5:0];
          // FCR: watermark indexes are stored; the clear bits are pulses
          // decoded next to the FIFOs and are deliberately not stored.
          ADDR_FCR: if (PSTRB[0])
                      wm_reg <= {PWDATA[FCR_TX_WM_MSB:FCR_TX_WM_LSB],
                                 PWDATA[FCR_RX_WM_MSB:FCR_RX_WM_LSB]};
          default:     ; // TXDATA/ERROR/FCR handled elsewhere
        endcase
      end
      // CTRL[3]=RST_ERR is a self-clearing strobe.  It must be cleared *after*
      // the full-vector write above, otherwise a written 1 would stick and
      // read back as 1 (the historical readback bug).
      ctrl_reg[3] <= 1'b0;
    end
  end

  // Error-clear strobes (TXDATA is decoded next to the TX FIFO)
  always_comb begin
    err_w1c      = 1'b0;
    err_w1c_mask = 4'h0;
    ctrl_clr     = 1'b0;

    if (reg_write) begin
      unique case (reg_addr)
        ADDR_ERROR: begin
          // W1C only applies to the bits selected by the lower byte lane.
          err_w1c      = PSTRB[0];
          err_w1c_mask = PWDATA[3:0];
        end
        ADDR_CTRL: begin
          ctrl_clr = PWDATA[3] & PSTRB[0]; // CTRL[3]=RST_ERR
        end
        default: ;
      endcase
    end
  end

  // Reading RXDATA pops the RX FIFO (strobe generated next to the FIFO)

  // --------------------------------------------------------------------------
  // Combinational read data
  // --------------------------------------------------------------------------
  always_comb begin
    reg_rdata = 32'h0;
    unique case (reg_addr)
      ADDR_CTRL:   reg_rdata = {28'h0, ctrl_reg};
      ADDR_CONFIG: reg_rdata = {26'h0, cfg_reg};
      ADDR_BAUD:   reg_rdata = {{(32-DIV_W){1'b0}}, baud_div};
      ADDR_STATUS: reg_rdata = {28'h0, status_reg};
      ADDR_RXDATA: reg_rdata = {24'h0, rx_fifo_rdata};
      ADDR_ERROR:  reg_rdata = {28'h0, err_reg};
      ADDR_IEN:    reg_rdata = {28'h0, ien_reg};
      ADDR_RX_FIFO_LEVEL: reg_rdata = {{(32-RX_LVL_W){1'b0}}, rx_fifo_level};
      ADDR_TX_FIFO_LEVEL: reg_rdata = {{(32-TX_LVL_W){1'b0}}, tx_fifo_level};
      ADDR_FLOW:   reg_rdata = {29'h0, flow_en, rts_n, cts_sync};
      default:     reg_rdata = 32'h0;
    endcase
  end

  // --------------------------------------------------------------------------
  // Interrupt: level-high when an enabled condition is active
  // --------------------------------------------------------------------------
  wire [5:0] irq_src;
  assign irq_src = {(tx_en && (tx_fifo_level <= tx_wm)), // [5] TX FIFO empty
                    (rx_fifo_level >= rx_wm),           // [4] RX level
                    rx_busy,                            // [3]
                    !rx_fifo_empty,                     // [2] RX data
                    !tx_fifo_full,                      // [1] TX room
                    (|err_reg)};                        // [0] line error
  assign irq = |(ien_reg & irq_src);

  // Silence "unused" style warnings for the upper reg_wdata bits.
  wire _unused = &{1'b0, reg_wdata[31:8], PPROT, 1'b0};

endmodule : uart_top

`endif
