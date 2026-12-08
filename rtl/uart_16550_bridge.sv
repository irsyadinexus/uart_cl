`timescale 1ns/1ps
// ============================================================================
// uart_16550_bridge.sv
// ----------------------------------------------------------------------------
// Additive 16550-compatible register front-end for uart_top.
//
// uart_top keeps its custom 32-bit register map; this wrapper presents the
// classic 8-bit 16550 register file (RBR/THR, IER, IIR/FCR, LCR, MCR, LSR, MSR,
// SCR) on the same APB4 slave port and forwards translated accesses to the
// controller core.  Offsets 0x00..0x07 are decoded; anything else answers with
// PSLVERR and touches nothing.
//
// The 16550 register file is byte-oriented while the bus is 32-bit: the byte
// lane is taken from PADDR[1:0], a write must strobe PSTRB[lane], and a read
// places its byte back in the same lane with the other lanes zero.
//
// Documented deviations from a stock 16550:
//   * MCR bit 1 (normally "manual RTS") enables the controller's automatic
//     CTS/RTS flow control instead.  RTS is generated from the RX FIFO
//     watermark and cannot be forced by software.
//   * LCR bit 6 (break control) is not implemented: it is not stored and reads
//     back 0.  1.5 stop bits, which the 16550 LCR cannot encode, are only
//     reachable through the custom CONFIG register.
//   * FCR bit 0 (FIFO enable) is hardwired on: the FIFOs always exist.
//   * FIFO trigger levels are the uart_top watermark indexes (1/4/8/depth-2).
//   * Reading LSR clears the sticky line-status error bits, as on a real
//     16550.  The controller's ERROR register is write-1-to-clear only, so the
//     bridge issues a one-cycle W1C write on the cycle after an LSR read; APB
//     guarantees a SETUP cycle there, so it can never collide with a real
//     transfer.
// ============================================================================
`ifndef UART_16550_BRIDGE_SV
`define UART_16550_BRIDGE_SV

`include "uart_top.sv"

module uart_16550_bridge
  import uart_pkg::*;
#(
  parameter int DIV_W         = 16,
  parameter int RX_FIFO_DEPTH = 16,
  parameter int TX_FIFO_DEPTH = 16,
  parameter int CTRL_RESET    = 5'h3   // TX_EN | RX_EN: usable without a sequencer
) (
  input  logic                  PCLK,
  input  logic                  PRESETn,

  input  logic                  PSEL,
  input  logic                  PENABLE,
  input  logic                  PWRITE,
  input  logic [7:0]            PADDR,
  input  logic [31:0]           PWDATA,
  input  logic [3:0]            PSTRB,
  input  logic [2:0]            PPROT,
  output logic [31:0]           PRDATA,
  output logic                  PREADY,
  output logic                  PSLVERR,

  input  logic                  rxd,
  output logic                  txd,
  input  logic                  cts_n,
  output logic                  rts_n,

  output logic                  irq
);

  // --------------------------------------------------------------------------
  // Bus decoding
  // --------------------------------------------------------------------------
  wire clk   = PCLK;
  wire rst_n = PRESETn;

  wire        apb_access = PSEL & PENABLE;
  wire [2:0]  reg_ofs    = PADDR[2:0];
  wire [1:0]  lane       = PADDR[1:0];
  wire [7:0]  byte_data  = PWDATA[8*lane +: 8];
  wire        byte_strb  = PSTRB[lane];
  wire        addr_ok    = (PADDR[7:3] == 5'b00000);

  // --------------------------------------------------------------------------
  // Bridge-local shadow registers
  // --------------------------------------------------------------------------
  logic [7:0] lcr_shadow;
  logic [3:0] ier_shadow;
  logic [7:0] fcr_shadow;
  logic [4:0] mcr_shadow;
  logic [7:0] scr_shadow;

  wire dlab = lcr_shadow[7];         // divisor-latch access bit

  wire ro_offset     = (reg_ofs == 3'd5) || (reg_ofs == 3'd6); // LSR / MSR
  wire access_error  = apb_access && (!addr_ok ||
                                      (PWRITE && (!byte_strb || ro_offset)));
  wire shadow_write  = apb_access && PWRITE && addr_ok && byte_strb;

  // --------------------------------------------------------------------------
  // LSR-read error clearing (see the header note)
  // --------------------------------------------------------------------------
  wire lsr_read = apb_access && !PWRITE && addr_ok && (reg_ofs == 3'd5);

  logic lsr_read_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lsr_read_q <= 1'b0;
    else        lsr_read_q <= lsr_read;
  end
  wire err_clr = lsr_read_q;         // one-cycle synthetic W1C of ERROR

  // --------------------------------------------------------------------------
  // Translated controller access
  // --------------------------------------------------------------------------
  logic        dut_sel;
  logic [7:0]  dut_addr;
  logic [31:0] dut_wdata;
  logic [3:0]  dut_pstrb;

  wire dut_psel    = (PSEL & dut_sel) | err_clr;
  wire dut_penable = PENABLE | err_clr;
  wire dut_pwrite  = err_clr ? 1'b1 : PWRITE;

  // Every DUT-facing signal is a plain module-level net so that no conditional
  // expression (with package constants) appears inside a port connection.
  logic [7:0]  dut_paddr;
  logic [31:0] dut_pwdata;
  logic [3:0]  dut_pstrb_w;

  assign dut_paddr   = err_clr ? ADDR_ERROR : dut_addr;
  assign dut_pwdata  = err_clr ? 32'h0000_000F : dut_wdata;
  assign dut_pstrb_w = err_clr ? 4'h1 : dut_pstrb;

  // --------------------------------------------------------------------------
  // Internal controller instance
  // --------------------------------------------------------------------------
  logic [31:0] dut_prdata;
  logic        dut_pready, dut_pslverr;

  logic [6:0]  dut_status;
  logic [3:0]  dut_error;
  logic [$clog2(RX_FIFO_DEPTH+1)-1:0] dut_rx_level;
  logic [$clog2(TX_FIFO_DEPTH+1)-1:0] dut_tx_level;
  logic        dut_cts_sync;
  logic [5:0]  dut_cfg_active;
  logic        dut_flow_en;
  logic        dut_apb_illegal;

  uart_top #(
    .DIV_W         (DIV_W),
    .RX_FIFO_DEPTH (RX_FIFO_DEPTH),
    .TX_FIFO_DEPTH (TX_FIFO_DEPTH),
    .CTRL_RESET    (CTRL_RESET)
  ) u_dut (
    .PCLK         (PCLK),
    .PRESETn      (PRESETn),
    .PSEL         (dut_psel),
    .PENABLE      (dut_penable),
    .PWRITE       (dut_pwrite),
    .PADDR        (dut_paddr),
    .PWDATA       (dut_pwdata),
    .PSTRB        (dut_pstrb_w),
    .PPROT        (PPROT),
    .PRDATA       (dut_prdata),
    .PREADY       (dut_pready),
    .PSLVERR      (dut_pslverr),
    .rxd          (rxd),
    .txd          (txd),
    .cts_n        (cts_n),
    .rts_n        (rts_n),
    .status_o     (dut_status),
    .error_o      (dut_error),
    .rx_level_o   (dut_rx_level),
    .tx_level_o   (dut_tx_level),
    .cts_sync_o   (dut_cts_sync),
    .flow_en_o    (dut_flow_en),
    .cfg_active_o (dut_cfg_active),
    .apb_illegal_o(dut_apb_illegal),
    .irq          (irq)
  );

  // --------------------------------------------------------------------------
  // Shadow-register updates
  // --------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      lcr_shadow <= 8'h03;    // 8 data bits, no parity, 1 stop, DLAB clear
      ier_shadow <= 4'h0;
      fcr_shadow <= 8'h0;
      mcr_shadow <= 5'h0;
      scr_shadow <= 8'h0;
    end else if (shadow_write) begin
      unique case (reg_ofs)
        3'd1: if (!dlab) ier_shadow <= byte_data[3:0];   // IER (DLAB=0 only)
        3'd2: fcr_shadow <= byte_data;                   // FCR
        // LCR: DLAB (bit 7) is retained, as 16550 semantics require; the
        // unsupported break bit (6) is dropped so it reads back 0.
        3'd3: lcr_shadow <= byte_data & 8'hBF;
        3'd4: mcr_shadow <= byte_data[4:0];              // MCR
        3'd7: scr_shadow <= byte_data;                   // SCR
        default: ;
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // Derived 16550 status bytes (built from the controller's explicit outputs)
  // --------------------------------------------------------------------------
  wire tx_empty = (dut_tx_level == 0);

  // IIR: 0x06 line status, 0x04 RX data, 0x02 THR empty, 0x01 no interrupt.
  wire err_pending = ier_shadow[2] && (|dut_error);
  wire rda_pending = ier_shadow[0] && dut_status[ST_RX_VALID_BIT];
  wire tx_pending  = ier_shadow[1] && tx_empty;

  logic [2:0] iid;
  logic       irq_pending;
  always_comb begin
    if (err_pending) begin
      iid = 3'b011;
      irq_pending = 1'b1;
    end else if (rda_pending) begin
      iid = 3'b010;
      irq_pending = 1'b1;
    end else if (tx_pending) begin
      iid = 3'b001;
      irq_pending = 1'b1;
    end else begin
      iid = 3'b000;
      irq_pending = 1'b0;
    end
  end
  wire [7:0] iir_byte = {4'b0000, iid, !irq_pending};

  // LSR: [7]err-in-fifo [6]TEMT [5]THRE [4]break [3]frame [2]parity
  //      [1]overrun [0]data ready
  wire [7:0] lsr_byte = {1'b0,
                         (!dut_status[ST_TX_BUSY_BIT] && tx_empty),  // TEMT
                         tx_empty,                                  // THRE
                         dut_error[ERR_BREAK_BIT],
                         dut_error[ERR_FRAME_BIT],
                         dut_error[ERR_PARITY_BIT],
                         dut_error[ERR_OVERRUN_BIT],
                         dut_status[ST_RX_VALID_BIT]};

  // MSR: [4]CTS (the pin is active low), no modem-status interrupt bits
  wire [7:0] msr_byte = {3'b000, ~dut_cts_sync, 4'b0000};

  // --------------------------------------------------------------------------
  // Register translation
  //
  // The access translation and the read-data mux are two separate combinational
  // blocks on purpose: the read byte depends on the controller's PRDATA, and
  // keeping it in the same block as the translated address would make the
  // controller's combinational read path look like a loop back into itself.
  // --------------------------------------------------------------------------
  logic [7:0] rd_byte;

  always_comb begin
    // Defaults: no controller access, harmless address.
    dut_sel   = 1'b0;
    dut_addr  = ADDR_STATUS;
    dut_wdata = 32'h0;
    dut_pstrb = 4'h1;

    if (apb_access && addr_ok) begin
      if (PWRITE && byte_strb && !ro_offset) begin
        // Offsets 0x05/0x06 can never reach here (rejected above), so the case
        // is intentionally not exhaustive.
        // verilator lint_off CASEINCOMPLETE
        unique case (reg_ofs)
          // 0x00: THR (DLAB=0) or DLL (DLAB=1)
          3'd0: begin
            dut_sel   = 1'b1;
            dut_addr  = dlab ? ADDR_BAUD : ADDR_TXDATA;
            dut_wdata = {24'h0, byte_data};
            dut_pstrb = 4'h1;
          end
          // 0x01: IER (DLAB=0) or DLM (DLAB=1)
          3'd1: begin
            dut_sel = 1'b1;
            if (dlab) begin
              dut_addr  = ADDR_BAUD;
              dut_wdata = {16'h0, byte_data, 8'h00};
              dut_pstrb = 4'h2;
            end else begin
              // 16550 IER -> custom IEN:
              //   IER[2] line status -> IEN[0] error
              //   IER[0] RX data     -> IEN[2] RX FIFO not empty
              //   IER[1] THR empty   -> IEN[5] TX FIFO empty
              dut_addr  = ADDR_IEN;
              dut_wdata = {26'h0, byte_data[1], 1'b0, 1'b0,
                           byte_data[0], 1'b0, byte_data[2]};
              dut_pstrb = 4'h1;
            end
          end
          // 0x02: FCR (FIFO enable bit 0 is hardwired on)
          3'd2: begin
            dut_sel   = 1'b1;
            dut_addr  = ADDR_FCR;
            dut_wdata = {24'h0, 4'b0000, byte_data[7:6],
                         byte_data[2], byte_data[1]};
            dut_pstrb = 4'h1;
          end
          // 0x03: LCR -> custom CONFIG
          3'd3: begin
            dut_sel   = 1'b1;
            dut_addr  = ADDR_CONFIG;
            dut_wdata = {26'h0,
                         (byte_data[2] ? 2'b10 : 2'b00),                // stop
                         (!byte_data[3] ? 2'b00 :
                          (byte_data[4] ? 2'b01 : 2'b10)),              // parity
                         byte_data[1:0]};                               // data
            dut_pstrb = 4'h1;
          end
          // 0x04: MCR -> custom CTRL (TX/RX always enabled)
          3'd4: begin
            dut_sel   = 1'b1;
            dut_addr  = ADDR_CTRL;
            dut_wdata = {27'h0, byte_data[1],      // bit4: auto flow control
                         1'b0,                     // bit3: RST_ERR strobe
                         byte_data[4],             // bit2: loopback
                         1'b1, 1'b1};              // bit1: RX_EN, bit0: TX_EN
            dut_pstrb = 4'h1;
          end
          3'd7: ;                                  // SCR: bridge-local only
        endcase
        // verilator lint_on CASEINCOMPLETE
      end else if (!PWRITE) begin
        unique case (reg_ofs)
          // 0x00: RBR (DLAB=0) or DLL (DLAB=1)
          3'd0: begin
            dut_sel  = 1'b1;
            dut_addr = dlab ? ADDR_BAUD : ADDR_RXDATA;
          end
          // 0x01: DLM (DLAB=1); IER is bridge-local
          3'd1: if (dlab) begin
            dut_sel  = 1'b1;
            dut_addr = ADDR_BAUD;
          end
          default: ;
        endcase
      end
    end
  end

  // Read-data mux (bridge-local registers, or the controller's PRDATA byte).
  always_comb begin
    rd_byte = 8'h00;
    if (apb_access && addr_ok && !PWRITE) begin
      unique case (reg_ofs)
        3'd0: ;                                  // controller (RBR / DLL)
        3'd1: if (!dlab) rd_byte = {4'h0, ier_shadow};
        3'd2: rd_byte = iir_byte;
        3'd3: rd_byte = lcr_shadow;
        3'd4: rd_byte = {3'h0, mcr_shadow};
        3'd5: rd_byte = lsr_byte;
        3'd6: rd_byte = msr_byte;
        3'd7: rd_byte = scr_shadow;
      endcase
      // Bytes sourced from the controller (RBR low byte, DLL/DLM halves).
      if (dut_sel)
        rd_byte = (reg_ofs == 3'd1) ? dut_prdata[15:8] : dut_prdata[7:0];
    end
  end

  // Byte placed in the addressed lane; all other lanes read as zero.
  always_comb begin
    PRDATA = 32'h0;
    PRDATA[8*lane +: 8] = rd_byte;
  end

  assign PREADY  = 1'b1;
  assign PSLVERR = access_error;

  // Translated accesses are always legal for the controller; any mismatch
  // would indicate a bridge bug, so keep those signals observable.
  wire _unused = &{1'b0, dut_pready, dut_pslverr, dut_apb_illegal,
                   dut_rx_level, dut_cfg_active, dut_flow_en,
                   dut_prdata[31:16], fcr_shadow, 1'b0};

endmodule : uart_16550_bridge

`endif
