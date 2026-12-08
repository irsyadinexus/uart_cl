// ============================================================================
// uart_fcov.sv
// ----------------------------------------------------------------------------
// Functional-coverage monitor for the UART controller.
//
// SystemVerilog covergroups are not supported by the open-source simulators
// used in this project, so functional coverage is expressed with SVA
// `cover property` statements (counted by Verilator's user coverage).  The body
// is guarded with `ifdef VERILATOR, so Icarus Verilog -- which does not support
// SVA cover -- still compiles this as an (empty) module.
//
// All stimulus inputs are explicit ports.  The testbenches drive them from the
// controller's observability outputs (status_o / error_o / rx_level_o /
// tx_level_o / cts_sync_o / flow_en_o / cfg_active_o / apb_illegal_o) and from
// the two FIFO push strobes, so the monitor needs no hierarchical references
// into the design.
//
// Coverage goals:
//   * every one of the 36 valid frame configurations is transmitted
//   * the receiver delivers the all-zero, all-one, 0x55/0xAA and mixed patterns
//   * each error condition (parity, frame, overrun, break) is observed
//   * both FIFOs are observed full, and both level interrupts are exercised
//   * hardware flow control really stalls on CTS and deasserts RTS
//   * a configuration update is both pending and applied
//   * PSLVERR is produced for read-only writes and misaligned accesses
//   * the 16550 bridge reports each IIR source and LSR.TEMT
// ============================================================================
`ifndef UART_FCOV_SV
`define UART_FCOV_SV
`timescale 1ns/1ps
`include "uart_pkg.sv"

module uart_fcov
  import uart_pkg::*;
(
  input logic       clk,
  input logic       rst_n,
  input logic [1:0] cfg_data,
  input logic [1:0] cfg_parity,
  input logic [1:0] cfg_stop,
  // Explicit FIFO push strobes (not the FIFO-not-empty levels).
  input logic       tx_push,
  input logic       rx_push,
  input logic [7:0] rx_data,
  input logic       e_par,
  input logic       e_frm,
  input logic       e_ovr,
  input logic       e_brk,
  // FIFO occupancy / flow-control / configuration observability.
  input logic [4:0] rx_level,
  input logic [4:0] tx_level,
  input logic       rx_full,
  input logic       tx_full,
  input logic       cfg_pending,
  input logic       flow_en,
  input logic       cts_sync,
  input logic       rts_n,
  // APB violations, split so each cause has its own bin.
  input logic       apb_illegal,
  input logic       illegal_ro,
  input logic       illegal_mis,
  // 16550 bridge status bytes (0 when the bridge is not instantiated).
  input logic [7:0] iir_byte,
  input logic [7:0] lsr_byte
);

`ifdef VERILATOR
  // Rising edge of checkable conditions.
  logic cfg_pending_q;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) cfg_pending_q <= 1'b0;
    else        cfg_pending_q <= cfg_pending;

  // The shadowed format/divisor is applied on the cycle pending clears.
  wire cfg_apply = cfg_pending_q && !cfg_pending;

  // ---- frame-configuration cross coverage: all 36 valid combinations ----
  // Enumerated explicitly (not a generate loop) so each combination is a
  // distinct, named coverage bin -- Verilator merges generate-array points
  // into a single wildcarded bin, which would hide the per-config detail.
  //   naming: cp_d<bits>_<N|E|O>_s<stops>
  cp_d5_N_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_NONE && cfg_stop==STOP_1);
  cp_d5_N_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_NONE && cfg_stop==STOP_1_5);
  cp_d5_N_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_NONE && cfg_stop==STOP_2);
  cp_d5_E_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1);
  cp_d5_E_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1_5);
  cp_d5_E_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_EVEN && cfg_stop==STOP_2);
  cp_d5_O_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_ODD && cfg_stop==STOP_1);
  cp_d5_O_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_ODD && cfg_stop==STOP_1_5);
  cp_d5_O_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd0 && cfg_parity==PAR_ODD && cfg_stop==STOP_2);
  cp_d6_N_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_NONE && cfg_stop==STOP_1);
  cp_d6_N_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_NONE && cfg_stop==STOP_1_5);
  cp_d6_N_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_NONE && cfg_stop==STOP_2);
  cp_d6_E_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1);
  cp_d6_E_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1_5);
  cp_d6_E_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_EVEN && cfg_stop==STOP_2);
  cp_d6_O_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_ODD && cfg_stop==STOP_1);
  cp_d6_O_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_ODD && cfg_stop==STOP_1_5);
  cp_d6_O_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd1 && cfg_parity==PAR_ODD && cfg_stop==STOP_2);
  cp_d7_N_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_NONE && cfg_stop==STOP_1);
  cp_d7_N_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_NONE && cfg_stop==STOP_1_5);
  cp_d7_N_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_NONE && cfg_stop==STOP_2);
  cp_d7_E_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1);
  cp_d7_E_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1_5);
  cp_d7_E_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_EVEN && cfg_stop==STOP_2);
  cp_d7_O_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_ODD && cfg_stop==STOP_1);
  cp_d7_O_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_ODD && cfg_stop==STOP_1_5);
  cp_d7_O_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd2 && cfg_parity==PAR_ODD && cfg_stop==STOP_2);
  cp_d8_N_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_NONE && cfg_stop==STOP_1);
  cp_d8_N_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_NONE && cfg_stop==STOP_1_5);
  cp_d8_N_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_NONE && cfg_stop==STOP_2);
  cp_d8_E_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1);
  cp_d8_E_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_EVEN && cfg_stop==STOP_1_5);
  cp_d8_E_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_EVEN && cfg_stop==STOP_2);
  cp_d8_O_s1    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_ODD && cfg_stop==STOP_1);
  cp_d8_O_s15   : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_ODD && cfg_stop==STOP_1_5);
  cp_d8_O_s2    : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_push && cfg_data==2'd3 && cfg_parity==PAR_ODD && cfg_stop==STOP_2);

  // ---- received data-pattern coverage (FIFO push, not level) ----
  cp_rx_all0  : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_push && rx_data == 8'h00);
  cp_rx_all1  : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_push && rx_data == 8'hFF);
  cp_rx_55    : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_push && rx_data == 8'h55);
  cp_rx_aa    : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_push && rx_data == 8'hAA);
  cp_rx_mixed : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_push && rx_data != 8'h00 && rx_data != 8'hFF);

  // ---- error-event coverage ----
  cp_err_parity  : cover property (@(posedge clk) disable iff (!rst_n) e_par);
  cp_err_frame   : cover property (@(posedge clk) disable iff (!rst_n) e_frm);
  cp_err_overrun : cover property (@(posedge clk) disable iff (!rst_n) e_ovr);
  cp_err_break   : cover property (@(posedge clk) disable iff (!rst_n) e_brk);

  // ---- FIFO occupancy ----
  cp_fifo_rx_full : cover property (@(posedge clk) disable iff (!rst_n) rx_full);
  cp_fifo_tx_full : cover property (@(posedge clk) disable iff (!rst_n) tx_full);

  // ---- level interrupts ----
  // The RX-level interrupt is asserted once the FIFO reaches the 8-entry
  // watermark (index 2); the TX-level interrupt uses the default watermark 0,
  // i.e. it fires exactly when the TX FIFO is empty.
  cp_fifo_rx_level_irq : cover property (@(posedge clk) disable iff (!rst_n)
                  rx_level >= 5'd8);
  cp_fifo_tx_level_irq : cover property (@(posedge clk) disable iff (!rst_n)
                  tx_level == 5'd0);

  // ---- hardware flow control ----
  // Bytes queued but held back by CTS, and RTS actively deasserted because the
  // RX FIFO reached its watermark.
  cp_flow_cts_stall : cover property (@(posedge clk) disable iff (!rst_n)
                  flow_en && cts_sync && (tx_level != 5'd0));
  cp_flow_rts_deassert : cover property (@(posedge clk) disable iff (!rst_n)
                  flow_en && rts_n);

  // ---- configuration shadowing ----
  cp_cfg_pending : cover property (@(posedge clk) disable iff (!rst_n)
                  cfg_pending);
  cp_cfg_apply   : cover property (@(posedge clk) disable iff (!rst_n)
                  cfg_apply);

  // ---- APB hardening ----
  cp_apb_slverr_ro : cover property (@(posedge clk) disable iff (!rst_n)
                  apb_illegal && illegal_ro);
  cp_apb_slverr_misaligned : cover property (@(posedge clk) disable iff (!rst_n)
                  apb_illegal && illegal_mis);

  // ---- 16550 bridge ----
  cp_bridge_iir_line : cover property (@(posedge clk) disable iff (!rst_n)
                  iir_byte == 8'h06);
  cp_bridge_iir_rx   : cover property (@(posedge clk) disable iff (!rst_n)
                  iir_byte == 8'h04);
  cp_bridge_iir_tx   : cover property (@(posedge clk) disable iff (!rst_n)
                  iir_byte == 8'h02);
  cp_bridge_lsr_temt : cover property (@(posedge clk) disable iff (!rst_n)
                  lsr_byte[6]);
`endif

endmodule : uart_fcov

`endif
