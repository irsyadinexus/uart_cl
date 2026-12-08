`timescale 1ns/1ps
// ============================================================================
// uart_tx_checker.sv
// ----------------------------------------------------------------------------
// Independent UART transmitter checker.
//
// The checker only looks at the serial line.  It does not read any internal
// state of the design under test, so a transmitter bug cannot hide behind the
// DUT's own view of what it sent.
//
// Every expected byte is pushed with `exp_valid`, together with the frame
// format that byte will be sent with (`exp_cfg`).  Frame formats are queued
// per byte: a frame that starts after a CONFIG change is checked against the
// format that was in force when the byte was queued, not against the live
// `cfg` input.
//
// Frame format encoding is the controller's CONFIG layout:
//   exp_cfg[1:0] = data bits (0->5 .. 3->8)
//   exp_cfg[3:2] = parity (0 none, 1 even, 2 odd, 3 none)
//   exp_cfg[5:4] = stop bits (0 -> 1, 1 -> 1.5, 2 -> 2)
//
// Timing: BIT_CLKS clocks per bit.  A falling edge on the idle-high line starts
// a frame; the start bit is validated at its centre (BIT_CLKS/2 later) and each
// following bit is sampled one bit period apart.
//
// No `initial`, no delays, no SVA, no unbounded loops: it runs unchanged on
// Icarus Verilog and Verilator.
// ============================================================================
`ifndef UART_TX_CHECKER_SV
`define UART_TX_CHECKER_SV

`include "uart_pkg.sv"

module uart_tx_checker
  import uart_pkg::*;
#(
  parameter int BIT_CLKS = 64
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        txd,        // serial line under observation
  input  logic [5:0]  cfg,        // live DUT frame format (informational only)
  input  logic        exp_valid,  // pulse: queue exp_data/exp_cfg
  input  logic [7:0]  exp_data,
  input  logic [5:0]  exp_cfg,
  output logic        checker_busy,
  output logic        error,      // one-cycle pulse on any mismatch
  output int unsigned checked_cnt
);

  localparam int QUEUE_DEPTH = 256;
  localparam int HALF_BIT    = BIT_CLKS / 2;

  // --------------------------------------------------------------------------
  // Expected-frame queue (one entry per byte the DUT accepted)
  // --------------------------------------------------------------------------
  logic [7:0] q_data [0:QUEUE_DEPTH-1];
  logic [5:0] q_cfg  [0:QUEUE_DEPTH-1];
  int         q_wr, q_rd, q_cnt;
  // Single-cycle queue intent.  A push and a pop in the same cycle must leave
  // the occupancy unchanged, so pointers and count are updated in one place at
  // the end of the clocked block.
  logic       q_push, q_pop;

  // --------------------------------------------------------------------------
  // Frame parser
  // --------------------------------------------------------------------------
  typedef enum logic [2:0] {
    S_IDLE,
    S_START,
    S_DATA,
    S_PARITY,
    S_STOP1,
    S_STOP2,
    S_STOPH
  } state_e;

  state_e             state;
  logic               txd_q;         // previous line sample (edge detect)
  int                 cnt;           // clocks until the next sample
  int                 bit_i;         // data-bit index
  logic [7:0]         sh;            // reconstructed payload
  logic               par_rx;
  logic [7:0]         cur_data;      // expectation for the frame in flight
  logic [3:0]         nbits;
  logic               par_en;
  logic               even_par;
  logic [1:0]         stop_mode;

  // `cfg` is deliberately not used for checking: the parser relies on the
  // per-byte queued format.  Keep it observable for waveform inspection.
  wire _unused = &{1'b0, cfg, 1'b0};

  assign checker_busy = (state != S_IDLE);

  // parity the transmitter should have produced for this payload
  function automatic logic exp_parity(input logic [7:0] d, input int nb,
                                      input logic even);
    logic p;
    p = 1'b0;
    for (int i = 0; i < 8; i++)
      if (i < nb) p = p ^ d[i];
    return even ? p : ~p;
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= S_IDLE;
      txd_q       <= 1'b1;
      cnt         <= 0;
      bit_i       <= 0;
      sh          <= 8'h00;
      par_rx      <= 1'b0;
      cur_data    <= 8'h00;
      nbits       <= 4'd8;
      par_en      <= 1'b0;
      even_par    <= 1'b0;
      stop_mode   <= 2'd0;
      q_wr        <= 0;
      q_rd        <= 0;
      q_cnt       <= 0;
      q_push      <= 1'b0;
      q_pop       <= 1'b0;
      error       <= 1'b0;
      checked_cnt <= 0;
    end else begin
      error <= 1'b0;
      txd_q <= txd;

      // ----------------------------------------------------------------------
      // Queue a new expectation
      // ----------------------------------------------------------------------
      q_push = 1'b0;
      q_pop  = 1'b0;
      if (exp_valid) begin
        q_data[q_wr] <= exp_data;
        q_cfg[q_wr]  <= exp_cfg;
        q_push       = 1'b1;
      end

      // ----------------------------------------------------------------------
      // Frame parser
      // ----------------------------------------------------------------------
      case (state)
        // --------------------------------------------------------------------
        S_IDLE: begin
          if (txd_q && !txd) begin          // idle-high -> low: start bit
            if (q_cnt == 0) begin
              // A frame with no expectation is a scoreboard error; skip it.
              error <= 1'b1;
            end else begin
              cur_data  <= q_data[q_rd];
              nbits     <= {2'b00, q_cfg[q_rd][1:0]} + 4'd5;
              par_en    <= (q_cfg[q_rd][3:2] == PAR_EVEN) ||
                           (q_cfg[q_rd][3:2] == PAR_ODD);
              even_par  <= (q_cfg[q_rd][3:2] == PAR_EVEN);
              stop_mode <= q_cfg[q_rd][5:4];
              bit_i     <= 0;
              sh        <= 8'h00;
              cnt       <= HALF_BIT - 1;     // sample at the start-bit centre
              state     <= S_START;
            end
          end
        end

        // --------------------------------------------------------------------
        S_START: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else if (txd != 1'b0) begin
            error <= 1'b1;                  // no valid start bit at its centre
            state <= S_IDLE;
          end else begin
            cnt   <= BIT_CLKS - 1;
            state <= S_DATA;
          end
        end

        // --------------------------------------------------------------------
        S_DATA: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else begin
            sh[bit_i[2:0]] <= txd;          // LSB first
            cnt <= BIT_CLKS - 1;
            if (bit_i == int'(nbits) - 1) begin
              if (par_en) state <= S_PARITY;
              else        state <= S_STOP1;
            end else begin
              bit_i <= bit_i + 1;
            end
          end
        end

        // --------------------------------------------------------------------
        S_PARITY: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else begin
            par_rx <= txd;
            cnt    <= BIT_CLKS - 1;
            state  <= S_STOP1;
          end
        end

        // --------------------------------------------------------------------
        S_STOP1: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else begin
            if (txd != 1'b1) begin
              error <= 1'b1;                // stop bit must be high
              state <= S_IDLE;
              // A malformed frame is still counted, so the scoreboard stays
              // synchronised with the producer.
              if (q_cnt != 0) begin
                q_pop       = 1'b1;
                checked_cnt <= checked_cnt + 1;
              end
            end else if (stop_mode == STOP_2) begin
              cnt   <= BIT_CLKS - 1;
              state <= S_STOP2;
            end else if (stop_mode == STOP_1_5) begin
              cnt   <= HALF_BIT - 1;        // half stop bit
              state <= S_STOPH;
            end else begin
              state <= S_IDLE;
              if (q_cnt != 0) q_pop = 1'b1;
              checked_cnt <= checked_cnt + 1;
              if ((sh & 8'hFF >> (8 - int'(nbits))) !==
                  (cur_data & 8'hFF >> (8 - int'(nbits))))
                error <= 1'b1;
              if (par_en && (par_rx !== exp_parity(cur_data, int'(nbits),
                                                   even_par)))
                error <= 1'b1;
            end
          end
        end

        // --------------------------------------------------------------------
        S_STOP2: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else begin
            state <= S_IDLE;
            if (txd != 1'b1) error <= 1'b1;
            if (q_cnt != 0) q_pop = 1'b1;
            checked_cnt <= checked_cnt + 1;
            if ((sh & 8'hFF >> (8 - int'(nbits))) !==
                (cur_data & 8'hFF >> (8 - int'(nbits))))
              error <= 1'b1;
            if (par_en && (par_rx !== exp_parity(cur_data, int'(nbits),
                                                 even_par)))
              error <= 1'b1;
          end
        end

        // --------------------------------------------------------------------
        S_STOPH: begin
          if (cnt != 0) begin
            cnt <= cnt - 1;
          end else begin
            state <= S_IDLE;
            if (txd != 1'b1) error <= 1'b1;
            if (q_cnt != 0) q_pop = 1'b1;
            checked_cnt <= checked_cnt + 1;
            if ((sh & 8'hFF >> (8 - int'(nbits))) !==
                (cur_data & 8'hFF >> (8 - int'(nbits))))
              error <= 1'b1;
            if (par_en && (par_rx !== exp_parity(cur_data, int'(nbits),
                                                 even_par)))
              error <= 1'b1;
          end
        end

        // verilator coverage_off
        default: state <= S_IDLE;
        // verilator coverage_on
      endcase

      // ----------------------------------------------------------------------
      // Queue pointers and occupancy, updated once so that a simultaneous push
      // and pop leaves the occupancy unchanged.
      // ----------------------------------------------------------------------
      if (q_push) q_wr <= (q_wr == QUEUE_DEPTH-1) ? 0 : q_wr + 1;
      if (q_pop)  q_rd <= (q_rd == QUEUE_DEPTH-1) ? 0 : q_rd + 1;

      if (q_push && q_pop) begin
        // occupancy unchanged
      end else if (q_push) begin
        if (q_cnt == QUEUE_DEPTH) begin
          // Queue overflow: report it and drop the oldest expectation.
          error <= 1'b1;
          q_rd  <= (q_rd == QUEUE_DEPTH-1) ? 0 : q_rd + 1;
        end else begin
          q_cnt <= q_cnt + 1;
        end
      end else if (q_pop) begin
        q_cnt <= (q_cnt == 0) ? 0 : q_cnt - 1;
      end
    end
  end

endmodule : uart_tx_checker

`endif
