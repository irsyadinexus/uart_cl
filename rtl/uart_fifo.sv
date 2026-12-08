`timescale 1ns/1ps
// ============================================================================
// uart_fifo.sv
// ----------------------------------------------------------------------------
// Generic synchronous circular FIFO used for both the receive and the
// transmit queues in the UART controller.
//
//   * one clock domain, no asynchronous handshakes
//   * `clear` has priority over `push` and `pop` (flushes to empty)
//   * a push is accepted when the FIFO is not full OR an entry is popped in the
//     same cycle, so a byte is never dropped merely because the last free slot
//     is being freed concurrently
//   * `rdata` is the entry at the head of the queue (combinational), so a
//     consumer that pops can use it in the same cycle
//
// No `initial`, no delays, no unbounded loops: fully synthesizable.
// ============================================================================
`ifndef UART_FIFO_SV
`define UART_FIFO_SV

module uart_fifo #(
  parameter int DATA_W = 8,
  parameter int DEPTH  = 16
) (
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      clear,    // flush (highest priority)
  input  logic                      push,     // enqueue wdata
  input  logic [DATA_W-1:0]         wdata,
  input  logic                      pop,      // dequeue current rdata
  output logic [DATA_W-1:0]         rdata,
  output logic                      empty,
  output logic                      full,
  output logic [$clog2(DEPTH+1)-1:0] level
);

  localparam int PTR_W = (DEPTH > 1) ? $clog2(DEPTH) : 1;
  localparam int LVL_W = $clog2(DEPTH + 1);
  localparam logic [PTR_W-1:0] LAST = PTR_W'(DEPTH - 1);

  logic [DATA_W-1:0] mem [0:DEPTH-1];
  logic [PTR_W-1:0]  head;      // next write position
  logic [PTR_W-1:0]  tail;      // current read position
  logic [LVL_W-1:0]  count;     // occupancy

  assign rdata = mem[tail];
  assign empty = (count == '0);
  assign full  = (count == LVL_W'(DEPTH));
  assign level = count;

  // A push into a full FIFO is legal when a pop frees a slot this cycle.
  wire push_ok = push && (!full || pop) && !clear;
  wire pop_ok  = pop && !empty && !clear;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      head  <= '0;
      tail  <= '0;
      count <= '0;
    end else if (clear) begin
      head  <= '0;
      tail  <= '0;
      count <= '0;
    end else begin
      if (push_ok) begin
        mem[head] <= wdata;
        head      <= (head == LAST) ? '0 : head + 1'b1;
      end
      if (pop_ok) begin
        tail <= (tail == LAST) ? '0 : tail + 1'b1;
      end
      if (push_ok && !pop_ok)
        count <= count + 1'b1;
      else if (pop_ok && !push_ok)
        count <= count - 1'b1;
      // simultaneous push/pop on a non-full, non-empty FIFO: count unchanged
    end
  end

endmodule : uart_fifo

`endif
