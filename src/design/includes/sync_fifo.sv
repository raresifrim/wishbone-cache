module sync_fifo #(
    parameter int DEPTH = 8,
    parameter type DATA_T = logic [31:0],
    parameter string FIFO_NAME = "",
    parameter int DEBUG = 1
) (
    input  logic  clk,
    input  logic  rst,
    input  logic  i_clear,
    input  logic  i_wr_en,  // Write enable
    input  logic  i_rd_en,  // Read enable
    input  DATA_T i_data,   // Data written into FIFO
    output DATA_T o_data,   // Data read from FIFO
    output logic  o_empty,  // FIFO is empty when high
    output logic  o_full    // FIFO is full when high,
);

  localparam int AW = $clog2(DEPTH);

  logic [AW:0] wptr;
  logic [AW:0] rptr;
  DATA_T fifo[DEPTH];

  always_ff @(posedge clk) begin
    if (rst || i_clear) begin
      wptr <= 0;
    end else begin
      logic [AW:0] wbin;
      wbin = wptr + 1'(i_wr_en & !o_full);
      wptr <= wbin;
      if (i_wr_en & !o_full)
        // address bits only; wptr[AW] is the wrap bit and would index
        // past this DEPTH-entry array (harmless under Verilator, which
        // masks power-of-two indices, but out of bounds under xsim).
        fifo[wptr[AW-1:0]] <= i_data;
    end
  end

  initial begin
    if (DEBUG)
      $monitor(
          "[%0t] [FIFO %s] wr_en=%0b din=0x%0h rd_en=%0b dout=0x%0h empty=%0b full=%0b",
          $time,
          FIFO_NAME,
          i_wr_en,
          i_data,
          i_rd_en,
          o_data,
          o_empty,
          o_full
      );
  end

  always_ff @(posedge clk) begin
    if (rst || i_clear) begin
      rptr   <= 0;
      o_data <= '0;
    end else begin
      logic [AW:0] rbin;
      rbin = rptr + 1'(i_rd_en & !o_empty);
      rptr   <= rbin;
      o_data <= fifo[rptr[AW-1:0]];  // address bits only (wptr[AW] is wrap)
    end
  end

  assign o_full  = (wptr[AW] != rptr[AW]) && (wptr[AW-1:0] == rptr[AW-1:0]);
  assign o_empty = (rptr == wptr);

endmodule
