`timescale 1ns / 1ps

// -----------------------------------------------------------------------------
// tb_data_array - self-checking testbench for data_array
//
// Run:  make sim top_module=tb_data_array
//
// Methodology
//   * Stimulus is driven on the falling edge, the DUT samples on the rising
//     edge and line_data_out is checked on the next falling edge.
//   * A reference model (model[set][way]) holds one cache line per set/way.
//     Writes are merged into it byte by byte using the byte-enable vector
//     `we`, so partial writes are checked as well as full line fills.
//   * For every read the expected line is taken from the model at the rising
//     edge that samples the address and pushed through an expectation pipeline
//     advanced by `en`, like the DUT's read register. Writes are applied to the
//     model after that edge, so a read and a write of the same line in the same
//     cycle expects the old data (read-first BRAM behaviour).
//   * The write and read ports are driven independently: helpers that use one
//     port drive random addresses / data on the other one to show they are
//     ignored, and dedicated tests use both ports in the same cycle.
//   * On a mismatch the checker reports which words (banks) are wrong and
//     whether the returned line belongs to another set/way, which makes
//     addressing / aliasing problems easy to spot.
//
// Interface assumptions
//   * Write port: (wr_index_in = set, wr_way_in = way), we, line_data_in.
//     Read port:  (rd_index_in = set, rd_way_in = way), line_data_out.
//     Every (set, way) pair is its own line (CACHE_WAYS lines per set, as
//     described in wb_cache.sv: "Each Bank holds all the ways of every line").
//   * we[b] enables byte b of the line; `en` enables the whole array (reads
//     and writes).
//   * Read latency is one cycle (registered BRAM output).
// -----------------------------------------------------------------------------
module tb_data_array;

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  localparam int DATA_WIDTH = 32;  // bits per word / bank
  localparam int LINE_SIZE = 32;  // bytes per line -> 8 banks of 32 bits
  localparam int CACHE_WAYS = 4;
  localparam int INDEX_WIDTH = 4;  // 16 sets

  localparam int READ_LAT = 1;
  localparam int RANDOM_CYCLES = 4000;
  localparam int MAX_ERR_PRINT = 20;

  localparam int SETS = 1 << INDEX_WIDTH;
  localparam int WAY_W = $clog2(CACHE_WAYS);
  localparam int LINE_BITS = LINE_SIZE * 8;
  localparam int WORDS = LINE_BITS / DATA_WIDTH;
  localparam int WORD_BYTES = DATA_WIDTH / 8;

  typedef logic [LINE_BITS-1:0] line_t;
  typedef logic [LINE_SIZE-1:0] be_t;
  typedef logic [INDEX_WIDTH-1:0] index_t;
  typedef logic [WAY_W-1:0] way_t;

  typedef struct packed {
    logic   valid;
    index_t set;
    way_t   way;
    line_t  data;
  } exp_t;

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic clk = 1'b0;
  logic en = 1'b0;
  be_t we = '0;
  index_t wr_index_in = '0;
  way_t wr_way_in = '0;
  line_t line_data_in = '0;
  index_t rd_index_in = '0;
  way_t rd_way_in = '0;
  line_t line_data_out;

  always #5 clk = ~clk;

  data_array #(
      .DATA_WIDTH (DATA_WIDTH),
      .INDEX_WIDTH(INDEX_WIDTH),
      .LINE_SIZE  (LINE_SIZE),
      .CACHE_WAYS (CACHE_WAYS)
  ) dut (
      .clk          (clk),
      .en           (en),
      .we           (we),
      .wr_index_in  (wr_index_in),
      .wr_way_in    (wr_way_in),
      .line_data_in (line_data_in),
      .rd_index_in  (rd_index_in),
      .rd_way_in    (rd_way_in),
      .line_data_out(line_data_out)
  );

  // ---------------------------------------------------------------------------
  // Reference model
  // ---------------------------------------------------------------------------
  line_t model[SETS][CACHE_WAYS];

  function automatic line_t rand_line();
    line_t l;
    for (int i = 0; i < LINE_BITS; i += 32) l[i+:32] = $urandom;
    return l;
  endfunction

  function automatic line_t merge(input line_t old_line, input line_t new_line, input be_t be);
    for (int b = 0; b < LINE_SIZE; b++) if (be[b]) old_line[b*8+:8] = new_line[b*8+:8];
    return old_line;
  endfunction

  // byte enables covering only word (bank) `w`
  function automatic be_t word_be(input int w);
    return be_t'({WORD_BYTES{1'b1}}) << (w * WORD_BYTES);
  endfunction

  // ---------------------------------------------------------------------------
  // Expectation pipeline and checker
  // ---------------------------------------------------------------------------
  logic chk = 1'b0;  // the read in this cycle must be checked
  exp_t pipe[READ_LAT] = '{default: '0};

  int n_checks = 0, n_errors = 0, n_writes = 0, n_partial = 0;

  always @(posedge clk) begin
    if (en) begin
      exp_t e;
      e.valid = chk;
      e.set   = rd_index_in;
      e.way   = rd_way_in;
      e.data  = model[rd_index_in][rd_way_in];
      pipe[0] <= e;
      for (int i = 1; i < READ_LAT; i++) pipe[i] <= pipe[i-1];
    end
  end

  task automatic report_error(input string msg);
    n_errors++;
    if (n_errors <= MAX_ERR_PRINT) $display("[%0t] ERROR: %s", $time, msg);
    else if (n_errors == MAX_ERR_PRINT + 1) $display("[%0t] ... further errors suppressed", $time);
  endtask

  // describe what went wrong with a line: bad words and possible aliasing
  function automatic string diagnose(input line_t got, input line_t exp);
    string s = "bad words:";
    for (int w = 0; w < WORDS; w++)
    if (got[w*DATA_WIDTH+:DATA_WIDTH] !== exp[w*DATA_WIDTH+:DATA_WIDTH]) s = {s, $sformatf(" %0d", w)};
    for (int st = 0; st < SETS; st++)
    for (int wy = 0; wy < CACHE_WAYS; wy++)
    if (model[st][wy] === got) s = {s, $sformatf(" | data matches line of set %0d way %0d", st, wy)};
    return s;
  endfunction

  always @(negedge clk) begin
    exp_t e;
    e = pipe[READ_LAT-1];
    if (e.valid) begin
      n_checks++;
      if (line_data_out !== e.data)
        report_error($sformatf(
            "read set %0d way %0d: %s\n    got      %h\n    expected %h",
            e.set,
            e.way,
            diagnose(
                line_data_out, e.data
            ),
            line_data_out,
            e.data
        ));
    end
  end

  // ---------------------------------------------------------------------------
  // Stimulus helpers - one clock cycle per call, returning on the falling edge
  // ---------------------------------------------------------------------------
  // both ports in one cycle: write (wset, wway, be, data) and read (rset, rway)
  task automatic cycle(input index_t wset, input way_t wway, input be_t be, input line_t data,
                       input bit check_rd, input index_t rset, input way_t rway);
    wr_index_in  = wset;
    wr_way_in    = wway;
    we           = be;
    line_data_in = data;
    rd_index_in  = rset;
    rd_way_in    = rway;
    chk          = check_rd;
    @(negedge clk);
    if (en && be != '0) begin
      model[wset][wway] = merge(model[wset][wway], data, be);
      n_writes++;
      if (be != '1) n_partial++;
    end
    we  = '0;
    chk = 1'b0;
  endtask

  // write only; the read port gets a random address that is not checked
  task automatic write_line(input index_t set, input way_t way, input line_t data,
                            input be_t be = '1);
    cycle(set, way, be, data, 1'b0, $urandom, $urandom);
  endtask

  // read only; the write port gets a random address and data with we == 0,
  // which must be ignored
  task automatic read_line(input index_t set, input way_t way);
    cycle($urandom, $urandom, '0, rand_line(), 1'b1, set, way);
  endtask

  // write one line and read another (or the same one) in the same cycle
  task automatic write_and_read(input index_t wset, input way_t wway, input line_t data,
                                input be_t be, input index_t rset, input way_t rway);
    cycle(wset, wway, be, data, 1'b1, rset, rway);
  endtask

  task automatic idle(input int n = 1);
    repeat (n) cycle('0, '0, '0, '0, 1'b0, '0, '0);
  endtask

  task automatic drain();
    idle(READ_LAT + 1);
  endtask

  task automatic read_all();
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) read_line(s, w);
    drain();
  endtask

  // ---------------------------------------------------------------------------
  // Tests
  // ---------------------------------------------------------------------------
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_data_array);

    $display("tb_data_array: DATA_WIDTH=%0d LINE_SIZE=%0dB (%0d banks) SETS=%0d CACHE_WAYS=%0d",
             DATA_WIDTH, LINE_SIZE, WORDS, SETS, CACHE_WAYS);

    repeat (2) @(negedge clk);
    en = 1'b1;

    // T1: line fill - write a full random line into every set/way
    $display("[T1] fill all %0d lines (full-line writes)", SETS * CACHE_WAYS);
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) write_line(s, w, rand_line());
    idle();

    // T2: read every line back, back-to-back. Since every line holds unique
    // data this also proves that no two (set, way) pairs alias.
    $display("[T2] read back every line");
    read_all();

    // T3: refill a single way and check its neighbours (other ways of the
    // same set and the same way in adjacent sets) are untouched
    $display("[T3] refill one way, neighbours unchanged");
    write_line(5, 1, rand_line());
    read_line(5, 1);
    for (int w = 0; w < CACHE_WAYS; w++) read_line(5, w);
    read_line(4, 1);
    read_line(6, 1);
    read_line(6, 0);
    read_line(4, 2);
    drain();

    // T4: byte enables
    $display("[T4] partial writes: single word, single byte, random byte masks");
    // a) each word (bank) on its own
    for (int w = 0; w < WORDS; w++) begin
      write_line(2, w % CACHE_WAYS, rand_line(), word_be(w));
      read_line(2, w % CACHE_WAYS);
    end
    // b) walking single byte across the whole line
    for (int b = 0; b < LINE_SIZE; b++) begin
      write_line(3, 2, rand_line(), be_t'(1) << b);
      read_line(3, 2);
    end
    // c) random masks, including all-zero (no write)
    for (int i = 0; i < 64; i++) begin
      automatic index_t s = $urandom;
      automatic way_t   w = $urandom;
      write_line(s, w, rand_line(), be_t'($urandom));
      read_line(s, w);
    end
    drain();
    read_all();

    // T5: write followed by a read of the same line in the next cycle
    $display("[T5] write -> read next cycle");
    for (int w = 0; w < CACHE_WAYS; w++) begin
      write_line(8, w, rand_line());
      read_line(8, w);
    end
    drain();

    // T6: en low - writes are blocked and the read output holds its value
    $display("[T6] en low blocks writes and holds the output");
    read_line(9, 3);
    en = 1'b0;
    for (int i = 0; i < 4; i++) write_line($urandom, $urandom, rand_line());  // must be ignored
    write_line(9, 3, rand_line());  // must be ignored too
    en = 1'b1;
    read_line(9, 3);
    drain();
    read_all();

    // T7: both ports in the same cycle
    //   a) write one line while reading a different one: the read returns its
    //      own line and the write lands in the right place
    //   b) write and read the same line in the same cycle: the read returns the
    //      old contents, the next read the new ones
    $display("[T7] simultaneous write and read (different lines / same line)");
    for (int i = 0; i < 32; i++) begin
      automatic index_t ws = $urandom;
      automatic way_t   ww = $urandom;
      automatic index_t rs = $urandom;
      automatic way_t   rw = $urandom;
      if (rs == ws && rw == ww) rw = rw + 1'b1;
      write_and_read(ws, ww, rand_line(), '1, rs, rw);
      read_line(ws, ww);
    end
    for (int w = 0; w < CACHE_WAYS; w++) begin
      write_and_read(10, w, rand_line(), '1, 10, w);  // old data
      read_line(10, w);  // new data
    end
    drain();
    read_all();

    // T8: random traffic on both ports - full fills, partial writes, reads,
    // both in the same cycle, and en stalls
    $display("[T8] %0d random cycles", RANDOM_CYCLES);
    for (int i = 0; i < RANDOM_CYCLES; i++) begin
      automatic int     wop = $urandom_range(99);
      automatic be_t    be = (wop < 15) ? '1 : (wop < 40) ? be_t'($urandom) : '0;
      automatic bit     rd = ($urandom_range(99) < 70);
      en = ($urandom_range(99) >= 5);
      cycle($urandom, $urandom, be, rand_line(), rd, $urandom, $urandom);
    end
    en = 1'b1;
    drain();
    read_all();

    // -------------------------------------------------------------------------
    $display("------------------------------------------------------------");
    $display("tb_data_array: %0d reads checked, %0d writes (%0d partial), %0d errors", n_checks,
             n_writes, n_partial, n_errors);
    if (n_errors != 0) $fatal(1, "tb_data_array FAILED");
    $display("tb_data_array PASSED");
    $finish;
  end

  initial begin
    #1ms;
    $fatal(1, "tb_data_array: timeout");
  end

endmodule
