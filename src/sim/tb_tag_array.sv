`timescale 1ns / 1ps

// -----------------------------------------------------------------------------
// tb_tag_array - self-checking testbench for tag_array
//
// Run:  make sim top_module=tb_tag_array
//
// Methodology
//   * All stimulus is driven on the falling edge, the DUT samples on the rising
//     edge and the outputs are checked on the next falling edge, so there are
//     no TB/DUT races.
//   * A reference model (model_tag[set][way]) mirrors the contents of the tag
//     RAMs. For every lookup the expected way mask / hit is computed from the
//     model at the rising edge the request is sampled (read-first, exactly like
//     the BRAM) and pushed through an expectation pipeline that is advanced by
//     `en` just like the DUT pipeline. The checker compares req_way_index and
//     req_hit with the pipeline stage matching their latency.
//   * Lookups are issued back-to-back (one per cycle), so the test also proves
//     the array is fully pipelined and that req_way_index and req_hit refer
//     to the same request.
//
// Interface assumptions (taken from the current RTL)
//   * TAG_INDEX is used by the RTL as the index *width* (address bits of the
//     tag RAMs), so it is set to INDEX_W here.
//   * resp_way_index is compared with the way number (resp_way_index == i), so
//     it is driven with a binary way number, not a one-hot vector.
//   * There are no valid bits, so every entry is written (T1) before any
//     lookup is checked.
// -----------------------------------------------------------------------------
module tb_tag_array;

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  localparam int TAG_WIDTH = 20;  // 20 bits -> one 18-bit bank + one 9-bit bank per way
  localparam int INDEX_W = 4;  // index width -> 16 sets
  localparam int CACHE_WAYS = 4;
  localparam int SETS = 1 << INDEX_W;

  // Cycles from the rising edge that samples a request (req_index_in,
  // req_tag_in) until the corresponding output is valid.
  // Edge 1: tag RAM read + req_tag register, edge 2: compare register.
  localparam int LOOKUP_LAT = 2;  // req_way_index
  localparam int HIT_LAT = 2;  // req_hit, expected to be aligned with req_way_index

  localparam int RANDOM_CYCLES = 4000;
  localparam int MAX_ERR_PRINT = 20;

  localparam int PIPE = (LOOKUP_LAT > HIT_LAT) ? LOOKUP_LAT : HIT_LAT;

  typedef logic [TAG_WIDTH-1:0] tag_t;
  typedef logic [CACHE_WAYS-1:0] mask_t;
  typedef logic [INDEX_W-1:0] index_t;

  typedef struct packed {
    logic   valid;
    index_t set;
    tag_t   tag;
    mask_t  mask;
    logic   hit;
  } exp_t;

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic clk = 1'b0;
  logic we = 1'b0;
  logic en = 1'b0;
  tag_t resp_tag_in = '0;
  index_t resp_index_in = '0;
  logic [CACHE_WAYS-1:0] resp_way_index = '0;
  tag_t req_tag_in = '0;
  index_t req_index_in = '0;
  mask_t req_way_index;
  logic req_hit;

  always #5 clk = ~clk;

  tag_array #(
      .TAG_WIDTH (TAG_WIDTH),
      .TAG_INDEX (INDEX_W),
      .CACHE_WAYS(CACHE_WAYS)
  ) dut (
      .clk           (clk),
      .we            (we),
      .en            (en),
      .resp_tag_in   (resp_tag_in),
      .resp_index_in (resp_index_in),
      .resp_way_index(resp_way_index),
      .req_tag_in    (req_tag_in),
      .req_index_in  (req_index_in),
      .req_way_index (req_way_index),
      .req_hit       (req_hit)
  );

  // ---------------------------------------------------------------------------
  // Reference model
  // ---------------------------------------------------------------------------
  tag_t model_tag[SETS][CACHE_WAYS];

  function automatic mask_t model_lookup(input index_t set, input tag_t tag);
    mask_t m = '0;
    for (int w = 0; w < CACHE_WAYS; w++) m[w] = (model_tag[set][w] == tag);
    return m;
  endfunction

  function automatic tag_t rand_tag();
    logic [63:0] r = {$urandom, $urandom};
    return r[TAG_WIDTH-1:0];
  endfunction

  function automatic bit tag_stored_anywhere(input tag_t tag);
    for (int s = 0; s < SETS; s++)
    for (int w = 0; w < CACHE_WAYS; w++) if (model_tag[s][w] === tag) return 1'b1;
    return 1'b0;
  endfunction

  // A random tag that is not stored in any set/way -> guaranteed miss
  function automatic tag_t fresh_tag();
    tag_t t;
    do t = rand_tag(); while (tag_stored_anywhere(t));
    return t;
  endfunction

  // A random tag not present in the other ways of `set` (a real cache never
  // holds the same tag twice in one set)
  function automatic tag_t fill_tag(input index_t set, input int way);
    tag_t t;
    bit   dup;
    do begin
      t   = rand_tag();
      dup = 1'b0;
      for (int w = 0; w < CACHE_WAYS; w++) if (w != way && model_tag[set][w] === t) dup = 1'b1;
    end while (dup);
    return t;
  endfunction

  // ---------------------------------------------------------------------------
  // Expectation pipeline (advanced by en, like the DUT) and checker
  // ---------------------------------------------------------------------------
  logic chk = 1'b0;  // the request driven this cycle must be checked
  exp_t pipe[PIPE] = '{default: '0};

  int n_checks = 0, n_hits = 0, n_misses = 0, n_errors = 0;
  int way_hits[CACHE_WAYS] = '{default: 0};

  always @(posedge clk) begin
    if (en) begin
      exp_t e;
      e.valid = chk;
      e.set   = req_index_in;
      e.tag   = req_tag_in;
      e.mask  = model_lookup(req_index_in, req_tag_in);
      e.hit   = |e.mask;
      pipe[0] <= e;
      for (int i = 1; i < PIPE; i++) pipe[i] <= pipe[i-1];
    end
  end

  task automatic report_error(input string msg);
    n_errors++;
    if (n_errors <= MAX_ERR_PRINT) $display("[%0t] ERROR: %s", $time, msg);
    else if (n_errors == MAX_ERR_PRINT + 1) $display("[%0t] ... further errors suppressed", $time);
  endtask

  always @(negedge clk) begin
    exp_t el, eh;
    el = pipe[LOOKUP_LAT-1];
    eh = pipe[HIT_LAT-1];
    if (el.valid) begin
      n_checks++;
      if (el.hit) n_hits++;
      else n_misses++;
      for (int w = 0; w < CACHE_WAYS; w++) if (el.mask[w]) way_hits[w]++;
      if (req_way_index !== el.mask)
        report_error($sformatf(
            "set %0d tag 0x%0h: req_way_index = %b, expected %b", el.set, el.tag, req_way_index, el.mask
        ));
    end
    if (eh.valid && req_hit !== eh.hit)
      report_error($sformatf(
          "set %0d tag 0x%0h: req_hit = %b, expected %b", eh.set, eh.tag, req_hit, eh.hit
      ));
  end

  // ---------------------------------------------------------------------------
  // Stimulus helpers - each call is exactly one clock cycle and returns on the
  // falling edge, ready for the next call
  // ---------------------------------------------------------------------------
  task automatic cycle(input bit do_wr, input index_t wset, input int wway, input tag_t wtag,
                       input bit do_rd, input index_t rset, input tag_t rtag);
    we             = do_wr;
    resp_index_in  = wset;
    resp_way_index = wway;
    resp_tag_in    = wtag;
    chk            = do_rd;
    req_index_in   = rset;
    req_tag_in     = rtag;
    @(negedge clk);
    if (do_wr) model_tag[wset][wway] = wtag;  // write is visible from the next cycle on
    we  = 1'b0;
    chk = 1'b0;
  endtask

  task automatic write_tag(input index_t set, input int way, input tag_t tag);
    cycle(1'b1, set, way, tag, 1'b0, '0, '0);
  endtask

  task automatic lookup(input index_t set, input tag_t tag);
    cycle(1'b0, '0, 0, '0, 1'b1, set, tag);
  endtask

  task automatic idle(input int n = 1);
    repeat (n) cycle(1'b0, '0, 0, '0, 1'b0, '0, '0);
  endtask

  // let every in-flight lookup reach the checker
  task automatic drain();
    idle(PIPE + 1);
  endtask

  // ---------------------------------------------------------------------------
  // Tests
  // ---------------------------------------------------------------------------
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_tag_array);

    $display("tb_tag_array: TAG_WIDTH=%0d SETS=%0d CACHE_WAYS=%0d", TAG_WIDTH, SETS, CACHE_WAYS);
    $display("  tag bank split: W36=%0d W18=%0d W9=%0d", dut.W36, dut.W18, dut.W9);

    repeat (2) @(negedge clk);
    en = 1'b1;

    // T1: fill every set/way with a tag that is unique across the whole array
    $display("[T1] fill all %0d entries", SETS * CACHE_WAYS);
    for (int s = 0; s < SETS; s++)
    for (int w = 0; w < CACHE_WAYS; w++) write_tag(s, w, fresh_tag());
    idle();

    // T2: every stored tag hits, and only in its own way (back-to-back lookups)
    $display("[T2] lookup every stored tag -> hit in exactly its way");
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) lookup(s, model_tag[s][w]);
    drain();

    // T3: misses - tags absent from the array, and tags that live in another set
    $display("[T3] misses: absent tags and tags stored in other sets");
    for (int s = 0; s < SETS; s++) begin
      lookup(s, fresh_tag());
      for (int w = 0; w < CACHE_WAYS; w++) lookup(s, model_tag[(s+1)%SETS][w]);
    end
    drain();

    // T4: a tag that differs from a stored one in a single bit must miss.
    // Walking the bit across the whole tag checks every RAM bank slice
    // (36/18/9 split) takes part in the compare.
    $display("[T4] single-bit-flipped tags miss (all %0d bit positions)", TAG_WIDTH);
    for (int s = 0; s < SETS; s += 5)
    for (int w = 0; w < CACHE_WAYS; w++)
    for (int b = 0; b < TAG_WIDTH; b++) lookup(s, model_tag[s][w] ^ (tag_t'(1) << b));
    drain();

    // T5: corner tag values
    $display("[T5] all-zeros / all-ones / alternating tags");
    write_tag(3, 0, '0);
    write_tag(3, 1, '1);
    write_tag(3, 2, {(TAG_WIDTH / 2 + 1) {2'b10}});
    write_tag(3, 3, {(TAG_WIDTH / 2 + 1) {2'b01}});
    for (int w = 0; w < CACHE_WAYS; w++) lookup(3, model_tag[3][w]);
    lookup(4, '0);  // same values in a different set -> miss
    lookup(4, '1);
    drain();

    // T6: refill (replace) a single way - old tag misses, new tag hits in that
    // way, the other ways of the set and the same way of other sets are kept
    $display("[T6] replace one way");
    begin
      automatic tag_t old_tag = model_tag[7][2];
      write_tag(7, 2, fresh_tag());
      lookup(7, old_tag);
      lookup(7, model_tag[7][2]);
      for (int w = 0; w < CACHE_WAYS; w++) lookup(7, model_tag[7][w]);
      lookup(6, model_tag[6][2]);
      lookup(8, model_tag[8][2]);
    end
    drain();

    // T7: write/read timing
    //   - lookup in the cycle right after a write sees the new tag
    //   - lookup in the same cycle as a write to the same entry sees the old
    //     tag (read-first BRAM behaviour, modelled automatically)
    $display("[T7] write -> lookup next cycle, and same-cycle write/lookup");
    for (int w = 0; w < CACHE_WAYS; w++) begin
      automatic tag_t t = fresh_tag();
      write_tag(9, w, t);
      lookup(9, t);
    end
    begin
      automatic tag_t old_tag = model_tag[10][1];
      automatic tag_t new_tag = fresh_tag();
      cycle(1'b1, 10, 1, new_tag, 1'b1, 10, old_tag);  // still a hit on the old tag
      lookup(10, new_tag);
      lookup(10, old_tag);
    end
    drain();

    // T8: en low stalls the lookup pipeline - outputs hold and the in-flight
    // requests complete correctly once en returns
    $display("[T8] en stall in the middle of back-to-back lookups");
    lookup(11, model_tag[11][0]);
    lookup(12, fresh_tag());
    en = 1'b0;
    for (int i = 0; i < 4; i++) begin
      req_index_in = $urandom;  // must be ignored while en is low
      req_tag_in   = rand_tag();
      @(negedge clk);
    end
    en = 1'b1;
    lookup(13, model_tag[13][3]);
    lookup(14, model_tag[14][1]);
    drain();

    // T9: random traffic - fills/replacements, hits, misses, writes and lookups
    // in the same cycle and random en stalls
    $display("[T9] %0d random cycles", RANDOM_CYCLES);
    for (int i = 0; i < RANDOM_CYCLES; i++) begin
      automatic bit     do_wr = ($urandom_range(99) < 30);
      automatic bit     do_rd = ($urandom_range(99) < 85);
      automatic index_t wset = $urandom;
      automatic int     wway = $urandom_range(CACHE_WAYS - 1);
      automatic index_t rset = $urandom;
      automatic tag_t   rtag;
      unique case ($urandom_range(3))
        0, 1: rtag = model_tag[rset][$urandom_range(CACHE_WAYS-1)];  // likely hit
        2: rtag = model_tag[$urandom%SETS][$urandom_range(CACHE_WAYS-1)];  // other set
        3: rtag = rand_tag();  // random
      endcase
      // writes are only issued while en is high so the test does not depend
      // on whether a write with en low should be ignored or not
      en = ($urandom_range(99) >= 5);
      cycle(do_wr && en, wset, wway, fill_tag(wset, wway), do_rd, rset, rtag);
    end
    en = 1'b1;
    drain();

    // -------------------------------------------------------------------------
    $display("------------------------------------------------------------");
    $display("tb_tag_array: %0d lookups checked (%0d hits, %0d misses), %0d errors", n_checks,
             n_hits, n_misses, n_errors);
    for (int w = 0; w < CACHE_WAYS; w++) $display("  way %0d: %0d hits", w, way_hits[w]);
    if (n_errors != 0) $fatal(1, "tb_tag_array FAILED");
    $display("tb_tag_array PASSED");
    $finish;
  end

  initial begin
    #1ms;
    $fatal(1, "tb_tag_array: timeout");
  end

endmodule
