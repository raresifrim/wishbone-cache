`timescale 1ns / 1ps

// -----------------------------------------------------------------------------
// tb_tag_array - self-checking testbench for tag_array (PIPT and VIPT)
//
// Run:  make sim top_module=tb_tag_array
//
// DUT definition under test
//   * One request per cycle, marked by req_tag_valid. It is either
//       - a CPU lookup (we = 0): the tags of set req_index_in are read and
//         compared with the lookup tag -> req_way_index (one bit per matching
//         way, all 0 = no tag matches; the parent combines it with its valid
//         bits to decide the hit), or
//       - a refill (we = 1): req_tag_in is written into way req_way_in of set
//         req_index_in, and the tag it replaces (the victim tag) is returned on
//         req_tag_out. The tag RAMs are read-first, so the old tag is read in
//         the same cycle the new one is written. A refill also returns
//         req_way_index = one-hot(req_way_in), which the data stage uses to
//         write the refill line. The lookup tag is ignored.
//   * Lookup tag timing (lookup_tag_in / lookup_tag_valid), selected by the
//     ASYNC_VA_TRANSLATION parameter:
//       - 0 ("PIPT" below): presented together with the request. A lookup
//         whose lookup tag is not valid is dropped (req_tag_ready stays low).
//       - 1 ("VIPT" below): presented by the translation unit when the request
//         is in the second stage (the cycle after the request), or later.
//         While it is not valid the lookup waits in the second stage and
//         lookup_wait is high: the array keeps the set it has read, takes no
//         new request (a refill presented behind it is not written) and
//         outputs a bubble (req_tag_ready low). The parent keeps presenting
//         the next request until lookup_wait drops. Every VIPT lookup
//         completes, there is no drop. lookup_wait is always 0 for PIPT.
//   * All outputs of a request (req_way_index, req_tag_out, req_tag_ready)
//     appear together, LAT cycles after the request is sampled. req_tag_out is
//     don't-care for a lookup, req_way_index is don't-care for a dropped
//     lookup.
//   * `en` stalls the whole array: RAM writes, RAM reads and both stages.
//     Requests presented while en is low are ignored, a waiting lookup keeps
//     waiting.
//   * `rst` is a system reset (synchronous, priority over en): both pipeline
//     stages are cleared, the in-flight requests are dropped (no
//     req_tag_ready) and all outputs are 0 until the next enabled edge. No
//     requests are presented while rst is high (the parent is in reset too).
//     The tag RAMs are not cleared; the valid bits that make their contents
//     meaningful live in the parent and are reset there.
//
// Methodology
//   * Two DUTs, one per ASYNC_VA_TRANSLATION value, are driven by the same
//     request stream. The PIPT DUT gets the lookup tag with the request, the
//     VIPT DUT gets it in its second stage, `vdelay` cycles late (0 = the
//     ideal cycle). While the VIPT DUT waits the stream is held: the same
//     request stays on the inputs and the PIPT DUT is frozen with its en, so
//     both DUTs take every request at the same edge and share one model.
//     In half of the wait cycles the VIPT DUT gets a random request instead of
//     the held one, to show that it does not take anything while it waits.
//   * All stimulus is driven on the falling edge, the DUTs sample on the
//     rising edge and the outputs are checked on the next falling edge, so
//     there are no TB/DUT races.
//   * A reference model (model_tag[set][way]) mirrors the tag RAMs. It is
//     updated at the rising edge that samples a refill, so every later request
//     sees the new tag and the refill itself sees the old one (read-first).
//     The expected result of each request is computed at its sampling edge and
//     pushed through one expectation pipeline per DUT, advanced like the DUT's:
//     the PIPT one by its en, the VIPT one by en with a bubble while it waits.
//   * Requests are issued back-to-back (one per cycle), so the test also
//     proves the array is fully pipelined and that all outputs refer to the
//     same request.
//   * Unused inputs carry random garbage: req_tag_in on a lookup, the lookup
//     tag on a refill, the VIPT lookup tag while it is not valid or while the
//     second stage holds no lookup, and the request fields while en is low.
//   * req_tag_ready and lookup_wait are checked on every cycle.
//   * The RAMs start uninitialised, so the victim tag of the very first refill
//     of each entry is not checked.
//   * Outputs are checked from the first reset on; a reset clears the
//     expectation pipeline like it clears the DUT pipeline.
// -----------------------------------------------------------------------------
module tb_tag_array;

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  localparam int TAG_WIDTH = 20;  // 20 bits -> one 18-bit bank + one 9-bit bank per way
  localparam int INDEX_W = 4;  // index width -> 16 sets
  localparam int CACHE_WAYS = 4;
  localparam int SETS = 1 << INDEX_W;

  // Cycles from the rising edge that samples a request until its outputs are
  // valid. Edge 1: tag RAM read (+ write on a refill), edge 2: output register.
  localparam int LAT = 2;

  localparam int RANDOM_CYCLES = 4000;
  localparam int MAX_ERR_PRINT = 20;

  localparam int WAY_W = (CACHE_WAYS > 1) ? $clog2(CACHE_WAYS) : 1;

  typedef logic [TAG_WIDTH-1:0] tag_t;
  typedef logic [CACHE_WAYS-1:0] mask_t;
  typedef logic [INDEX_W-1:0] index_t;
  typedef logic [WAY_W-1:0] way_t;

  typedef struct packed {
    logic   valid;      // req_tag_valid was set
    logic   refill;
    logic   ok;         // lookup: its lookup tag is valid with the request (PIPT: 0 = dropped)
    index_t set;
    tag_t   tag;        // refill: new tag, lookup: lookup tag
    way_t   way;        // refill only
    mask_t  mask;
    logic   hit;
    tag_t   old_tag;    // refill only: expected victim tag
    logic   old_known;  // refill only: the victim entry was written before
    logic   zero;       // all outputs must be 0 (right after a reset)
  } exp_t;

  // ---------------------------------------------------------------------------
  // Stimulus signals (stage 0 = the request)
  // ---------------------------------------------------------------------------
  logic clk = 1'b0;
  logic rst = 1'b1;
  logic en = 1'b0;
  logic we = 1'b0;
  logic req_tag_valid = 1'b0;
  tag_t req_tag_in = '0;
  index_t req_index_in = '0;
  way_t req_way_in = '0;
  tag_t lookup_tag = '0;  // lookup tag of the request in stage 0
  logic lookup_tag_ok = 1'b0;  // PIPT: the lookup tag is valid (0 = dropped)
  int req_vdelay = 0;  // VIPT: cycles the lookup tag of this request arrives late

  always #5 clk = ~clk;

  // random values for the inputs that must be ignored
  tag_t tlb_garbage = '0;
  tag_t garbage_tag = '0;
  logic garbage_ok = 1'b0;
  logic g_sel = 1'b0, g_valid = 1'b0, g_we = 1'b0;
  index_t g_set = '0;
  way_t g_way = '0;
  tag_t g_tag = '0;
  always @(negedge clk) begin
    garbage_tag = rand_tag();
    garbage_ok  = $urandom_range(1);
    tlb_garbage = rand_tag();
    g_sel       = $urandom_range(1);
    g_valid     = $urandom_range(1);
    g_we        = $urandom_range(1);
    g_set       = index_t'($urandom);
    g_way       = way_t'($urandom);
    g_tag       = rand_tag();
  end

  // VIPT: the request now in the second stage (stage 1) and how long its lookup
  // tag is still missing. While it is missing the tag input is garbage and its
  // valid is low. When stage 1 holds no lookup (empty or a refill) the lookup
  // tag and its valid are random garbage.
  tag_t s1_lookup_tag = '0;
  logic s1_is_lookup = 1'b0;
  int   s1_delay = 0;
  // the VIPT array is expected to wait in this cycle
  wire  v_wait_exp = s1_is_lookup && (s1_delay > 0);
  // the request on the inputs is taken by both DUTs at the next rising edge
  wire  adv = en && !v_wait_exp;
  // the last rising edge did not take the request because the VIPT array waited
  logic held = 1'b0;
  always @(posedge clk) begin
    held <= !rst && en && v_wait_exp;
    if (rst) begin
      s1_lookup_tag <= '0;
      s1_is_lookup  <= 1'b0;
      s1_delay      <= 0;
    end else if (en) begin
      if (v_wait_exp) begin
        s1_delay <= s1_delay - 1;
      end else begin
        s1_lookup_tag <= lookup_tag;
        s1_is_lookup  <= req_tag_valid && !we;
        s1_delay      <= req_vdelay;
      end
    end
  end
  wire tag_t vipt_lookup_tag = !s1_is_lookup ? garbage_tag : (s1_delay > 0) ? tlb_garbage : s1_lookup_tag;
  wire vipt_lookup_tag_valid = !s1_is_lookup ? garbage_ok : (s1_delay == 0);

  // request inputs of the VIPT DUT: the common request, or a random one in some
  // of the cycles it waits (it must not take either)
  wire v_garbage = v_wait_exp && g_sel;
  wire v_req_tag_valid = v_garbage ? g_valid : req_tag_valid;
  wire v_we = v_garbage ? (g_valid && g_we) : we;
  wire index_t v_req_index_in = v_garbage ? g_set : req_index_in;
  wire way_t v_req_way_in = v_garbage ? g_way : req_way_in;
  wire tag_t v_req_tag_in = v_garbage ? g_tag : req_tag_in;

  // ---------------------------------------------------------------------------
  // DUTs
  // ---------------------------------------------------------------------------
  mask_t p_way_index, v_way_index;
  logic p_ready, v_ready;
  tag_t p_tag_out, v_tag_out;
  logic p_lookup_wait, v_lookup_wait;

  tag_array #(
      .TAG_WIDTH (TAG_WIDTH),
      .TAG_INDEX (INDEX_W),
      .CACHE_WAYS(CACHE_WAYS),
      .ASYNC_VA_TRANSLATION(1'b0)  // lookup tag with the request ("PIPT" timing)
  ) dut_pipt (
      .clk             (clk),
      .rst             (rst),
      .we              (we),
      .en              (adv),  // frozen while the VIPT DUT waits, see the methodology
      .req_tag_valid   (req_tag_valid),
      .req_tag_in      (req_tag_in),
      .lookup_tag_in   (lookup_tag),
      .lookup_tag_valid(lookup_tag_ok),
      .req_index_in    (req_index_in),
      .req_way_in      (req_way_in),
      .req_way_index   (p_way_index),
      .req_tag_ready   (p_ready),
      .req_tag_out     (p_tag_out),
      .lookup_wait     (p_lookup_wait)
  );

  tag_array #(
      .TAG_WIDTH (TAG_WIDTH),
      .TAG_INDEX (INDEX_W),
      .CACHE_WAYS(CACHE_WAYS),
      .ASYNC_VA_TRANSLATION(1'b1)  // lookup tag in the second stage, or later ("VIPT" timing)
  ) dut_vipt (
      .clk             (clk),
      .rst             (rst),
      .we              (v_we),
      .en              (en),
      .req_tag_valid   (v_req_tag_valid),
      .req_tag_in      (v_req_tag_in),
      .lookup_tag_in   (vipt_lookup_tag),
      .lookup_tag_valid(vipt_lookup_tag_valid),
      .req_index_in    (v_req_index_in),
      .req_way_in      (v_req_way_in),
      .req_way_index   (v_way_index),
      .req_tag_ready   (v_ready),
      .req_tag_out     (v_tag_out),
      .lookup_wait     (v_lookup_wait)
  );

  // ---------------------------------------------------------------------------
  // Reference model
  // ---------------------------------------------------------------------------
  tag_t model_tag[SETS][CACHE_WAYS];
  bit   model_known[SETS][CACHE_WAYS] = '{default: '0};

  function automatic mask_t model_lookup(input index_t set, input tag_t tag);
    mask_t m = '0;
    for (int w = 0; w < CACHE_WAYS; w++) m[w] = model_known[set][w] && (model_tag[set][w] == tag);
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
  // Expectation pipelines (advanced like the DUTs) + model update
  // ---------------------------------------------------------------------------
  exp_t pipe[LAT] = '{default: '0};  // PIPT: moves when the request stream moves (its en)
  exp_t v_s1 = '0, v_out = '0;  // VIPT: second stage and outputs
  int rst_edges = 0;  // rising edges with rst high, the outputs are unknown before the first one

  int n_lookups = 0, n_hits = 0, n_misses = 0, n_dropped = 0, n_refills = 0, n_errors = 0;
  int n_resets = 0, n_flushed = 0, n_late = 0, n_wait_cycles = 0;
  int way_hits[CACHE_WAYS] = '{default: 0};

  always @(posedge clk) begin
    if (rst) begin
      // flush: the requests in stage 0 and stage 1 never complete, the
      // outputs read 0 until the next enabled edge
      automatic exp_t z = '0;
      rst_edges <= rst_edges + 1;
      n_resets++;
      for (int i = 0; i < LAT - 1; i++) n_flushed += int'(pipe[i].valid);
      z.zero = 1'b1;
      for (int i = 0; i < LAT - 1; i++) pipe[i] <= '0;
      pipe[LAT-1] <= z;
      v_s1 <= '0;
      v_out <= z;
    end else begin
      automatic exp_t e = '0;
      if (adv) begin
        // both DUTs take the request
        e.valid  = req_tag_valid;
        e.refill = req_tag_valid && we;
        e.ok     = lookup_tag_ok;
        e.set    = req_index_in;
        e.way    = req_way_in;
        if (req_tag_valid && !we) begin
          e.tag  = lookup_tag;
          e.mask = model_lookup(req_index_in, lookup_tag);
          e.hit  = |e.mask;
          n_lookups++;
          if (e.hit) n_hits++;
          else n_misses++;
          for (int w = 0; w < CACHE_WAYS; w++) if (e.mask[w]) way_hits[w]++;
          if (!lookup_tag_ok) n_dropped++;
          if (req_vdelay > 0) n_late++;
        end
        if (req_tag_valid && we) begin
          e.tag       = req_tag_in;
          // the refill "hits" in the way it replaces
          e.mask      = mask_t'(1) << req_way_in;
          e.hit       = 1'b1;
          // read-first: the refill returns the tag it overwrites
          e.old_tag   = model_tag[req_index_in][req_way_in];
          e.old_known = model_known[req_index_in][req_way_in];
          if (e.old_known) n_refills++;
          model_tag[req_index_in][req_way_in]   = req_tag_in;
          model_known[req_index_in][req_way_in] = 1'b1;
        end
        pipe[0] <= e;
        for (int i = 1; i < LAT; i++) pipe[i] <= pipe[i-1];
      end
      if (en) begin
        if (v_wait_exp) begin
          // the lookup stays in the second stage, a bubble goes to the outputs
          v_out <= '0;
          n_wait_cycles++;
        end else begin
          v_out <= v_s1;
          v_s1  <= e;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Checker
  // ---------------------------------------------------------------------------
  task automatic report_error(input string msg);
    n_errors++;
    if (n_errors <= MAX_ERR_PRINT) $display("[%0t] ERROR: %s", $time, msg);
    else if (n_errors == MAX_ERR_PRINT + 1) $display("[%0t] ... further errors suppressed", $time);
  endtask

  function automatic string req_str(input exp_t e);
    return $sformatf("%s set %0d %stag 0x%0h", e.refill ? "refill" : "lookup", e.set,
                     e.refill ? $sformatf("way %0d ", e.way) : "", e.tag);
  endfunction

  // exp_ready: a refill always completes; a lookup completes when its lookup tag is valid,
  // which is not guaranteed for PIPT only (VIPT waits for it)
  task automatic check_dut(input string name, input exp_t e, input logic exp_ready,
                           input mask_t way_index, input logic ready, input tag_t tag_out);
    if (e.zero) begin
      if (way_index !== '0 || ready !== 1'b0 || tag_out !== '0)
        report_error($sformatf(
            "%s after reset: way_index = %b ready = %b tag_out = 0x%0h, expected all 0",
            name, way_index, ready, tag_out
        ));
      return;
    end
    if (ready !== exp_ready)
      report_error($sformatf("%s %s: req_tag_ready = %b, expected %b", name,
                             e.valid ? req_str(e) : "(no request)", ready, exp_ready));
    if (!exp_ready) return;
    if (way_index !== e.mask)
      report_error($sformatf("%s %s: req_way_index = %b, expected %b", name, req_str(e),
                             way_index, e.mask));
    if (e.refill && e.old_known && tag_out !== e.old_tag)
      report_error($sformatf("%s %s: req_tag_out = 0x%0h, expected victim 0x%0h", name,
                             req_str(e), tag_out, e.old_tag));
  endtask

  always @(negedge clk) begin
    exp_t p, v;
    p = pipe[LAT-1];
    v = v_out;
    if (rst_edges > 0) begin
      check_dut("PIPT", p, p.valid && (p.refill || p.ok), p_way_index, p_ready, p_tag_out);
      check_dut("VIPT", v, v.valid, v_way_index, v_ready, v_tag_out);
      if (p_lookup_wait !== 1'b0) report_error("PIPT: lookup_wait must always be 0");
      if (v_lookup_wait !== v_wait_exp)
        report_error($sformatf("VIPT: lookup_wait = %b, expected %b", v_lookup_wait, v_wait_exp));
    end
  end

  // ---------------------------------------------------------------------------
  // Stimulus helpers - every call returns on the falling edge, ready for the
  // next call
  // ---------------------------------------------------------------------------
  task automatic drive(input bit valid, input bit is_refill, input index_t set, input int way,
                       input tag_t wtag, input tag_t ltag, input bit ltag_ok, input int vdelay);
    req_tag_valid = valid;
    we            = valid && is_refill;
    req_index_in  = set;
    req_way_in    = way_t'(way);
    req_tag_in    = wtag;
    lookup_tag    = ltag;
    lookup_tag_ok = ltag_ok;
    req_vdelay    = vdelay;
  endtask

  // Present one request. It normally takes one cycle; while the VIPT array waits
  // for a late lookup tag the request is held (like the parent does) until it is
  // taken. With en low the request is ignored and the call still takes one cycle.
  task automatic cycle(input bit valid, input bit is_refill, input index_t set, input int way,
                       input tag_t wtag, input tag_t ltag, input bit ltag_ok, input int vdelay = 0);
    drive(valid, is_refill, set, way, wtag, ltag, ltag_ok, vdelay);
    do @(negedge clk); while (held);
    req_tag_valid = 1'b0;
    we            = 1'b0;
    lookup_tag_ok = 1'b0;
    req_vdelay    = 0;
  endtask

  // the lookup tag is ignored on a refill: garbage, valid or not
  task automatic refill(input index_t set, input int way, input tag_t tag);
    cycle(1'b1, 1'b1, set, way, tag, rand_tag(), $urandom_range(1), $urandom_range(3));
  endtask

  // req_tag_in is ignored on a lookup: garbage.
  // vdelay: the VIPT lookup tag arrives that many cycles late (the lookup waits)
  task automatic lookup(input index_t set, input tag_t tag, input int vdelay = 0);
    cycle(1'b1, 1'b0, set, 0, rand_tag(), tag, 1'b1, vdelay);
  endtask

  // PIPT: a lookup whose lookup tag is not valid is dropped.
  // VIPT has no drop, the lookup completes like any other
  task automatic lookup_fault(input index_t set, input tag_t tag, input int vdelay = 0);
    cycle(1'b1, 1'b0, set, 0, rand_tag(), tag, 1'b0, vdelay);
  endtask

  task automatic idle(input int n = 1);
    repeat (n) cycle(1'b0, 1'b0, '0, 0, rand_tag(), rand_tag(), $urandom_range(1));
  endtask

  // system reset for n cycles: no requests (the parent is in reset too),
  // garbage on the other inputs, en at the given level (rst has priority)
  task automatic reset(input int n = 1, input bit en_level = 1'b1);
    rst = 1'b1;
    en  = en_level;
    repeat (n) begin
      drive(1'b0, $urandom_range(1), $urandom, $urandom_range(CACHE_WAYS - 1), rand_tag(),
            rand_tag(), $urandom_range(1), 0);
      @(negedge clk);
    end
    rst = 1'b0;
    en  = 1'b1;
  endtask

  // let every in-flight request reach the checker
  task automatic drain();
    idle(LAT + 1);
  endtask

  // ---------------------------------------------------------------------------
  // Tests
  // ---------------------------------------------------------------------------
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_tag_array);

    $display("tb_tag_array: TAG_WIDTH=%0d SETS=%0d CACHE_WAYS=%0d, PIPT + VIPT", TAG_WIDTH, SETS,
             CACHE_WAYS);
    $display("  tag bank split: W36=%0d W18=%0d W9=%0d", dut_pipt.W36, dut_pipt.W18, dut_pipt.W9);

    // power-on reset with en low (rst has priority over en)
    repeat (3) @(negedge clk);
    rst = 1'b0;
    en  = 1'b1;

    // T1: fill every set/way with a tag that is unique across the whole array
    // (first write of each entry, the victim tag is unknown and not checked)
    $display("[T1] fill all %0d entries", SETS * CACHE_WAYS);
    for (int s = 0; s < SETS; s++)
    for (int w = 0; w < CACHE_WAYS; w++) refill(s, w, fresh_tag());
    drain();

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

    // T5: victim tag of every entry - refill the whole array a second time,
    // back-to-back, each refill must return the tag written by T1
    $display("[T5] victim tag of every entry (second fill of the whole array)");
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) refill(s, w, fresh_tag());
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) lookup(s, model_tag[s][w]);
    drain();

    // T6: corner tag values, both on the compare path and on the victim path
    $display("[T6] all-zeros / all-ones / alternating tags (lookup and victim)");
    refill(3, 0, '0);
    refill(3, 1, '1);
    refill(3, 2, tag_t'({(TAG_WIDTH / 2 + 1) {2'b10}}));
    refill(3, 3, tag_t'({(TAG_WIDTH / 2 + 1) {2'b01}}));
    for (int w = 0; w < CACHE_WAYS; w++) lookup(3, model_tag[3][w]);
    lookup(4, '0);  // same values in a different set -> miss
    lookup(4, '1);
    for (int w = 0; w < CACHE_WAYS; w++) refill(3, w, fresh_tag());  // victims = corner values
    drain();

    // T7: replace a single way - the refill returns the victim, the old tag
    // misses, the new tag hits in that way, the other ways of the set and the
    // same way of other sets are kept
    $display("[T7] replace one way");
    begin
      automatic tag_t old_tag = model_tag[7][2];
      refill(7, 2, fresh_tag());
      lookup(7, old_tag);
      for (int w = 0; w < CACHE_WAYS; w++) lookup(7, model_tag[7][w]);
      lookup(6, model_tag[6][2]);
      lookup(8, model_tag[8][2]);
    end
    drain();

    // T8: request ordering around a refill (one request per cycle, in order).
    // For VIPT this also covers a refill entering stage 0 in the same cycle
    // the lookup in stage 1 gets its translated tag.
    $display("[T8] ordering: lookups right before / after a refill, back-to-back refills");
    //   a) a lookup right after a refill sees the new tag, a lookup right
    //      before it still sees the old one
    for (int w = 0; w < CACHE_WAYS; w++) begin
      automatic tag_t old_tag = model_tag[9][w];
      automatic tag_t new_tag = fresh_tag();
      lookup(9, old_tag);  // older than the refill -> hit
      refill(9, w, new_tag);
      lookup(9, new_tag);  // younger -> hit
      lookup(9, old_tag);  // younger -> miss
    end
    //   b) back-to-back refills of the same entry: the second one returns the
    //      tag written by the first one
    begin
      automatic tag_t a = fresh_tag();
      automatic tag_t b = fresh_tag();
      refill(10, 1, a);
      refill(10, 1, b);
      lookup(10, a);
      lookup(10, b);
    end
    //   c) back-to-back refills of all ways of one set, then of the same way in
    //      neighbouring sets, then lookups of everything touched
    for (int w = 0; w < CACHE_WAYS; w++) refill(11, w, fresh_tag());
    refill(12, 0, fresh_tag());
    refill(13, 0, fresh_tag());
    for (int s = 11; s <= 13; s++) for (int w = 0; w < CACHE_WAYS; w++) lookup(s, model_tag[s][w]);
    //   d) lookups and refills of the same set interleaved every cycle
    for (int i = 0; i < 8; i++) begin
      automatic int w = i % CACHE_WAYS;
      refill(14, w, fill_tag(14, w));
      lookup(14, model_tag[14][(w+1)%CACHE_WAYS]);
    end
    drain();

    // T9: en low stalls the whole array - outputs (incl. req_tag_ready) hold,
    // the in-flight requests (lookup and refill) complete correctly once en
    // returns, and requests issued while en is low are ignored
    $display("[T9] en stall with a lookup and a refill in flight");
    begin
      automatic tag_t blocked = fresh_tag();
      automatic tag_t kept = model_tag[13][3];
      lookup(12, model_tag[12][0]);
      refill(15, 1, fresh_tag());
      en = 1'b0;
      for (int i = 0; i < 3; i++) lookup($urandom, rand_tag());
      refill(13, 3, blocked);  // blocked refill
      idle(2);
      en = 1'b1;
      lookup(13, kept);  // still the old tag
      lookup(13, blocked);  // miss
      lookup(15, model_tag[15][1]);
    end
    drain();

    // T10: lookup tag timing
    $display("[T10] lookup tag: PIPT drops, late VIPT tags (the lookup waits), refills ignore it");
    //   a) PIPT: a lookup without a valid lookup tag is dropped (no
    //      req_tag_ready), the requests around it are unaffected.
    //      VIPT: the same lookups complete
    lookup(5, model_tag[5][0]);
    lookup_fault(5, model_tag[5][1]);
    lookup(5, model_tag[5][2]);
    lookup_fault(6, fresh_tag());
    lookup_fault(6, model_tag[6][3]);
    lookup(6, model_tag[6][3]);
    drain();
    //   b) late VIPT lookup tag: the lookup waits in the second stage and
    //      completes when the tag arrives, hits and misses, with a refill of
    //      the entry it reads and lookups of the same set held right behind it
    for (int d = 1; d <= 3; d++) begin
      automatic tag_t hit_tag = model_tag[2][d];
      automatic tag_t new_tag = fresh_tag();
      lookup(2, hit_tag, d);  // waits d cycles, then hits: the refill behind it is not written yet
      refill(2, d, new_tag);  // younger refill of the same entry, held while the lookup waits
      lookup(2, hit_tag, 1);  // -> miss now
      lookup(2, new_tag);  // -> hit
      lookup(2, fresh_tag(), d);
      lookup_fault(2, new_tag, d);  // PIPT: dropped, VIPT: late hit
    end
    drain();
    //   c) late lookups back to back, each one waits on its own
    for (int w = 0; w < CACHE_WAYS; w++) lookup(1, model_tag[1][w], w % 3 + 1);
    for (int w = 0; w < CACHE_WAYS; w++) lookup(1, model_tag[1][w], (w % 2) * 2);
    lookup(1, fresh_tag(), 2);
    drain();
    //   d) en goes low while a lookup waits: the wait goes on afterwards, the
    //      requests presented meanwhile are ignored
    begin
      automatic tag_t blocked = fresh_tag();
      automatic tag_t kept = model_tag[3][1];
      lookup(3, model_tag[3][0], 3);
      en = 1'b0;
      refill(3, 1, blocked);  // ignored
      lookup(3, kept);  // ignored
      en = 1'b1;
      lookup(3, kept);  // held until the first lookup is done -> hit
      lookup(3, blocked);  // miss
    end
    drain();

    // T11: system reset in the middle of traffic
    $display("[T11] reset: in-flight requests dropped, outputs cleared, array usable afterwards");
    //   a) a lookup, a refill and a lookup back-to-back, reset right behind
    //      them: the two youngest never complete, the outputs read 0
    begin
      automatic tag_t new_tag = fresh_tag();
      automatic tag_t old_tag = model_tag[4][1];
      lookup(4, model_tag[4][0]);
      refill(4, 1, new_tag);  // already written when the reset comes: the write stays
      lookup(4, new_tag);
      reset(1);
      lookup(4, new_tag);  // -> hit
      lookup(4, old_tag);  // -> miss
      drain();
    end
    //   b) reset while en is low, and a longer reset
    lookup(5, model_tag[5][2]);
    lookup(5, model_tag[5][3]);
    en = 1'b0;
    idle();
    reset(1, 1'b0);
    lookup(5, model_tag[5][2]);
    reset(3, 1'b0);
    drain();
    //   c) reset while a VIPT lookup waits in the second stage for its lookup
    //      tag: it is dropped and lookup_wait falls
    lookup(6, model_tag[6][0], 3);
    reset(1);
    lookup(6, model_tag[6][0]);
    drain();
    lookup(6, model_tag[6][1], 3);
    // a refill is held behind the waiting lookup when the reset comes: never written
    drive(1'b1, 1'b1, 6, 2, fresh_tag(), rand_tag(), 1'b0, 0);
    @(negedge clk);
    reset(2, 1'b0);
    lookup(6, model_tag[6][2]);  // still the old tag -> hit
    drain();
    //   d) the tag RAMs are not cleared by the reset, lookups still see the
    //      old contents
    for (int s = 0; s < SETS; s++) for (int w = 0; w < CACHE_WAYS; w++) lookup(s, model_tag[s][w]);
    drain();

    // T12: random traffic - refills, hits, misses, PIPT drops, late VIPT lookup
    // tags, idle cycles, resets and en stalls
    $display("[T12] %0d random cycles", RANDOM_CYCLES);
    for (int i = 0; i < RANDOM_CYCLES; i++) begin
      automatic int     kind = $urandom_range(99);
      automatic index_t set = $urandom;
      automatic int     way = $urandom_range(CACHE_WAYS - 1);
      automatic tag_t   tag;
      unique case ($urandom_range(3))
        0, 1: tag = model_tag[set][way];  // likely hit
        2: tag = model_tag[$urandom%SETS][way];  // other set
        3: tag = rand_tag();  // random
      endcase
      en = ($urandom_range(99) >= 5);
      if (kind < 30) refill(set, way, fill_tag(set, way));
      else if (kind < 65) lookup(set, tag);
      else if (kind < 85) lookup(set, tag, $urandom_range(1, 3));
      else if (kind < 90) lookup_fault(set, tag, $urandom_range(0, 2));
      else if (kind < 97) idle();
      else if (kind < 98) reset($urandom_range(1, 2), $urandom_range(1));
      else begin
        // several late lookups in a row
        en = 1'b1;
        repeat ($urandom_range(2, 4)) lookup(set, model_tag[set][$urandom_range(CACHE_WAYS-1)], $urandom_range(1, 3));
      end
    end
    en = 1'b1;
    drain();

    // -------------------------------------------------------------------------
    $display("------------------------------------------------------------");
    $display("tb_tag_array: %0d lookups (%0d hits, %0d misses), %0d dropped by PIPT, %0d victim tags",
             n_lookups, n_hits, n_misses, n_dropped, n_refills);
    $display("tb_tag_array: %0d late VIPT lookup tags, %0d wait cycles", n_late, n_wait_cycles);
    for (int w = 0; w < CACHE_WAYS; w++) $display("  way %0d: %0d hits", w, way_hits[w]);
    $display("tb_tag_array: %0d resets, %0d in-flight requests flushed", n_resets, n_flushed);
    $display("tb_tag_array: %0d errors (PIPT + VIPT)", n_errors);
    if (n_errors != 0) $fatal(1, "tb_tag_array FAILED");
    $display("tb_tag_array PASSED");
    $finish;
  end

  initial begin
    #1ms;
    $fatal(1, "tb_tag_array: timeout");
  end

endmodule
