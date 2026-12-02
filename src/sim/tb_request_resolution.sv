`timescale 1ns / 1ps
`include "includes/util.svh"

// -----------------------------------------------------------------------------
// tb_request_resolution - self-checking testbench for request_resolution
//
// Run:    make sim top_module=tb_request_resolution
// Waves:  build/sim/dump.vcd, instance u_wave (every scenario starts with a
//         reset, the signal `scenario` and the log give the time of each one)
//
// Configurations
//   The top module (tb_request_resolution, at the end of this file) runs the
//   same scenarios on several configurations of the cache, one after another:
//     * first the "waveform configuration" (WAVE_* parameters of the top
//       module): logged in detail and the only one written to dump.vcd,
//     * then, with ALL_CONFIGS = 1, every other combination of
//       ASYNC_VA_TRANSLATION {0, 1} x WRITE_STYLE {write-back, write-through}
//       x CACHE_WAYS {1 (direct mapped), 2, 4, 8}
//       x geometry {64-bit words in 64-byte lines, 32-bit words in 32-byte lines}:
//       only errors and one summary line each.
//   The test of one configuration is the module tb_request_resolution_cfg.
//
// The testbench is black-box: it only uses the ports of request_resolution, so
// it keeps working when the internals are refactored.
//
// Expected behaviour (what is checked)
//   * Every accepted request (req_valid high at a rising edge with stall low)
//     gets exactly one response (cache_resp_ready), in the order of acceptance.
//   * Requests take effect in that same order: a response is checked against a
//     reference model that holds the state left by all older requests.
//   * ASYNC_VA_TRANSLATION = 1: the TLB works in parallel with the cache.
//
//         cycle                 |  0  |  1  |   2    |   3   |
//         request on the ports  |  A  |     |        |       |
//         input stage           |     |  A  |        |       |
//         tag_array 2nd stage   |     |     |   A    |       |
//         TLB answer            |     |     | tag(A) |       |   <- earliest
//         response              |     |     |        | ...   |
//
//     The TLB model below accepts a lookup at the same edge as the cache and
//     answers with a one-cycle translated_va_valid (or translated_va_kill) pulse
//     at the earliest in the cycle the request is in the second stage of
//     tag_array. With `tlb_extra` the answer comes later (TLB miss): the cache
//     has to keep the request waiting and stall the requests behind it. The
//     answers come in request order, one per cycle. While there is no answer
//     the translated_* inputs carry random values. A refill does not use the
//     TLB (its address is already physical).
//   * ASYNC_VA_TRANSLATION = 0: the address is used as it is, the translated_*
//     inputs carry random values and must be ignored. The scenarios that need
//     the TLB (late translation, exceptions, uncacheable) are skipped.
//   * Load: hit when the line is in the cache, cache_line_data is the line.
//   * Store: hit when the line is in the cache, the selected bytes are written
//     (visible to the next request) with both write styles. With write-back
//     the line becomes dirty. With write-through it stays clean, because the
//     controller also passes the store to the lower memory: no line is ever
//     dirty and cache_dirty is never raised. A miss changes nothing in the
//     cache (write-back: the MSHR allocates the line, write-through: the store
//     only goes to the lower memory). The response of every store (hit, miss,
//     uncacheable) carries the store data word in the lowest word of
//     cache_line_data.
//   * Refill: writes the line of the MSHR entry given on data_word_in. The
//     line is dirty when `we` is set (it comes back dirty, write-back only).
//     The response reports the line it replaced: cache_dirty with
//     cache_address / cache_line_data of the victim when it has to be written
//     back. When the set is full a valid line must be replaced and
//     cache_address names it. hit is 0 for a refill.
//   * CLEAN / FLUSH / INVAL: hit when the line is present; CLEAN and FLUSH
//     report a dirty line with cache_dirty + its data; FLUSH and INVAL remove
//     the line, CLEAN leaves it clean. With write-through there is never
//     anything to report: CLEAN changes nothing and FLUSH acts like INVAL.
//   * Exception (translated_va_kill): response with exception_kill and the
//     fault code (which can be 0), no hit and no side effect.
//   * Uncacheable: response with uncacheable, no hit and no side effect.
//
// MSHR model: registered read, data_line_in is the line of mshr_index one cycle
// after mshr_index is driven.
//
//   * Refills of the same set that follow each other directly never take the
//     same way while there is another one (the refills still in the pipeline
//     are taken into account when the victim is chosen): none of them replaces
//     the line of another.
//
// Not covered: en low (the whole cache is disabled then).
// -----------------------------------------------------------------------------
module tb_request_resolution_cfg #(
    parameter bit ASYNC_VA_TRANSLATION = 1'b1,
    parameter string WRITE_STYLE = "write-back",
    parameter int CACHE_WAYS = 4,
    parameter int DATA_WIDTH = 64,  // bits per CPU word, one sel bit per byte
    parameter int LINE_SIZE = 64,  // bytes per line
    // log every scenario and every accept / TLB answer / response of the directed scenarios
    parameter bit VERBOSE = 1'b1
) (
    input  logic run,    // start (the clock of this test only runs between run and done)
    output logic done,
    output int   errors
);
  import util_pkg::*;

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  localparam int CACHE_SIZE = 4096;
  localparam int ADDR_WIDTH = 32;
  localparam int CPU_TAG_WIDTH = 6;
  localparam int SELECT_WIDTH = DATA_WIDTH / 8;
  localparam int EXC_W = 2;
  localparam int MSHR_ID_WIDTH = 4;

  localparam int RANDOM_REQUESTS = 3000;  // 0 skips the random scenario
  localparam int MAX_ERR_PRINT = 40;

  localparam int SETS = CACHE_SIZE / LINE_SIZE / CACHE_WAYS;
  localparam int IDXW = $clog2(SETS);
  localparam int OFFW = $clog2(LINE_SIZE);
  localparam int TAGW = ADDR_WIDTH - IDXW - OFFW;
  localparam int LINE_BITS = LINE_SIZE * 8;
  localparam int WORDS = LINE_BITS / DATA_WIDTH;
  localparam int WORD_BYTES = DATA_WIDTH / 8;
  localparam int LANE_BYTES = WORD_BYTES / SELECT_WIDTH;  // bytes covered by one sel bit
  localparam int MSHR_ENTRIES = 1 << MSHR_ID_WIDTH;
  localparam bit WRITE_BACK = (WRITE_STYLE == "write-back");
  // byte selects used by the directed stores
  localparam logic [SELECT_WIDTH-1:0] SEL_LOW_HALF = (1 << (SELECT_WIDTH / 2)) - 1;
  localparam logic [SELECT_WIDTH-1:0] SEL_TOP_QUARTER = ((1 << (SELECT_WIDTH / 4)) - 1) << (SELECT_WIDTH - SELECT_WIDTH / 4);

  typedef logic [TAGW-1:0] tag_t;
  typedef logic [IDXW-1:0] set_t;
  typedef logic [LINE_BITS-1:0] line_t;
  typedef logic [DATA_WIDTH-1:0] word_t;
  typedef logic [SELECT_WIDTH-1:0] sel_t;
  typedef logic [CPU_TAG_WIDTH-1:0] id_t;

  // virtual tag -> physical tag: the TLB flips the top bit, so a virtual tag used
  // where the physical one is needed shows up as an error. No translation: same tag
  localparam tag_t VA_XOR = ASYNC_VA_TRANSLATION ? (tag_t'(1) << (TAGW - 1)) : '0;

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic clk = 1'b0, rst = 1'b1, en = 1'b1;
  logic done_q = 1'b0;
  assign done = done_q;
  always #5 if (run && !done_q) clk = ~clk;

  // name of this configuration, for the log
  string cfg;
  initial
    cfg = $sformatf(
        "ASYNC_VA_TRANSLATION=%0d %s %0d-way %0d-bit words %0d-byte lines",
        ASYNC_VA_TRANSLATION,
        WRITE_STYLE,
        CACHE_WAYS,
        DATA_WIDTH,
        LINE_SIZE
    );

  // translation unit
  tag_t translated_ppn_in = '0;
  logic translated_va_valid = 1'b0;
  logic translated_va_kill = 1'b0;
  logic translated_va_uncacheable = 1'b0;
  logic [EXC_W-1:0] translate_va_fault = '0;

  // request (from the arbiter between CPU and MSHR)
  logic req_valid = 1'b0;
  logic [ADDR_WIDTH-1:0] addr = '0;
  word_t data_word_in = '0;
  line_t data_line_in = '0;
  logic we = 1'b0;
  logic cbo_op_en = 1'b0;
  cbo_op cbo_op_type = REFILL;
  sel_t sel = '0;
  id_t tga = '0;
  wire stall;
  wire [MSHR_ID_WIDTH-1:0] mshr_index;
  wire mshr_refill;

  // response
  wire cache_resp_ready, cache_hit, cache_we, cache_dirty, uncacheable, exception_kill;
  wire [EXC_W-1:0] exception_fault;
  wire sel_t cache_word_sel;
  wire [ADDR_WIDTH-1:0] cache_address;
  wire id_t cache_cpu_tag;
  wire line_t cache_line_data;
  wire cache_cbo_valid;
  cbo_op cache_cbo_op;

  request_resolution #(
      .DATA_WIDTH(DATA_WIDTH),
      .CACHE_SIZE(CACHE_SIZE),
      .LINE_SIZE(LINE_SIZE),
      .ADDR_WIDTH(ADDR_WIDTH),
      .CPU_TAG_WIDTH(CPU_TAG_WIDTH),
      .SELECT_WIDTH(SELECT_WIDTH),
      .CACHE_WAYS(CACHE_WAYS),
      .EXCEPTION_WIDTH(EXC_W),
      .WRITE_STYLE(WRITE_STYLE),
      .ASYNC_VA_TRANSLATION(ASYNC_VA_TRANSLATION),
      .MSHR_ID_WIDTH(MSHR_ID_WIDTH)
  ) dut (
      .clk(clk),
      .rst(rst),
      .en(en),
      .translated_ppn_in(translated_ppn_in),
      .translated_va_valid(translated_va_valid),
      .translated_va_kill(translated_va_kill),
      .translated_va_uncacheable(translated_va_uncacheable),
      .translate_va_fault(translate_va_fault),
      .req_valid(req_valid),
      .addr(addr),
      .data_word_in(data_word_in),
      .data_line_in(data_line_in),
      .we(we),
      .cbo_op_en(cbo_op_en),
      .cbo_op_type(cbo_op_type),
      .sel(sel),
      .tga(tga),
      .stall(stall),
      .mshr_index(mshr_index),
      .mshr_refill(mshr_refill),
      .cache_resp_ready(cache_resp_ready),
      .cache_hit(cache_hit),
      .cache_we(cache_we),
      .cache_dirty(cache_dirty),
      .uncacheable(uncacheable),
      .exception_kill(exception_kill),
      .exception_fault(exception_fault),
      .cache_word_sel(cache_word_sel),
      .cache_address(cache_address),
      .cache_cpu_tag(cache_cpu_tag),
      .cache_line_data(cache_line_data),
      .cache_cbo_valid(cache_cbo_valid),
      .cache_cbo_op(cache_cbo_op)
  );

  // ---------------------------------------------------------------------------
  // Requests
  // ---------------------------------------------------------------------------
  typedef enum int {
    K_LOAD,
    K_STORE,
    K_REFILL,
    K_CBO
  } kind_t;

  typedef struct {
    kind_t kind;
    cbo_op cbo;  // K_CBO: CLEAN / INVAL / FLUSH
    tag_t ptag;  // physical tag of the line
    set_t set;
    int word;  // word of the line addressed by a load / store
    word_t data;  // store data
    sel_t sel;
    id_t id;  // sent on tga, comes back on cache_cpu_tag
    // translation of this request (ASYNC_VA_TRANSLATION = 1 only)
    int tlb_extra;  // cycles the TLB answers later than the ideal cycle
    bit fault;  // the translation raises an exception ...
    logic [EXC_W-1:0] fault_code;  // ... with this code
    bit uncacheable;
    // refill
    bit merged;  // the MSHR merged a store into the line: it is dirty
    line_t line;
  } req_t;

  function automatic string kind_s(input req_t r);
    case (r.kind)
      K_LOAD: return "LOAD  ";
      K_STORE: return "STORE ";
      K_REFILL: return r.merged ? "REFILL(merged store)" : "REFILL";
      default: return (r.cbo == CLEAN) ? "CLEAN " : (r.cbo == INVAL) ? "INVAL " : "FLUSH ";
    endcase
  endfunction

  function automatic string req_s(input req_t r);
    string s;
    s = $sformatf("#%0d %s tag=%0h set=%0d", r.id, kind_s(r), r.ptag, r.set);
    if (r.kind == K_LOAD || r.kind == K_STORE) s = {s, $sformatf(" word=%0d", r.word)};
    if (r.kind == K_STORE) s = {s, $sformatf(" data=%0h sel=%b", r.data, r.sel)};
    if (r.fault) s = {s, $sformatf(" [exception code %0d]", r.fault_code)};
    if (r.uncacheable) s = {s, " [uncacheable]"};
    if (r.tlb_extra != 0) s = {s, $sformatf(" [TLB %0d cycle(s) late]", r.tlb_extra)};
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // Bookkeeping, visible in the waveform
  // ---------------------------------------------------------------------------
  int scenario = 0;  // number of the running scenario
  string scenario_name = "";
  int cycle = 0;
  int n_errors = 0;
  bit err_pulse = 1'b0;  // toggles on every error
  id_t tlb_ans_id = '0;  // request the current TLB answer belongs to (0: no answer)
  bit quiet = 1'b0;  // no event log (random scenario)

  int n_accepted = 0, n_responses = 0, n_hits = 0, n_misses = 0, n_refills = 0;
  int n_evict_dirty = 0, n_evict_clean = 0, n_exceptions = 0, n_uncacheable = 0, n_tlb_late = 0;
  int n_stall_cycles = 0;

  function automatic void err(input string msg);
    n_errors++;
    err_pulse = ~err_pulse;
    if (n_errors <= MAX_ERR_PRINT)
      $display("[%0d ns] (%s) S%0d ERROR: %s", $time, cfg, scenario, msg);
    else if (n_errors == MAX_ERR_PRINT + 1) $display("... more errors are not printed");
  endfunction

  function automatic void chk(input bit cond, input req_t r, input string msg);
    if (!cond) err({msg, "   (request ", req_s(r), ")"});
  endfunction

  function automatic void info(input string msg);
    if (VERBOSE && !quiet) $display("[%0d ns]   %s", $time, msg);
  endfunction

  // ---------------------------------------------------------------------------
  // Reference model: the lines in the cache, by {set, physical tag}
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic  dirty;
    line_t data;
  } mline_t;
  mline_t model[int];

  function automatic int key(input set_t set, input tag_t ptag);
    return int'({set, ptag});
  endfunction

  function automatic int lines_in_set(input set_t set);
    int n = 0;
    foreach (model[k]) if ((k >> TAGW) == int'(set)) n++;
    return n;
  endfunction

  // ---------------------------------------------------------------------------
  // MSHR model: registered read of the refill line
  // ---------------------------------------------------------------------------
  line_t mshr_mem[MSHR_ENTRIES];
  always_ff @(posedge clk) if (en) data_line_in <= mshr_mem[mshr_index];

  // ---------------------------------------------------------------------------
  // Acceptance monitor + TLB model (both work at the rising edge, like the DUT)
  // ---------------------------------------------------------------------------
  req_t cur;  // request on the ports
  req_t inflight[$];  // accepted, waiting for the response
  typedef struct {
    req_t r;
    int   due;  // first edge the answer can be driven
  } tlb_t;
  tlb_t tlbq[$];
  bit took = 1'b0;  // the last rising edge accepted what was on the ports

  always @(posedge clk) begin
    cycle <= cycle + 1;
    took  <= en && !stall;
    if (rst) begin
      tlbq.delete();
      translated_va_valid <= 1'b0;
      translated_va_kill <= 1'b0;
      tlb_ans_id <= '0;
    end else if (en) begin
      // TLB answer: one-cycle pulse, in request order. No answer: random values
      translated_va_valid <= 1'b0;
      translated_va_kill <= 1'b0;
      translated_ppn_in <= tag_t'($urandom);
      translated_va_uncacheable <= 1'($urandom);
      translate_va_fault <= EXC_W'($urandom);
      tlb_ans_id <= '0;
      if (tlbq.size() > 0 && cycle >= tlbq[0].due) begin
        tlb_t t;
        t = tlbq.pop_front();
        translated_va_valid <= !t.r.fault;
        translated_va_kill <= t.r.fault;
        translated_ppn_in <= t.r.ptag;
        translated_va_uncacheable <= t.r.uncacheable;
        translate_va_fault <= t.r.fault_code;
        tlb_ans_id <= t.r.id;
        info($sformatf("TLB     #%0d %s", t.r.id, t.r.fault ? $sformatf(
             "kill, exception code %0d", t.r.fault_code) : $sformatf(
             "valid, ppn=%0h%s", t.r.ptag, t.r.uncacheable ? ", uncacheable" : "")));
      end
      // a request on the ports is accepted when the cache does not stall
      if (req_valid && !stall) begin
        n_accepted++;
        inflight.push_back(cur);
        info({"accept  ", req_s(cur)});
        if (ASYNC_VA_TRANSLATION && cur.kind != K_REFILL) begin
          tlb_t t;
          t.r   = cur;
          t.due = cycle + 1 + cur.tlb_extra;
          tlbq.push_back(t);
        end
      end
      if (stall) n_stall_cycles++;
    end
  end

  // ---------------------------------------------------------------------------
  // Response checker (falling edge)
  // ---------------------------------------------------------------------------
  function automatic void check_response(input req_t r);
    logic [ADDR_WIDTH-1:0] exp_addr;
    int k;
    bit present, is_refill, is_cbo;
    tag_t resp_tag;
    set_t resp_set;

    exp_addr = {r.ptag, r.set, OFFW'(r.word * WORD_BYTES)};
    k = key(r.set, r.ptag);
    present = model.exists(k) != 0;
    is_refill = (r.kind == K_REFILL);
    is_cbo = (r.kind == K_CBO);
    resp_tag = cache_address[ADDR_WIDTH-1-:TAGW];
    resp_set = cache_address[OFFW+:IDXW];
    n_responses++;

    info($sformatf(
         "resp    #%0d hit=%b we=%b dirty=%b unc=%b kill=%b fault=%0d cbo=%b addr(tag=%0h set=%0d off=%0d)",
         cache_cpu_tag,
         cache_hit,
         cache_we,
         cache_dirty,
         uncacheable,
         exception_kill,
         exception_fault,
         cache_cbo_valid,
         resp_tag,
         resp_set,
         cache_address[OFFW-1:0]
         ));

    // which request this is
    chk(cache_cpu_tag == r.id, r, $sformatf(
        "responses out of order or lost: cache_cpu_tag is #%0d", cache_cpu_tag));
    chk(cache_cbo_valid == (is_refill || is_cbo), r, "cache_cbo_valid");
    if (is_refill) chk(cache_cbo_op == REFILL, r, "cache_cbo_op");
    if (is_cbo) chk(cache_cbo_op == r.cbo, r, "cache_cbo_op");
    // write-through keeps every line clean: there is never a line to write back
    if (!WRITE_BACK) chk(!cache_dirty, r, "cache_dirty must stay 0 with write-through");

    // exception: reported, nothing else happens
    chk(exception_kill == r.fault, r, $sformatf("exception_kill: expected %b", r.fault));
    chk(exception_fault == (r.fault ? r.fault_code : '0), r, $sformatf(
        "exception_fault: expected %0d, got %0d", r.fault ? r.fault_code : 0, exception_fault));
    if (r.fault) begin
      n_exceptions++;
      chk(!cache_hit, r, "a request with an exception must not hit");
      chk(!cache_dirty, r, "a request with an exception must not raise cache_dirty");
      chk(!uncacheable, r, "a request with an exception must not be uncacheable");
      return;
    end

    // uncacheable: passed on, nothing else happens
    chk(uncacheable == r.uncacheable, r, $sformatf("uncacheable: expected %b", r.uncacheable));
    if (r.uncacheable) begin
      n_uncacheable++;
      chk(!cache_hit, r, "an uncacheable request must not hit");
      chk(!cache_dirty, r, "an uncacheable request must not raise cache_dirty");
      chk(cache_address == exp_addr, r, $sformatf(
          "cache_address: expected %h, got %h", exp_addr, cache_address));
      chk(cache_we == (r.kind == K_STORE), r, "cache_we");
      chk(cache_word_sel == r.sel, r, "cache_word_sel");
      if (r.kind == K_STORE)
        chk(cache_line_data[DATA_WIDTH-1:0] == r.data, r, $sformatf(
            "store data word in cache_line_data[%0d:0]: got %h", DATA_WIDTH - 1, cache_line_data[DATA_WIDTH-1:0]));
      return;
    end

    case (r.kind)
      K_LOAD, K_STORE: begin
        chk(cache_hit == present, r, present ?
            "expected a HIT, the line is in the cache" : "expected a MISS, the line is not in the cache");
        chk(!cache_dirty, r, "a load / store must not raise cache_dirty");
        chk(cache_we == (r.kind == K_STORE), r, "cache_we");
        chk(cache_address == exp_addr, r, $sformatf(
            "cache_address: expected %h, got %h", exp_addr, cache_address));
        chk(cache_word_sel == r.sel, r, "cache_word_sel");
        if (r.kind == K_STORE)
          chk(cache_line_data[DATA_WIDTH-1:0] == r.data, r, $sformatf(
              "store data word in cache_line_data[%0d:0]: got %h", DATA_WIDTH - 1, cache_line_data[DATA_WIDTH-1:0]));
        if (present) n_hits++;
        else n_misses++;
        if (present && r.kind == K_LOAD)
          chk(cache_line_data == model[k].data, r, $sformatf(
              "cache_line_data: word %0d expected %h, got %h",
              r.word,
              model[k].data[r.word*DATA_WIDTH+:DATA_WIDTH],
              cache_line_data[r.word*DATA_WIDTH+:DATA_WIDTH]
              ));
        if (present && r.kind == K_STORE) begin
          mline_t m;
          m = model[k];
          for (int b = 0; b < WORD_BYTES; b++)
            if (r.sel[b/LANE_BYTES])
              m.data[(r.word*WORD_BYTES+b)*8+:8] = r.data[b*8+:8];
          // write-through: the store also goes to the lower memory, the line stays clean
          if (WRITE_BACK) m.dirty = 1'b1;
          model[k] = m;
        end
      end

      K_CBO: begin
        chk(cache_hit == present, r, present ?
            "expected a HIT, the line is in the cache" : "expected a MISS, the line is not in the cache");
        if (!present) begin
          chk(!cache_dirty, r, "cache_dirty for a line that is not in the cache");
        end else begin
          bit exp_dirty;
          exp_dirty = (r.cbo != INVAL) && model[k].dirty;
          chk(cache_dirty == exp_dirty, r, $sformatf("cache_dirty: expected %b", exp_dirty));
          if (exp_dirty) begin
            chk(resp_tag == r.ptag && resp_set == r.set, r, "cache_address of the line to write back");
            chk(cache_line_data == model[k].data, r, "cache_line_data of the line to write back");
          end
          if (r.cbo == CLEAN) begin
            mline_t m;
            m = model[k];
            m.dirty = 1'b0;
            model[k] = m;
          end else model.delete(k);
        end
      end

      default: begin  // K_REFILL
        int vk, n;
        mline_t m;
        n_refills++;
        chk(!cache_hit, r, "a refill must not report a hit");
        chk(resp_set == r.set, r, "cache_address of a refill must be in the refilled set");
        vk = key(r.set, resp_tag);
        n  = lines_in_set(r.set);
        if (cache_dirty) begin
          if (!model.exists(vk)) begin
            err($sformatf("refill reports the dirty victim tag=%0h, which is not in the cache   (request %s)",
                          resp_tag, req_s(r)));
          end else begin
            chk(model[vk].dirty, r, $sformatf("victim tag=%0h is clean but cache_dirty is set", resp_tag));
            chk(cache_line_data == model[vk].data, r, $sformatf(
                "cache_line_data of the dirty victim tag=%0h", resp_tag));
            if (n < CACHE_WAYS)
              info($sformatf("note: victim tag=%0h replaced although the set has a free way", resp_tag));
            model.delete(vk);
            n_evict_dirty++;
          end
        end else if (n >= CACHE_WAYS) begin
          // the set is full, a valid line had to go and cache_address names it
          if (!model.exists(vk)) begin
            err($sformatf("set is full but the victim tag=%0h is not one of its lines   (request %s)",
                          resp_tag, req_s(r)));
          end else begin
            chk(!model[vk].dirty, r, $sformatf(
                "DIRTY LINE LOST: victim tag=%0h is dirty but cache_dirty is 0", resp_tag));
            model.delete(vk);
            n_evict_clean++;
          end
        end
        if (model.exists(k)) err({"testbench: refill of a line that is already in the cache ", req_s(r)});
        m.dirty  = r.merged;
        m.data   = r.line;
        model[k] = m;
      end
    endcase
  endfunction

  always @(negedge clk) begin
    if (!rst) begin
      if (cache_resp_ready) begin
        if (inflight.size() == 0) begin
          err($sformatf("response #%0d without a request", cache_cpu_tag));
        end else begin
          req_t r;
          r = inflight.pop_front();
          check_response(r);
        end
      end else begin
        if (exception_kill) err("exception_kill without cache_resp_ready");
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Stimulus helpers (ports change at the falling edge)
  // ---------------------------------------------------------------------------
  int next_id = 1;
  int serial = 0;  // refills sent, gives every refill line its own content

  task automatic drive_idle();
    req_valid = 1'b0;
    addr = '0;
    data_word_in = '0;
    we = 1'b0;
    cbo_op_en = 1'b0;
    cbo_op_type = REFILL;
    sel = '0;
    tga = '0;
  endtask

  task automatic idle(input int n = 1);
    drive_idle();
    repeat (n) @(negedge clk);
  endtask

  // one idle cycle (req_valid low) whose other request fields describe a refill of `set`
  task automatic idle_like_refill(input int set);
    drive_idle();
    addr = {tag_t'('h7F), set_t'(set), OFFW'(0)};
    cbo_op_en = 1'b1;
    cbo_op_type = REFILL;
    @(negedge clk);
    drive_idle();
  endtask

  // put a request on the ports and keep it there until the cache accepts it
  task automatic send(input req_t rq);
    req_t r;
    int   waited;
    r = rq;
    waited = 0;
    r.id = id_t'(next_id);
    next_id = (next_id == (1 << CPU_TAG_WIDTH) - 1) ? 1 : next_id + 1;
    if (!ASYNC_VA_TRANSLATION) begin  // no translation: none of this exists
      r.tlb_extra = 0;
      r.fault = 1'b0;
      r.uncacheable = 1'b0;
    end
    if (r.tlb_extra != 0) n_tlb_late++;
    cur = r;
    req_valid = 1'b1;
    tga = r.id;
    sel = r.sel;
    if (r.kind == K_REFILL) begin
      mshr_mem[serial%MSHR_ENTRIES] = r.line;
      addr = {r.ptag, r.set, OFFW'(0)};  // physical address, from the MSHR
      data_word_in = word_t'(serial % MSHR_ENTRIES);  // MSHR entry that holds the line
      we = r.merged;
      cbo_op_en = 1'b1;
      cbo_op_type = REFILL;
      serial++;
    end else begin
      addr = {r.ptag ^ VA_XOR, r.set, OFFW'(r.word * WORD_BYTES)};  // virtual address
      data_word_in = r.data;
      we = (r.kind == K_STORE);
      cbo_op_en = (r.kind == K_CBO);
      cbo_op_type = (r.kind == K_CBO) ? r.cbo : REFILL;
    end
    do begin
      @(negedge clk);
      waited++;
    end while (!took && waited < 200);
    if (!took) err({"stall never released, request not accepted: ", req_s(r)});
    drive_idle();
  endtask

  function automatic req_t blank();
    req_t r;
    r.kind = K_LOAD;
    r.cbo = CLEAN;
    r.ptag = '0;
    r.set = '0;
    r.word = 0;
    r.data = '0;
    r.sel = '1;
    r.id = '0;
    r.tlb_extra = 0;
    r.fault = 1'b0;
    r.fault_code = '0;
    r.uncacheable = 1'b0;
    r.merged = 1'b0;
    r.line = '0;
    return r;
  endfunction

  task automatic load(input int ptag, input int set, input int word = 0, input int tlb_extra = 0,
                      input bit fault = 0, input int code = 0, input bit unc = 0);
    req_t r;
    r = blank();
    r.kind = K_LOAD;
    r.ptag = tag_t'(ptag);
    r.set = set_t'(set);
    r.word = word;
    r.tlb_extra = tlb_extra;
    r.fault = fault;
    r.fault_code = EXC_W'(code);
    r.uncacheable = unc;
    send(r);
  endtask

  task automatic store(input int ptag, input int set, input int word, input word_t data,
                       input sel_t be = '1, input int tlb_extra = 0, input bit fault = 0,
                       input int code = 0, input bit unc = 0);
    req_t r;
    r = blank();
    r.kind = K_STORE;
    r.ptag = tag_t'(ptag);
    r.set = set_t'(set);
    r.word = word;
    r.data = data;
    r.sel = be;
    r.tlb_extra = tlb_extra;
    r.fault = fault;
    r.fault_code = EXC_W'(code);
    r.uncacheable = unc;
    send(r);
  endtask

  // the refill line: every word holds {tag, set, refill number, word index}
  task automatic refill(input int ptag, input int set, input bit merged = 0);
    req_t r;
    r = blank();
    r.kind = K_REFILL;
    r.ptag = tag_t'(ptag);
    r.set = set_t'(set);
    r.merged = merged;
    for (int w = 0; w < WORDS; w++)
      r.line[w*DATA_WIDTH+:DATA_WIDTH] = word_t'({32'(ptag), 8'(set), 16'(serial), 4'hF, 4'(w)});
    send(r);
  endtask

  task automatic cbo(input cbo_op op, input int ptag, input int set, input int tlb_extra = 0);
    req_t r;
    r = blank();
    r.kind = K_CBO;
    r.cbo = op;
    r.ptag = tag_t'(ptag);
    r.set = set_t'(set);
    r.tlb_extra = tlb_extra;
    send(r);
  endtask

  // refill followed by idle cycles, so the next refill of the set sees its metadata
  task automatic fill(input int ptag, input int set, input bit merged = 0);
    refill(ptag, set, merged);
    idle(3);
  endtask

  // the line must be in the cache according to the responses seen so far
  task automatic expect_present(input int ptag, input int set);
    if (!model.exists(key(set_t'(set), tag_t'(ptag))))
      err($sformatf("the line tag=%0h set=%0d was replaced by a refill that followed directly", ptag,
                    set_t'(set)));
  endtask

  // wait until every accepted request was answered
  task automatic drain();
    int guard = 0;
    drive_idle();
    while (inflight.size() > 0 && guard < 60) begin
      @(negedge clk);
      guard++;
    end
    if (inflight.size() > 0) begin
      err($sformatf("%0d accepted request(s) never got a response, the oldest is %s",
                    inflight.size(), req_s(inflight[0])));
      inflight.delete();
    end
  endtask

  // every scenario starts from reset: an empty cache and an empty model
  task automatic start(input string name);
    drain();
    idle(2);
    rst = 1'b1;
    model.delete();
    inflight.delete();
    next_id = 1;
    scenario++;
    repeat (2) @(negedge clk);
    rst = 1'b0;
    scenario_name = name;
    if (VERBOSE) $display("\n[%0d ns] S%0d: %s", $time, scenario, name);
    @(negedge clk);
  endtask

  // ---------------------------------------------------------------------------
  // Scenarios
  // ---------------------------------------------------------------------------
  assign errors = n_errors;

  initial begin
    wait (run);
    if (VERBOSE)
      $display("\n=== %s: %0d sets x %0d ways, tag %0d bits ===", cfg, SETS, CACHE_WAYS, TAGW);
    drive_idle();
    cur = blank();
    for (int i = 0; i < MSHR_ENTRIES; i++) mshr_mem[i] = '0;

    // -------------------------------------------------------------------------
    start("one load that hits (TLB answers in the ideal cycle)");
    fill('h1, 3);
    load('h1, 3);

    // -------------------------------------------------------------------------
    start("one load that misses");
    fill('h1, 3);
    load('h9, 3);

    // -------------------------------------------------------------------------
    start("loads back to back: hit, miss, hit in another set, hit");
    fill('h1, 3);
    fill('h2, 3);
    fill('h4, 5);
    load('h1, 3);
    load('h9, 3);
    load('h4, 5, 7);
    load('h2, 3, 2);

    // -------------------------------------------------------------------------
    start("store hit, the loads right behind it see the new data");
    fill('h1, 3);
    store('h1, 3, 2, 64'h1111_2222_3333_4444);
    load('h1, 3, 2);
    store('h1, 3, 5, 64'hAAAA_BBBB_CCCC_DDDD, SEL_LOW_HALF);  // lower half of the word only
    store('h1, 3, 2, 64'h5555_6666_7777_8888, SEL_TOP_QUARTER);  // upper quarter of the word only
    load('h1, 3, 5);

    // -------------------------------------------------------------------------
    start("store miss and load miss: nothing is allocated");
    fill('h1, 3);
    store('h9, 3, 0, 64'hDEAD);
    load('h9, 3);
    load('h1, 3);

    // -------------------------------------------------------------------------
    if (ASYNC_VA_TRANSLATION) begin
      start("late TLB: the request waits, the requests behind it keep their order");
      fill('h1, 3);
      fill('h2, 3);
      load('h1, 3, 0, 1);  // 1 cycle late, nothing behind it
      idle(4);
      load('h1, 3, 0, 3);  // 3 cycles late ...
      load('h2, 3);  // ... with a hit,
      load('h9, 3);  // a miss
      store('h2, 3, 1, 64'hF00D, '1, 2);  // and a late store behind it
      load('h2, 3, 1);

      // -----------------------------------------------------------------------
      start("exceptions: answered with exception_kill + code (0 is a valid code), no side effect");
      fill('h1, 3);
      load('h1, 3, 0, 0, 1, 2);  // the killed translation points at the stored line
      store('h1, 3, 0, 64'hBAD, '1, 0, 1, 0);  // exception code 0
      load('h1, 3);  // line unchanged, still clean
      load('h1, 3, 0, 2, 1, 3);  // late TLB that ends in an exception ...
      load('h1, 3);  // ... with a normal load behind it
      cbo(CLEAN, 'h1, 3);  // the killed store did not make the line dirty

      // -----------------------------------------------------------------------
      start("uncacheable requests are passed on, no hit and no write");
      fill('h1, 3);
      load('h30, 3, 1, 0, 0, 0, 1);
      store('h30, 3, 1, 64'hCAFE, '1, 0, 0, 0, 1);
      store('h1, 3, 0, 64'hBAD, '1, 0, 0, 0, 1);  // even when the line is in the cache
      load('h1, 3);
    end else begin
      if (VERBOSE)
        $display("\n(late TLB, exception and uncacheable scenarios skipped: no translation in this mode)");
    end

    // -------------------------------------------------------------------------
    start("refill between lookups: older requests miss, younger ones hit");
    fill('h1, 3);
    load('h5, 3);  // miss
    refill('h5, 3);
    load('h5, 3);  // right behind its refill: hit
    store('h5, 3, 4, 64'h1234);
    load('h5, 3, 4);
    load('h6, 3, 0, 2);  // late TLB ...
    refill('h6, 3);  // ... with a refill waiting behind it
    load('h6, 3);

    // -------------------------------------------------------------------------
    start("a refill that carries a merged store is dirty");
    if (WRITE_BACK) begin
      fill('h1, 3, 1);
      cbo(CLEAN, 'h1, 3);  // reports the dirty line
      cbo(CLEAN, 'h1, 3);  // clean now
      fill('h2, 3);
      cbo(CLEAN, 'h2, 3);  // a plain refill is clean
    end else if (VERBOSE) $display("  (skipped: no merged stores with write-through)");

    // -------------------------------------------------------------------------
    start("evictions: a full set replaces lines, dirty ones are reported with their data");
    for (int t = 1; t <= 4; t++) fill(t, 6);
    store('h2, 6, 3, 64'h2222_0000_0000_2222);  // tag 2 becomes dirty (write-back)
    load('h1, 6);
    idle(3);
    for (int t = 5; t <= 14; t++) begin
      fill(t, 6, WRITE_BACK && (t == 7));  // tag 7 arrives dirty
      if (t == 9) store('h9, 6, 0, 64'h9999);
    end
    for (int t = 1; t <= 14; t++) load(t, 6);  // what is left must match the model

    // -------------------------------------------------------------------------
    start("CLEAN / FLUSH / INVAL");
    fill('h1, 3);
    fill('h2, 3);
    fill('h3, 3);
    store('h2, 3, 0, 64'h2);
    store('h3, 3, 0, 64'h3);
    cbo(CLEAN, 'h2, 3);  // write-back: dirty, written back; stays in the cache
    cbo(CLEAN, 'h2, 3);
    load('h2, 3);
    cbo(FLUSH, 'h3, 3);  // write-back: dirty, written back; removed with both styles
    load('h3, 3);
    cbo(INVAL, 'h1, 3);  // removed
    load('h1, 3);
    cbo(INVAL, 'h9, 3);  // not in the cache: nothing happens
    cbo(FLUSH, 'h9, 3);
    load('h2, 3);

    // -------------------------------------------------------------------------
    start("a line refilled again while its old tag is still in an invalidated way");
    fill('h10, 4);
    fill('h11, 4);
    cbo(INVAL, 'h11, 4);
    cbo(INVAL, 'h10, 4);
    idle(3);
    fill('h11, 4);  // goes to another way than before
    load('h11, 4);  // must hit
    store('h11, 4, 0, 64'h11);
    load('h11, 4);

    // -------------------------------------------------------------------------
    start("refills of one set back to back never replace each other");
    // an empty set: one refill per cycle until it is full, every line must still be there
    // (the first one is dirty with write-back: replacing it would show as a write-back)
    for (int t = 1; t <= CACHE_WAYS; t++) refill('h20 + t, 9, WRITE_BACK && (t == 1));
    for (int t = 1; t <= CACHE_WAYS; t++) load('h20 + t, 9);
    // the set is full now: the refills that are in the pipeline together (at most three)
    // must each replace an old line, never the line of one of the others
    begin
      automatic int n_new = (CACHE_WAYS < 3) ? CACHE_WAYS : 3;
      for (int t = 1; t <= n_new; t++) refill('h40 + t, 9);
      drain();
      for (int t = 1; t <= n_new; t++) expect_present('h40 + t, 9);
      for (int t = 1; t <= n_new; t++) load('h40 + t, 9);
      for (int t = 1; t <= CACHE_WAYS; t++) load('h20 + t, 9);  // must match the model
    end

    // -------------------------------------------------------------------------
    start("a refill of another set right ahead does not take a way out of this set");
    // sets 10 / 11 / 12 get one free way each, then a refill of an empty set goes 1, 2 and 3
    // cycles ahead of the refill that must use that free way: no valid line may be replaced
    for (int d = 0; d < 3; d++) begin
      for (int t = 1; t <= CACHE_WAYS; t++) fill('h60 + t, 10 + d);
      cbo(INVAL, 'h61, 10 + d);
      idle(3);
      refill('h70, 13 + d);  // another set
      idle(d);
      refill('h71, 10 + d);
      drain();
      load('h71, 10 + d);
      for (int t = 2; t <= CACHE_WAYS; t++) load('h60 + t, 10 + d);  // all still there
      load('h70, 13 + d);
    end
    // the same with an idle cycle right ahead whose request fields look like a refill of this
    // set, but req_valid is low: it is not a request and takes nothing
    for (int t = 1; t <= CACHE_WAYS; t++) fill('h60 + t, 0);
    cbo(INVAL, 'h61, 0);
    idle(3);
    idle_like_refill(0);
    refill('h71, 0);
    drain();
    load('h71, 0);
    for (int t = 2; t <= CACHE_WAYS; t++) load('h60 + t, 0);

    // -------------------------------------------------------------------------
    if (RANDOM_REQUESTS > 0) begin
      start($sformatf("%0d random requests on two sets", RANDOM_REQUESTS));
      quiet = 1'b1;
      for (int i = 0; i < RANDOM_REQUESTS; i++) begin
        int roll, set, ptag, word, extra;
        bit fault, unc;
        roll = $urandom_range(0, 99);
        set = $urandom_range(0, 1) ? 2 : 7;
        ptag = $urandom_range(1, 10);
        word = $urandom_range(0, WORDS - 1);
        extra = ($urandom_range(0, 9) < 7) ? 0 : $urandom_range(1, 3);
        fault = $urandom_range(0, 24) == 0;
        unc = !fault && $urandom_range(0, 24) == 0;
        if (unc) ptag = $urandom_range(20, 21);  // uncacheable pages are never refilled
        if (roll < 14) begin
          // one refill at a time, of a line that is not in the cache (as the MSHR does)
          drain();
          if (!model.exists(key(set_t'(set), tag_t'(ptag))))
            refill(ptag, set, WRITE_BACK && $urandom_range(0, 3) == 0);
        end else if (roll < 55) begin
          load(ptag, set, word, extra, fault, $urandom_range(0, 3), unc);
        end else if (roll < 85) begin
          store(ptag, set, word, {$urandom, $urandom}, sel_t'($urandom_range(1, (1 << SELECT_WIDTH) - 1)), extra, fault,
                $urandom_range(0, 3), unc);
        end else if (roll < 93) begin
          cbo(($urandom_range(0, 2) == 0) ? CLEAN : ($urandom_range(0, 1) ? INVAL : FLUSH), ptag, set, extra);
        end else begin
          idle($urandom_range(1, 3));
        end
      end
      drain();
      // the cache must still agree with the model
      for (int s = 0; s < 2; s++) for (int t = 1; t <= 10; t++) load(t, s ? 2 : 7);
      quiet = 1'b0;
    end

    drain();
    idle(3);

    // -------------------------------------------------------------------------
    if (VERBOSE) begin
      $display("\n------------------------------------------------------------");
      $display("  %0d requests accepted, %0d responses", n_accepted, n_responses);
      $display("  %0d hits, %0d misses, %0d refills (%0d dirty + %0d clean lines replaced)", n_hits,
               n_misses, n_refills, n_evict_dirty, n_evict_clean);
      $display("  %0d exceptions, %0d uncacheable, %0d late TLB answers, %0d stall cycles",
               n_exceptions, n_uncacheable, n_tlb_late, n_stall_cycles);
    end
    $display("%-78s %2d scenarios, %5d requests, %5d hits, %4d refills, %4d exceptions, %5d stall cycles: %0d errors",
             cfg, scenario, n_accepted, n_hits, n_refills, n_exceptions, n_stall_cycles, n_errors);
    done_q = 1'b1;
  end

endmodule


// -----------------------------------------------------------------------------
// Top: runs tb_request_resolution_cfg on every configuration, one after another
// -----------------------------------------------------------------------------
module tb_request_resolution;

  // The configuration that is logged in detail and written to the waveform
  // (instance u_wave). It runs first, so its scenarios start at time 0
  localparam bit WAVE_ASYNC_VA_TRANSLATION = 1'b1;
  localparam string WAVE_WRITE_STYLE = "write-back";
  localparam int WAVE_CACHE_WAYS = 4;
  localparam int WAVE_DATA_WIDTH = 64;
  localparam int WAVE_LINE_SIZE = 64;

  // 1: afterwards run every other combination of
  //    ASYNC_VA_TRANSLATION {0, 1} x WRITE_STYLE {write-back, write-through}
  //    x CACHE_WAYS {1, 2, 4, 8} x geometry {64-bit words / 64-byte lines, 32-bit / 32-byte}
  // 0: only the waveform configuration
  localparam bit ALL_CONFIGS = 1'b1;

  localparam int N_WAYS = 4;  // CACHE_WAYS = 1, 2, 4, 8
  localparam int N_GEOM = 2;  // 64-bit words in 64-byte lines, 32-bit words in 32-byte lines
  localparam int N_CFG = 2 * 2 * N_WAYS * N_GEOM;

  logic wave_run = 1'b0;
  wire  wave_done;
  int   wave_errors;

  tb_request_resolution_cfg #(
      .ASYNC_VA_TRANSLATION(WAVE_ASYNC_VA_TRANSLATION),
      .WRITE_STYLE(WAVE_WRITE_STYLE),
      .CACHE_WAYS(WAVE_CACHE_WAYS),
      .DATA_WIDTH(WAVE_DATA_WIDTH),
      .LINE_SIZE(WAVE_LINE_SIZE),
      .VERBOSE(1'b1)
  ) u_wave (
      .run(wave_run),
      .done(wave_done),
      .errors(wave_errors)
  );

  logic [N_CFG-1:0] cfg_run = '0;
  wire [N_CFG-1:0] cfg_done;
  int cfg_errors[N_CFG];

  // Only u_wave goes into the waveform. Verilator ignores the scope of $dumpvars and
  // $dumpoff, for it the instances below this comment are excluded from tracing instead
  /* verilator tracing_off */
  generate
    for (genvar a = 0; a < 2; a++) begin : g_async
      for (genvar s = 0; s < 2; s++) begin : g_style
        for (genvar w = 0; w < N_WAYS; w++) begin : g_ways
          for (genvar g = 0; g < N_GEOM; g++) begin : g_geom
            localparam int I = ((a * 2 + s) * N_WAYS + w) * N_GEOM + g;
            localparam string STYLE = (s == 0) ? "write-back" : "write-through";
            localparam int WAYS = 1 << w;
            localparam int DW = (g == 0) ? 64 : 32;
            localparam int LS = (g == 0) ? 64 : 32;
            localparam bit IS_WAVE = (a == int'(WAVE_ASYNC_VA_TRANSLATION)) &&
                (STYLE == WAVE_WRITE_STYLE) && (WAYS == WAVE_CACHE_WAYS) &&
                (DW == WAVE_DATA_WIDTH) && (LS == WAVE_LINE_SIZE);
            if (ALL_CONFIGS && !IS_WAVE) begin : g_on
              tb_request_resolution_cfg #(
                  .ASYNC_VA_TRANSLATION(a == 1),
                  .WRITE_STYLE(STYLE),
                  .CACHE_WAYS(WAYS),
                  .DATA_WIDTH(DW),
                  .LINE_SIZE(LS),
                  .VERBOSE(1'b0)
              ) u (
                  .run(cfg_run[I]),
                  .done(cfg_done[I]),
                  .errors(cfg_errors[I])
              );
            end else begin : g_off
              assign cfg_done[I]   = 1'b1;
              assign cfg_errors[I] = 0;
            end
          end
        end
      end
    end
  endgenerate

  int total_errors = 0;
  int n_run = 0;

  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, u_wave);  // (see the tracing_off comment above for Verilator)

    wave_run = 1'b1;
    wait (wave_done);
    total_errors += wave_errors;
    n_run++;
    $dumpoff;  // the other configurations are not written to the waveform

    if (ALL_CONFIGS) $display("\n=== other configurations (errors and a summary line only) ===");
    for (int i = 0; i < N_CFG; i++) begin
      if (!cfg_done[i]) begin
        cfg_run[i] = 1'b1;
        wait (cfg_done[i]);
        total_errors += cfg_errors[i];
        n_run++;
      end
    end

    $display("\n------------------------------------------------------------");
    $display("tb_request_resolution: %0d configuration(s), %0d errors", n_run, total_errors);
    if (total_errors != 0) $fatal(1, "tb_request_resolution FAILED");
    $display("tb_request_resolution PASSED");
    $finish;
  end

  initial begin
    #200ms;
    $fatal(1, "tb_request_resolution: timeout");
  end

endmodule
