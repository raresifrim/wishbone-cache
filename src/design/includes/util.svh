//include guard: this file is included by several modules, the package must be defined only once
`ifndef UTIL_SVH
`define UTIL_SVH

package util_pkg;

  parameter int BRAM72 = 72;
  parameter int BRAM36 = 36;
  parameter int BRAM18 = 18;
  parameter int BRAM9 = 9;

  parameter int BRAM72_DEPTH = 512;
  parameter int BRAM36_DEPTH = 1024;
  parameter int BRAM18_DEPTH = 2048;
  parameter int BRAM9_DEPTH = 4096;

  //cache line block operations
  //similar to the ones in RISC-V Zicbom + the refill op
  typedef enum bit [1:0] {
    REFILL,
    CLEAN,
    INVAL,
    FLUSH
  } cbo_op;

  //metadata of one cache line. Every field is always declared: a field the
  //configuration does not use is held at 0 and trimmed away by synthesis
  typedef struct packed {
    logic mru;    //bit pseudo-lru (most recently used), set associative only
    logic dirty;
    logic valid;
  } meta_t;

  //Metadata helpers that depend on the number of ways. A package cannot take
  //parameters, so they live in a parameterized class with static functions:
  //    typedef meta_util#(CACHE_WAYS)::set_t meta_set_t;
  //    victim = meta_util#(CACHE_WAYS)::pick_victim(set, skip);
  //The class is never instantiated, it only works as a parameterized namespace.
  class meta_util #(
      parameter int unsigned WAYS = 4
  );
    localparam int unsigned WAY_W = (WAYS > 1) ? $clog2(WAYS) : 1;

    typedef meta_t [WAYS-1:0] set_t;  //the metadata of one whole set
    typedef logic [WAY_W-1:0] way_t;  //binary way index
    typedef logic [WAYS-1:0] mask_t;  //one bit per way

    //bit-plru: mark way w as most recently used. When every way would be marked,
    //keep only w, so there is always at least one unmarked way to replace
    static function automatic set_t plru_touch(input set_t s, input way_t w);
      set_t r;
      logic all_mru;
      r        = s;
      r[w].mru = 1'b1;
      all_mru  = 1'b1;
      for (int unsigned i = 0; i < WAYS; i++) all_mru &= r[i].mru;
      if (all_mru) for (int unsigned i = 0; i < WAYS; i++) r[i].mru = (i == 32'(w));
      return r;
    endfunction

    //index of the first (lowest) way set in a mask, way 0 when the mask is empty
    static function automatic way_t first_way(input mask_t m);
      way_t r = '0;
      for (int i = int'(WAYS) - 1; i >= 0; i--) if (m[i]) r = way_t'(i);
      return r;
    endfunction

    //way replaced by a refill. The ways in `skip` are not candidates (they are already
    //taken by refills that have not updated the metadata yet). Among the others:
    //the first invalid way, else the first way that is not most recently used and clean,
    //else the first way not most recently used, else the first way that is not skipped.
    //When every way is skipped: way 0.
    //The rules are evaluated side by side on masks and then prioritised, which keeps the
    //logic shallow (a chain of loops over the ways gets deep with the extra input)
    static function automatic way_t pick_victim(input set_t s, input mask_t skip);
      mask_t invalid, clean, not_mru, any;
      for (int unsigned i = 0; i < WAYS; i++) begin
        invalid[i] = !skip[i] && !s[i].valid;
        clean[i]   = !skip[i] && !s[i].mru && !s[i].dirty;
        not_mru[i] = !skip[i] && !s[i].mru;
        any[i]     = !skip[i];
      end
      if (|invalid) return first_way(invalid);
      if (|clean) return first_way(clean);
      if (|not_mru) return first_way(not_mru);
      return first_way(any);
    endfunction
  endclass

  typedef struct {
    int b72;
    int b36;
    int b18;
    int b9;
    int total;
  } ram_config_t;

  function automatic ram_config_t getTagBankConfig(input int tag_width, input int cache_ways);

    //optimal by brute force search, but could be improved with a more intelligent algorithm
    //also only optimal for tag widths, but not by depth, so could be improved to be optimal for both width and depth

    int b72 = 0, b36 = 0, b18 = 0, b9 = 0, total = 0;
    int n = cache_ways;

    //54-bit is already a more than sufficient tag width for a 64-bit address space, no need to support larger tag widths
    if (tag_width > BRAM36 + BRAM18)
      $error("TAG_WIDTH %0d exceeds supported maximum %0d", tag_width, BRAM36 + BRAM18);

    if (cache_ways <= 0) $error("CACHE_WAYS %0d is not a valid number of cache ways", cache_ways);

    if (tag_width <= BRAM9) begin
      b9 = n;
    end else if (tag_width <= BRAM18) begin
      b18 = n;
    end else if (tag_width <= BRAM18 + BRAM9) begin
      b18 = n;
      b9  = n;
    end else if (tag_width <= BRAM36) begin
      b36 = n;
    end else if (tag_width <= BRAM36 + BRAM9) begin
      b36 = n;
      b9  = n;
    end else begin  // up to 54 bits
      b36 = n;
      b18 = n;
    end

    total = b72 + b36 + b18 + b9;
    return ram_config_t'{b72, b36, b18, b9, total};

  endfunction

  function automatic ram_config_t getDataBankConfig(input int data_width, input int line_size);

    int b72 = 0, b36 = 0, b18 = 0, b9 = 0, total = 0;
    int num_words = (line_size * 8) / data_width;

    if (data_width > BRAM72)
      $error("Data width %0d exceeds maximum supported width of %0d", data_width, BRAM72);

    if (line_size < data_width / 8)
      $error("Line size %0d is too small for data width %0d", line_size, data_width);

    if (data_width > BRAM36) begin //usually one jumps from 32-bits to 64-bits, so this is the most common case
      b72 = num_words;
    end else if (data_width > BRAM18) begin
      b36 = num_words;
    end else if (data_width > BRAM9) begin
      b18 = num_words;
    end else begin
      b9 = num_words;
    end

    total = b72 + b36 + b18 + b9;
    return ram_config_t'{b72, b36, b18, b9, total};

  endfunction

endpackage : util_pkg

`endif  // UTIL_SVH
