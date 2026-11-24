`include "includes/util.svh"
`include "includes/wb_interface.sv"
import util_pkg::*;

module request_resolution #(
    parameter byte unsigned DATA_WIDTH = 64,  //bits
    parameter int unsigned CACHE_SIZE = 4096,  //bytes
    parameter byte unsigned LINE_SIZE = 64,  //bytes
    parameter byte unsigned ADDR_WIDTH = 32,
    parameter byte unsigned CPU_TAG_WIDTH = 6,
    parameter byte unsigned SELECT_WIDTH = 8,
    parameter byte unsigned CACHE_WAYS = 4, //setting this to 1 will make the cache direct mapped, otherwise it will be set associative
    parameter byte unsigned EXCEPTION_WIDTH = 2,
    //posible options: "write-back"/"write-through"
    //if write-back selected then write allocate style is used
    parameter string WRITE_STYLE = "write-back",
    //1: the tag is provided by a translation unit (TLB/MMU) that gets the request in parallel
    //   with the cache. Its answer (translated_va_valid or translated_va_kill, one cycle) is
    //   expected when the request is in the tag stage, the cycle after the input stage. When
    //   it comes later the request waits in the tag stage and the requests behind it are stalled
    //0: the tag is taken from the request address (no MMU / VIVT), the
    //   translated_* ports are ignored and can be tied off
    parameter bit ASYNC_VA_TRANSLATION = 1'b1,
    parameter byte unsigned MSHR_ID_WIDTH = 4,
    //local params definitions
    localparam int unsigned CACHE_LINES = CACHE_SIZE / LINE_SIZE,
    localparam int unsigned CACHE_INDEX_WIDTH = $clog2(CACHE_LINES / CACHE_WAYS),
    localparam int unsigned CACHE_TAG_WIDTH = ADDR_WIDTH - CACHE_INDEX_WIDTH - $clog2(LINE_SIZE)
) (
    input logic clk,
    (*direct_reset="true"*) input logic rst,
    input logic en,

    //interface to translation unit (only used when ASYNC_VA_TRANSLATION == 1)
    //the cache controller will handle the handshake with the TLB and it will forwad these signals here
    input logic [CACHE_TAG_WIDTH-1:0] translated_ppn_in,
    input logic translated_va_valid,
    input logic translated_va_kill,
    input logic translated_va_uncacheable,
    input logic [EXCEPTION_WIDTH-1:0] translate_va_fault,

    //interface from arbitrer between CPU or MSHR(refill)
    input logic req_valid,
    input logic [ADDR_WIDTH-1:0] addr,
    //during a MSHR refill this port holds the MSHR index that holds the cache line to be refilled, otherwise is data coming from a cpu store
    input logic [DATA_WIDTH-1:0] data_word_in,
    //this is the complete cache block returned by MSHR during refill
    input logic [LINE_SIZE*8-1:0] data_line_in,
    //this we means that the CPU requested a store
    input logic we,
    //this + the cbo_op_type will tell us if we have a refill in which case data also needs to be stored
    input logic cbo_op_en,
    cbo_op cbo_op_type,
    // the byte select of the cpu load/store request
    input logic [SELECT_WIDTH-1:0] sel,
    // the cpu id of the load/store ops for identification inside the LSU
    input logic [CPU_TAG_WIDTH-1:0] tga,
    //signal the producer to stall in case we have a pending VA translation
    output logic stall,
    // in order to not carry an entire cache line though the cache pipeline we only carry the MSHR id whcoh holds the line
    output logic [MSHR_ID_WIDTH-1:0] mshr_index,
    output logic mshr_refill,

    //data to be passed back to CPU or MSHR
    //the current output is ready to be processed
    output logic cache_resp_ready,
    // whatever data we returns it's a hit, meaning we found a valid tag
    output logic cache_hit,
    //mark if the original cpu request was a store
    // we output it if we have write-through or in case of a miss and the MSHR needs to know this
    output logic cache_we,
    //this acts as a write enable of an entire line to the lower level memory
    output logic cache_dirty,
    output logic uncacheable,
    //the request of this response was killed by an exception during translation, exception_fault
    //holds its code. The code alone cannot signal it, because code 0 can be a real exception
    output logic exception_kill,
    output logic [EXCEPTION_WIDTH-1:0] exception_fault,
    //in case of write-thorugh or uncacheable lines, forward the address and cyte-enable strobes sent by the CPU
    output logic [SELECT_WIDTH-1:0] cache_word_sel,
    output logic [ADDR_WIDTH-1:0] cache_address,
    // the initial LSU id sent by the CPU to be forwarded back for identification
    output logic [CPU_TAG_WIDTH-1:0] cache_cpu_tag,
    // the cache line data that might need to be evicted/sent to lower memory
    // or it might contain a word which is the response needed to be sent back to the CPU.
    // For a CPU store the lowest word is the store data word (to be passed on with
    // cache_address + cache_word_sel), the rest of the line is not meaningful then
    output logic [LINE_SIZE*8-1:0] cache_line_data,
    output logic cache_cbo_valid,
    output cbo_op cache_cbo_op
);

  // ===========================================================================
  // Pipeline overview
  //
  // One request (CPU load / store / block operation, or a refill from the MSHR)
  // enters per cycle and moves through four stages:
  //
  //   (ports)                 the victim way of a refill is chosen from the metadata of its set,
  //                           skipping the ways taken by the refills still in the pipeline
  //   INPUT   *_i_reg         the request is registered and presented to the tag array
  //                           (set index; for a refill also the new tag and the way to replace)
  //   TAG     *_tag_stage     the tag array has read the set and compares the tags (a refill
  //                           has written its tag and reads the one it replaces). The translated
  //                           tag arrives here; a lookup without it waits and stalls what is
  //                           behind it. The MSHR entry of a refill is sent out (mshr_index)
  //   DATA    *_data_stage    the hit is decided with the valid bits, the data array is read
  //                           and written, the metadata is updated
  //   OUTPUT  cache_* ports   the response, together with the line read from the data array
  //
  // The tag array is two stages deep: its request inputs belong to the INPUT stage, its
  // second stage to the TAG stage and its outputs to the DATA stage.
  // All metadata and data updates happen in the DATA stage, in request order, so every
  // request sees the state left by the requests before it.
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // Local parameters, types and helpers
  // ---------------------------------------------------------------------------
  localparam type data_t = bit [DATA_WIDTH-1:0];
  // width of data port in words (1, 2, 4, or 8)
  localparam WORD_WIDTH = SELECT_WIDTH;
  // size of words (8, 16, 32, or 64 bits)
  localparam int unsigned WORD_SIZE = DATA_WIDTH / WORD_WIDTH;
  localparam byte unsigned WAY_W = (CACHE_WAYS > 1) ? $clog2(CACHE_WAYS) : 1;
  localparam int unsigned SETS = CACHE_LINES / CACHE_WAYS;

  localparam int unsigned OFFSET_WIDTH = $clog2(LINE_SIZE);  // byte offset inside a line
  localparam int unsigned WORD_BYTES = DATA_WIDTH / 8;  // bytes per CPU word
  localparam int unsigned WORD_OFFSET = $clog2(WORD_BYTES);  // byte offset inside a word
  localparam int unsigned LINE_WORDS = LINE_SIZE / WORD_BYTES;  // CPU words per line
  localparam int unsigned LANE_BYTES = WORD_SIZE / 8;  // bytes covered by one sel bit
  // address = {tag, set index, byte offset}: width of everything below the tag
  localparam int unsigned INDEX_OFFSET_W = CACHE_INDEX_WIDTH + OFFSET_WIDTH;

  //configuration flags, used as plain constant conditions instead of generate branches
  localparam bit HAS_PLRU = (CACHE_WAYS > 1);  //replacement bits only exist when set associative

  generate
    if (WRITE_STYLE != "write-back" && WRITE_STYLE != "write-through") begin : g_bad_write_style
      $error("WRITE_STYLE must be \"write-back\" or \"write-through\", got \"%s\"", WRITE_STYLE);
    end
  endgenerate

  //fields of an address (each helper only uses its own bits of the address)
  // verilator lint_off UNUSEDSIGNAL
  function automatic logic [CACHE_TAG_WIDTH-1:0] adr_tag(input logic [ADDR_WIDTH-1:0] a);
    return a[ADDR_WIDTH-1-:CACHE_TAG_WIDTH];
  endfunction

  function automatic logic [CACHE_INDEX_WIDTH-1:0] adr_index(input logic [ADDR_WIDTH-1:0] a);
    return a[INDEX_OFFSET_W-1-:CACHE_INDEX_WIDTH];
  endfunction
  // verilator lint_on UNUSEDSIGNAL

  // ---------------------------------------------------------------------------
  // Metadata (valid / dirty / most recently used) of every line, one entry per set.
  // meta_t and the helpers that work on a set are defined in util_pkg.
  // Read while a request is on the ports (victim of a refill), read and written by the
  // DATA stage
  // ---------------------------------------------------------------------------
  typedef meta_util#(CACHE_WAYS)::set_t meta_set_t;
  meta_set_t meta[SETS] = '{default: '0};

  // ---------------------------------------------------------------------------
  // Translation: where the lookup tag comes from.
  // The rest of the module only uses the lookup_tag* signals
  // ---------------------------------------------------------------------------
  logic [ADDR_WIDTH-1:0] adr_i_reg = '0;  // address of the request in the INPUT stage

  logic [CACHE_TAG_WIDTH-1:0] lookup_tag;
  logic lookup_tag_valid, lookup_tag_kill, lookup_tag_uncacheable;
  logic [EXCEPTION_WIDTH-1:0] lookup_tag_fault;
  generate
    if (ASYNC_VA_TRANSLATION == 1'b1) begin : g_ASYNC_VA_TRANSLATION
      //from the translation unit, for the request in the TAG stage
      //(a refill comes with its address already translated by the MSHR, it does not use them)
      assign lookup_tag             = translated_ppn_in;
      assign lookup_tag_valid       = translated_va_valid;
      assign lookup_tag_kill        = translated_va_kill;
      assign lookup_tag_uncacheable = translated_va_uncacheable;
      assign lookup_tag_fault       = translate_va_fault;
    end else begin : g_no_ASYNC_VA_TRANSLATION
      //the tag of the request address, for the request in the INPUT stage
      assign lookup_tag             = adr_tag(adr_i_reg);
      assign lookup_tag_valid       = 1'b1;
      assign lookup_tag_kill        = 1'b0;
      assign lookup_tag_uncacheable = 1'b0;
      assign lookup_tag_fault       = EXCEPTION_WIDTH'(0);
      // verilator lint_off UNUSEDSIGNAL
      wire unused_translation = &{1'b0, translated_ppn_in, translated_va_valid, translated_va_kill, translated_va_uncacheable, translate_va_fault};
      // verilator lint_on UNUSEDSIGNAL
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Pipeline control
  // ---------------------------------------------------------------------------
  //from the tag array: the lookup in the TAG stage has no translation yet and waits for it.
  //The INPUT and TAG stages are held, the DATA stage gets bubbles and the producer is stalled.
  //A refill never waits, its address is already translated by the MSHR
  logic lookup_wait;
  assign stall = en && lookup_wait;

  // ===========================================================================
  // INPUT stage
  // ===========================================================================
  data_t dat_i_reg = '0;
  logic valid_i_reg = '0;
  logic we_i_reg = '0;
  logic cbo_op_en_i_reg = '0;
  cbo_op cbo_op_type_i_reg = cbo_op'(0);
  logic [CPU_TAG_WIDTH-1:0] tga_i_reg = '0;
  logic [SELECT_WIDTH-1:0] sel_i_reg = '0;
  //the way a refill replaces (only used by a refill, it is the tag array write way).
  //It is chosen while the request is still on the ports and registered with it, so that
  //the choice is not on the path to the tag array write enable. It is made from the
  //metadata one cycle earlier than the request reaches this stage; that only makes the
  //choice a little older: the valid/dirty bits of the chosen way are read again in the
  //data stage, where the refill takes effect
  logic [WAY_W-1:0] req_way_in = '0;
  wire [CACHE_INDEX_WIDTH-1:0] set_port = adr_index(addr);
  //ways of that set already taken by the refills still in the pipeline (assigned in the
  //section "Refill forwarding" below, it looks at all three stages)
  logic [CACHE_WAYS-1:0] taken_ways;

  //register the request coming from the arbiter (CPU or MSHR)
  always_ff @(posedge clk) begin
    if (rst) begin
      adr_i_reg <= '0;
      valid_i_reg <= '0;
      we_i_reg <= '0;
      dat_i_reg <= '0;
      sel_i_reg <= '0;
      tga_i_reg <= '0;
      cbo_op_en_i_reg <= '0;
      cbo_op_type_i_reg <= cbo_op'(0);
      req_way_in <= '0;
    end else if (en && !lookup_wait) begin
      adr_i_reg <= addr;
      valid_i_reg <= req_valid;
      we_i_reg <= we;
      cbo_op_en_i_reg <= cbo_op_en;
      cbo_op_type_i_reg <= cbo_op_type;
      dat_i_reg <= data_word_in;
      sel_i_reg <= sel;
      tga_i_reg <= tga;
      req_way_in <= meta_util#(CACHE_WAYS)::pick_victim(meta[set_port], taken_ways);
    end
  end

  wire in_refill = cbo_op_en_i_reg && cbo_op_type_i_reg == REFILL;

  // ===========================================================================
  // TAG stage
  // ===========================================================================
  logic [ADDR_WIDTH-1:0] adr_tag_stage = '0;
  logic [SELECT_WIDTH-1:0] sel_tag_stage = '0;
  logic we_tag_stage = '0;
  logic [CPU_TAG_WIDTH-1:0] tga_tag_stage = '0;
  data_t dat_tag_stage;
  logic cbo_op_en_tag_stage = '0;
  cbo_op cbo_op_type_tag_stage = cbo_op'(0);
  logic [WAY_W-1:0] way_tag_stage = '0;  // refill: the way it replaces (for the refill forwarding)

  always_ff @(posedge clk) begin
    if (rst) begin
      way_tag_stage <= '0;
      adr_tag_stage <= '0;
      we_tag_stage <= '0;
      sel_tag_stage <= '0;
      tga_tag_stage <= '0;
      dat_tag_stage <= '0;
      cbo_op_en_tag_stage <= '0;
      cbo_op_type_tag_stage <= cbo_op'(0);
      mshr_index <= '0;
      mshr_refill <= '0;
    end else if (en && !lookup_wait) begin
      //the address as it came in: with translation its tag is still the virtual one,
      //it is replaced by the translated tag on the way into the data stage
      adr_tag_stage <= adr_i_reg;
      way_tag_stage <= req_way_in;
      we_tag_stage <= we_i_reg;
      sel_tag_stage <= sel_i_reg;
      tga_tag_stage <= tga_i_reg;
      dat_tag_stage <= dat_i_reg;
      cbo_op_en_tag_stage <= cbo_op_en_i_reg;
      cbo_op_type_tag_stage <= cbo_op_type_i_reg;
      //to the MSHR: the entry that holds the line of the refill now in this stage. The MSHR
      //answers with data_line_in one cycle later, when the refill is in the data stage
      mshr_index <= MSHR_ID_WIDTH'(dat_i_reg);
      mshr_refill <= in_refill && valid_i_reg;
    end
  end

  //tag array. Its request inputs come from the INPUT stage, its second stage holds the
  //request of the TAG stage, its outputs belong to the request in the DATA stage
  logic [CACHE_WAYS-1:0] req_way_enc;  // one bit per way whose tag matches (refill: the way it replaces)
  logic req_tag_ready;  // a real request reaches the data stage (not a bubble)
  logic [CACHE_TAG_WIDTH-1:0] refill_tag_evicted;  // refill: the tag it replaced

  tag_array #(
      .TAG_WIDTH(CACHE_TAG_WIDTH),
      .TAG_INDEX(CACHE_INDEX_WIDTH),
      .CACHE_WAYS(CACHE_WAYS),
      .ASYNC_VA_TRANSLATION(ASYNC_VA_TRANSLATION)
  ) u_tag_array (
      .clk(clk),
      .rst(rst),
      .en(en),
      .we(in_refill),  //only a refill can update the tag
      .req_way_in(req_way_in),
      .req_tag_valid(valid_i_reg && !stall),
      .lookup_tag_in(lookup_tag),
      //a killed request is still a request: it must come out with req_tag_ready to be answered
      .lookup_tag_valid(lookup_tag_valid || lookup_tag_kill),
      .req_tag_in(adr_tag(adr_i_reg)),
      .req_index_in(adr_index(adr_i_reg)),
      //outputs
      .req_way_index(req_way_enc),
      .req_tag_ready(req_tag_ready),
      .req_tag_out(refill_tag_evicted),
      .lookup_wait(lookup_wait)
  );

  //translation of the request in the TAG stage. With ASYNC_VA_TRANSLATION the translation
  //unit answers in this stage, the cycle the tag array compares the tag. The answer is taken
  //at the edge the request moves into the data stage (while it waits here the data stage
  //gets bubbles, which are ignored because req_data_ready is low).
  //A refill has no translation, the translation flags do not belong to it.
  //A killed request (exception) still goes on as a real request, so the cache answers it
  //with exception_kill + exception_fault, but it has no side effects (see ds_hit)
  wire ts_refill = cbo_op_en_tag_stage && cbo_op_type_tag_stage == REFILL;
  wire [CACHE_TAG_WIDTH-1:0] ts_tag = (ASYNC_VA_TRANSLATION && !ts_refill) ? lookup_tag : adr_tag(
      adr_tag_stage
  );
  wire ts_kill = lookup_tag_kill && !ts_refill;
  wire ts_uncacheable = lookup_tag_uncacheable && !ts_refill && !ts_kill;

  // ===========================================================================
  // DATA stage
  // ===========================================================================
  logic [ADDR_WIDTH-1:0] adr_data_stage = '0;
  logic [SELECT_WIDTH-1:0] sel_data_stage = '0;
  logic we_data_stage = '0;
  logic [CPU_TAG_WIDTH-1:0] tga_data_stage = '0;
  data_t dat_data_stage = '0;
  logic uncacheable_data_stage = '0;
  logic cbo_op_en_data_stage = '0;
  cbo_op cbo_op_type_data_stage = cbo_op'(0);
  logic [EXCEPTION_WIDTH-1:0] fault_data_stage = '0;
  logic kill_data_stage = '0;

  //not gated by lookup_wait: while a lookup waits in the tag stage this stage gets bubbles
  always_ff @(posedge clk) begin
    if (rst) begin
      adr_data_stage <= '0;
      we_data_stage <= '0;
      sel_data_stage <= '0;
      tga_data_stage <= '0;
      dat_data_stage <= '0;
      cbo_op_en_data_stage <= '0;
      cbo_op_type_data_stage <= cbo_op'(0);
      uncacheable_data_stage <= '0;
      fault_data_stage <= '0;
      kill_data_stage <= '0;
    end else if (en) begin
      adr_data_stage <= {ts_tag, adr_tag_stage[INDEX_OFFSET_W-1:0]};
      we_data_stage <= we_tag_stage;
      sel_data_stage <= sel_tag_stage;
      tga_data_stage <= tga_tag_stage;
      dat_data_stage <= dat_tag_stage;
      cbo_op_en_data_stage <= cbo_op_en_tag_stage;
      cbo_op_type_data_stage <= cbo_op_type_tag_stage;
      uncacheable_data_stage <= ts_uncacheable;
      //the fault code is only kept for a killed request, any other request carries 0
      fault_data_stage <= ts_kill ? lookup_tag_fault : '0;
      kill_data_stage <= ts_kill;
    end
  end

  // --- what the request in this stage is -------------------------------------
  //we just relabel this for consistent naming as it is already delayed by the tag array.
  //It marks a real request in this stage (not a bubble)
  logic req_data_ready;
  assign req_data_ready = req_tag_ready;

  wire ds_refill = req_data_ready && cbo_op_en_data_stage && cbo_op_type_data_stage == REFILL;
  wire ds_cbo = req_data_ready && cbo_op_en_data_stage && cbo_op_type_data_stage != REFILL;

  // --- metadata of its set, and the way it works on ---------------------------
  //The set is read again here, so it includes the update of every older request
  //(they all update in this stage, in order)
  wire [CACHE_INDEX_WIDTH-1:0] set_ds = adr_index(adr_data_stage);
  meta_set_t set_q;
  assign set_q = meta[set_ds];

  logic [CACHE_WAYS-1:0] valid_ways;
  always_comb for (int i = 0; i < CACHE_WAYS; i++) valid_ways[i] = set_q[i].valid;

  //ways selected for the request. For a lookup a matching tag only counts in a valid way:
  //an invalidated way keeps its old tag in the tag array, so the same tag can match in a
  //second, valid way after the line was refilled. For a refill it is the way it replaces
  logic [CACHE_WAYS-1:0] way_sel;
  assign way_sel = ds_refill ? req_way_enc : (req_way_enc & valid_ways);

  //priority encode to get the selected way in binary
  logic [WAY_W-1:0] req_way_binary;
  always_comb begin
    req_way_binary = '0;  // Defaults prevent latches when req is all 0
    // Scan from the lowest to the highest bit. Each active bit overwrites
    // idx, so the last write comes from the highest active bit.
    for (byte unsigned i = 0; i < CACHE_WAYS; i++) begin
      if (way_sel[i]) begin
        req_way_binary = WAY_W'(i);
      end
    end
  end

  //valid/dirty of the selected way (the victim way on a refill)
  logic valid_data_stage;
  logic dirty_data_stage;
  assign valid_data_stage = set_q[req_way_binary].valid;
  assign dirty_data_stage = set_q[req_way_binary].dirty;

  //the line of the request is in the cache: its tag matches in a valid way.
  //A killed (faulted) request never hits: this one gate keeps it from writing the line,
  //updating the metadata and raising cache_dirty
  wire ds_hit = req_data_ready && !ds_refill && !kill_data_stage && (|way_sel) &&
      !uncacheable_data_stage;

  // --- data array: write (store hit or refill) and read -----------------------
  //CPU write request: a store hit updates its word of the line.
  //Both write styles update the line on a store hit and mark it dirty; what differs
  //(forwarding the store to memory, allocation on a miss) is handled by the controller
  logic cpu_store;
  logic [LINE_SIZE-1:0] cpu_we;
  logic [LINE_SIZE*8-1:0] cpu_line;
  wire [OFFSET_WIDTH-1:0] data_stage_offset = adr_data_stage[OFFSET_WIDTH-1:0];

  assign cpu_store = ds_hit && we_data_stage;
  //the word is copied to every word slot of the line, the byte enables pick the addressed one
  assign cpu_line  = {LINE_WORDS{dat_data_stage}};
  always_comb begin
    for (int unsigned i = 0; i < LINE_SIZE; i++) begin
      cpu_we[i] = cpu_store && (i / WORD_BYTES == (int'(data_stage_offset) >> WORD_OFFSET)) &&
          sel_data_stage[(i%WORD_BYTES)/LANE_BYTES];
    end
  end

  //write port mux: a refill writes the whole line that comes from the MSHR, a store hit
  //writes its bytes. Both are the request in the data stage, so they never collide
  logic [  LINE_SIZE-1:0] wr_we;
  logic [LINE_SIZE*8-1:0] wr_line;
  always_comb begin
    if (ds_refill) begin
      wr_we   = '1;
      wr_line = data_line_in;
    end else begin
      wr_we   = cpu_we;
      wr_line = cpu_line;
    end
  end

  //read port: the line of the request in the data stage, in its selected way: the line that
  //was hit, or the victim line a refill replaces (read-first, the old line comes out while
  //the new one is written). The line is on line_data_out in the OUTPUT stage
  wire [LINE_SIZE*8-1:0] line_data_out;
  data_array #(
      .DATA_WIDTH (DATA_WIDTH),
      .INDEX_WIDTH(CACHE_INDEX_WIDTH),
      .LINE_SIZE  (LINE_SIZE),
      .CACHE_WAYS (CACHE_WAYS)
  ) u_data_array (
      .clk(clk),
      .en(en),
      .we(wr_we),
      .wr_index_in(set_ds),
      .wr_way_in(req_way_binary),
      .line_data_in(wr_line),
      .rd_index_in(set_ds),
      .rd_way_in(req_way_binary),
      .line_data_out(line_data_out)
  );

  // --- metadata update --------------------------------------------------------
  //the next value of the whole set is computed and written back
  meta_set_t set_d;
  always_comb begin
    set_d = set_q;
    if (ds_refill) begin
      //the new line replaces the victim way: valid and most recently used. It is dirty only
      //when the MSHR merged a store into it (we set on the refill), otherwise clean
      set_d[req_way_binary] = '{dirty: we_data_stage, mru: 1'b0, valid: 1'b1};
      set_d = meta_util#(CACHE_WAYS)::plru_touch(set_d, req_way_binary);
    end else if (ds_hit && ds_cbo) begin
      //cache block operations only act on a line that is present
      unique case (cbo_op_type_data_stage)
        CLEAN: set_d[req_way_binary].dirty = 1'b0;  //written back, stays valid
        INVAL, FLUSH: set_d[req_way_binary] = '0;
        default: ;
      endcase
    end else if (ds_hit) begin
      //load or store hit: mark the way as used, a store also makes it dirty
      if (we_data_stage) set_d[req_way_binary].dirty = 1'b1;
      set_d = meta_util#(CACHE_WAYS)::plru_touch(set_d, req_way_binary);
    end
    //fields the configuration does not use stay 0
    for (int i = 0; i < CACHE_WAYS; i++) if (!HAS_PLRU) set_d[i].mru = 1'b0;
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      for (int unsigned i = 0; i < SETS; i++) meta[i] <= '0;
    end else if (en) begin
      meta[set_ds] <= set_d;  //unchanged when the data stage has nothing to update
    end
  end

  // ===========================================================================
  // Refill forwarding: for the victim choice of the request on the ports
  // ===========================================================================
  //A refill only updates the metadata in the data stage, so a refill on the ports does not
  //see the ways that the refills ahead of it (still in the INPUT, TAG or DATA stage) are
  //about to fill. Without this, refills of the same set that follow each other within three
  //cycles would choose the same way and the later one would replace the line of the earlier
  //one. So every refill still in the pipeline for the same set takes its way out of the
  //candidates. (The refill in the data stage is included: its update lands at the end of
  //the cycle.) When every way is taken pick_victim falls back to way 0.
  //Only refills are forwarded: hits and block operations ahead in the pipeline also change
  //the metadata, but that only makes the choice slightly older
  always_comb begin
    taken_ways = '0;
    if (valid_i_reg && in_refill && adr_index(adr_i_reg) == set_port) taken_ways[req_way_in] = 1'b1;
    if (mshr_refill && adr_index(adr_tag_stage) == set_port) taken_ways[way_tag_stage] = 1'b1;
    //for a refill req_way_enc is the one-hot way it replaces
    if (ds_refill && set_ds == set_port) taken_ways |= req_way_enc;
  end

  // ===========================================================================
  // OUTPUT stage: the response
  // ===========================================================================
  //the response of a CPU store carries its data word in the lowest word of cache_line_data,
  //for whoever passes the store on: the lower memory (write-through, uncacheable) or the MSHR
  //(miss). cache_address and cache_word_sel say where it goes. A refill (also one with a
  //merged store) and the block operations keep the whole line
  logic  resp_store = '0;
  data_t resp_store_word = '0;

  always_ff @(posedge clk) begin
    if (rst) begin
      resp_store <= '0;
      resp_store_word <= '0;
      cache_hit <= '0;
      cache_address <= '0;
      cache_cpu_tag <= '0;
      cache_we <= '0;
      cache_resp_ready <= '0;
      cache_word_sel <= '0;
      exception_kill <= '0;
      exception_fault <= '0;
      cache_dirty <= '0;
      uncacheable <= '0;
      cache_cbo_valid <= '0;
      cache_cbo_op <= cbo_op'(0);
    end else if (en) begin
      //which request this is
      cache_resp_ready <= req_data_ready;
      cache_cpu_tag <= tga_data_stage;
      cache_cbo_valid <= cbo_op_en_data_stage;
      cache_cbo_op <= cbo_op_type_data_stage;
      //its address; a refill reports the line it replaced
      cache_address <= {
        ds_refill ? refill_tag_evicted : adr_tag(adr_data_stage), adr_data_stage[INDEX_OFFSET_W-1:0]
      };
      cache_word_sel <= sel_data_stage;
      //what happened
      cache_hit <= ds_hit;
      cache_we <= we_data_stage;
      uncacheable <= uncacheable_data_stage;
      //the line on cache_line_data has to be written to the lower memory: the dirty victim
      //of a refill, or a dirty line that is cleaned / flushed
      cache_dirty <= valid_data_stage && dirty_data_stage &&
          (ds_refill || (ds_hit && ds_cbo &&
                         (cbo_op_type_data_stage == CLEAN || cbo_op_type_data_stage == FLUSH)));
      //exception: only with a real response (the data stage also sees bubbles)
      exception_kill <= req_data_ready && kill_data_stage;
      exception_fault <= req_data_ready ? fault_data_stage : '0;
      //store data word
      resp_store <= we_data_stage && !cbo_op_en_data_stage;
      resp_store_word <= dat_data_stage;
    end
  end

  //the line read in the data stage arrives here from the data array
  always_comb begin
    cache_line_data = line_data_out;
    if (resp_store) cache_line_data[DATA_WIDTH-1:0] = resp_store_word;
  end

endmodule
