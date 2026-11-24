`include "includes/util.svh"
import util_pkg::*;

module tag_array #(
    parameter byte unsigned TAG_WIDTH = 20,
    parameter byte unsigned TAG_INDEX = 10,  // Depth is 2**TAG_INDEX (e.g., 10 = 1024 depth)
    parameter byte unsigned CACHE_WAYS = 4,
    parameter bit ASYNC_VA_TRANSLATION = 1'b1,
    localparam byte unsigned WAY_W = (CACHE_WAYS > 1) ? $clog2(CACHE_WAYS) : 1
) (
    input logic clk,
    input logic rst,
    input logic en,
    input logic we,

    // One request per cycle, marked by req_tag_valid:
    //   cpu request (we = 0): match lookup_tag_in, return one bit per way whose tag matches
    //                         (the parent combines it with its valid bits to decide the hit)
    //   refill      (we = 1): write the new tag into way req_way_in and return the old one
    //                         (victim tag) and req_way_index = one-hot req_way_in, so the
    //                         data stage can use it to write the refill line
    input logic req_tag_valid,
    input logic [TAG_WIDTH-1:0] req_tag_in,  // refill only: new tag, with the request
    // tag compared on a cpu request:
    //   ASYNC_VA_TRANSLATION = 0: presented with the request
    //   ASYNC_VA_TRANSLATION = 1: presented by the translation unit when the request is in the
    //                             second stage (the cycle after the request), or later
    input logic [TAG_WIDTH-1:0] lookup_tag_in,
    input logic lookup_tag_valid,
    input logic [TAG_INDEX-1:0] req_index_in,
    input logic [WAY_W-1:0] req_way_in,  // refill only: way to replace
    output logic [CACHE_WAYS-1:0] req_way_index,
    output logic req_tag_ready,
    output logic [TAG_WIDTH-1:0] req_tag_out,
    // ASYNC_VA_TRANSLATION = 1: the lookup in the second stage has no valid lookup tag yet.
    // The array holds it there (with the set it has read) until the tag is valid, takes no
    // new request meanwhile and outputs nothing (req_tag_ready low). The parent must keep
    // the request it presents and hold its own stages. Always 0 when ASYNC_VA_TRANSLATION = 0
    output logic lookup_wait
);

  localparam ram_config_t tag_bank_config = getTagBankConfig(TAG_WIDTH, CACHE_WAYS);
  // reassembled tag per way
  // force it to wire
  wire [TAG_WIDTH-1:0] tag_rd[CACHE_WAYS];

  // a refill is a valid request with we set
  wire refill = we && req_tag_valid;

  generate
    // Bit bookkeeping: fill 36 → 18 → 9 starting at the LSBs,
    // the last enabled bank takes the leftover MSBs
    localparam int REM0 = TAG_WIDTH;
    localparam int W36 = (tag_bank_config.b36 > 0) ? ((REM0 > BRAM36) ? BRAM36 : REM0) : 0;
    localparam int REM1 = REM0 - W36;
    localparam int W18 = (tag_bank_config.b18 > 0) ? ((REM1 > BRAM18) ? BRAM18 : REM1) : 0;
    localparam int REM2 = REM1 - W18;
    localparam int W9 = (tag_bank_config.b9 > 0) ? ((REM2 > BRAM9) ? BRAM9 : REM2) : 0;
    localparam int REM3 = REM2 - W9;

    localparam int OFF36 = 0;
    localparam int OFF18 = OFF36 + W36;
    localparam int OFF9 = OFF18 + W18;

    // Safety net: the chosen config must cover the whole tag
    if (REM3 != 0) begin : g_cover_check
      $error("Tag bank config covers %0d of %0d bits", TAG_WIDTH - REM3, TAG_WIDTH);
    end

    for (genvar i = 0; i < CACHE_WAYS; i++) begin : g_way

      if (W36 > 0) begin : g_b36
        ram_sp_bram #(
            .DATA_WIDTH(W36),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk(clk),
            .en(en && !lookup_wait),  // a waiting lookup keeps the set it has read
            .we(refill && (req_way_in == i)),
            .addr(req_index_in),
            .din(req_tag_in[OFF36+:W36]),
            .dout(tag_rd[i][OFF36+:W36])
        );
      end

      if (W18 > 0) begin : g_b18
        ram_sp_bram #(
            .DATA_WIDTH(W18),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk(clk),
            .en(en && !lookup_wait),  // a waiting lookup keeps the set it has read
            .we(refill && (req_way_in == i)),
            .addr(req_index_in),
            .din(req_tag_in[OFF18+:W18]),
            .dout(tag_rd[i][OFF18+:W18])
        );
      end

      if (W9 > 0) begin : g_b9
        ram_sp_bram #(
            .DATA_WIDTH(W9),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk(clk),
            .en(en && !lookup_wait),  // a waiting lookup keeps the set it has read
            .we(refill && (req_way_in == i)),
            .addr(req_index_in),
            .din(req_tag_in[OFF9+:W9]),
            .dout(tag_rd[i][OFF9+:W9])
        );
      end

    end
  endgenerate


  // Stage 1: tag RAMs are read (and written on a refill, read-first so the old
  //          tag comes out), the request fields are registered alongside
  // Stage 2: compare and register way mask + hit + victim tag + ready together,
  //          so all of them refer to the same request
  logic                  req_refill = '0;
  logic [     WAY_W-1:0] req_way = '0;
  logic                  req_valid = '0;
  logic [ TAG_WIDTH-1:0] cmp_tag;  // tag compared in stage 1
  logic                  cmp_tag_valid;
  logic [CACHE_WAYS-1:0] way_match;

  //in case of VIPT we compare the tags inside the cache with the async translated tag as soon as it comes,
  //which is expected earliest in the second stage, by the time all tags of the set have been read.
  //If it is not valid yet the lookup waits in the second stage (lookup_wait) until it is.
  //in case of PIPT the lookup tag comes at the same time with the request, a lookup whose
  //lookup tag is not valid is dropped (req_tag_ready stays low)
  generate
    if (ASYNC_VA_TRANSLATION == 1'b0) begin : g_pipt
      // the physical/translated tag comes with the request, register it next to the index
      logic [TAG_WIDTH-1:0] lookup_tag_q;
      logic                 lookup_tag_valid_q;
      always_ff @(posedge clk) begin
        if (rst) begin
          lookup_tag_q       <= '0;
          lookup_tag_valid_q <= '0;
        end else if (en) begin
          lookup_tag_q       <= lookup_tag_in;
          lookup_tag_valid_q <= lookup_tag_valid;
        end
      end
      assign cmp_tag       = lookup_tag_q;
      assign cmp_tag_valid = lookup_tag_valid_q;
      assign lookup_wait   = 1'b0;
    end else if (ASYNC_VA_TRANSLATION == 1'b1) begin : g_vipt
      // the translated tag arrives from the TLB in stage 1, together with the tags read
      assign cmp_tag       = lookup_tag_in;
      assign cmp_tag_valid = lookup_tag_valid;
      assign lookup_wait   = req_valid && !req_refill && !cmp_tag_valid;
    end
  endgenerate

  always_comb begin
    for (int i = 0; i < CACHE_WAYS; i++) way_match[i] = (cmp_tag == tag_rd[i]);
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      req_refill <= '0;
      req_way    <= '0;
      req_valid  <= '0;
      req_way_index <= '0;
      req_tag_out <= '0;
      req_tag_ready <= '0;
    end else if (en) begin
      //1st stage register the inputs (held while the lookup in the second stage waits)
      if (!lookup_wait) begin
        req_refill <= refill;
        req_way    <= req_way_in;
        req_valid  <= req_tag_valid;
      end
      //2nd stage register the outputs (a waiting lookup sends a bubble: req_tag_ready low)
      if (req_refill) begin
        //the refill "hits" in the way it replaces, so the data stage writes the line there
        req_way_index <= CACHE_WAYS'(1) << req_way;
        req_tag_out   <= tag_rd[req_way];  // victim tag
        req_tag_ready <= 1'b1;  // no lookup tag needed
      end else begin
        req_way_index <= way_match;
        req_tag_out   <= '0;
        req_tag_ready <= req_valid && cmp_tag_valid;
      end
    end
  end


endmodule
