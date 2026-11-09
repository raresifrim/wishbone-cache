`include "includes/util.svh"
import util_pkg::*;

module tag_array #(
    parameter int TAG_WIDTH  = 20,
    parameter int TAG_INDEX  = 512,
    parameter int CACHE_WAYS = 4
) (
    input logic clk,
    input logic we,
    input logic en,

    // write the tag to the tag array on a cache fill, specifying the way index to write to
    input logic [ TAG_WIDTH-1:0] resp_tag_in,
    input logic [ TAG_INDEX-1:0] resp_index_in,
    input logic [CACHE_WAYS-1:0] resp_way_index,

    // we match the tag on a request, and return the way index of the matching tag
    input logic [TAG_WIDTH-1:0] req_tag_in,
    input logic [TAG_INDEX-1:0] req_index_in,
    output logic [CACHE_WAYS-1:0] req_way_index,
    output logic req_hit
);

  localparam ram_config_t tag_bank_config = getTagBankConfig(TAG_WIDTH, CACHE_WAYS);
  // reassembled tag per way
  // force it to wire
  wire [TAG_WIDTH-1:0] tag_rd[CACHE_WAYS];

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
        ram_sdp_bram #(
            .DATA_WIDTH(W36),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk  (clk),
            .en   (en),
            .we   (we && (resp_way_index == i)),
            .addra(resp_index_in),
            .dina (resp_tag_in[OFF36+:W36]),
            .addrb(req_index_in),
            .doutb(tag_rd[i][OFF36+:W36])
        );
      end

      if (W18 > 0) begin : g_b18
        ram_sdp_bram #(
            .DATA_WIDTH(W18),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk  (clk),
            .en   (en),
            .we   (we && (resp_way_index == i)),
            .addra(resp_index_in),
            .dina (resp_tag_in[OFF18+:W18]),
            .addrb(req_index_in),
            .doutb(tag_rd[i][OFF18+:W18])
        );
      end

      if (W9 > 0) begin : g_b9
        ram_sdp_bram #(
            .DATA_WIDTH(W9),
            .ADDR_WIDTH(TAG_INDEX)
        ) u_ram (
            .clk  (clk),
            .en   (en),
            .we   (we && (resp_way_index == i)),
            .addra(resp_index_in),
            .dina (resp_tag_in[OFF9+:W9]),
            .addrb(req_index_in),
            .doutb(tag_rd[i][OFF9+:W9])
        );
      end

    end
  endgenerate


  // Stage 1: tag RAMs are read and the request tag is registered alongside
  // Stage 2: compare and register way mask + hit together, so both refer to
  //          the same request
  logic [TAG_WIDTH-1:0] req_tag;
  logic [CACHE_WAYS-1:0] way_match;

  always_comb begin
    for (int i = 0; i < CACHE_WAYS; i++) begin
      way_match[i] = (req_tag == tag_rd[i]);
    end
  end

  always_ff @(posedge clk) begin
    if (en) begin
      req_tag       <= req_tag_in;
      req_way_index <= way_match;
      req_hit       <= |way_match;
    end
  end


endmodule
