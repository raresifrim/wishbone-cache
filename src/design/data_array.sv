`include "includes/util.svh"
import util_pkg::*;

module data_array #(
    parameter int DATA_WIDTH  = 32,
    parameter int INDEX_WIDTH = 20,
    parameter int LINE_SIZE   = 32,
    parameter int CACHE_WAYS  = 4
) (
    input logic clk,
    input logic [LINE_SIZE-1:0] we,  //write enable select for each byte
    input logic en,
    input logic [INDEX_WIDTH-1:0] addr_index_in,
    input logic [$clog2(CACHE_WAYS)-1:0] way_offset_in,
    input logic [LINE_SIZE*8-1:0] line_data_in,
    output logic [LINE_SIZE*8-1:0] line_data_out
);

  localparam ram_config_t data_bank_config = getDataBankConfig(DATA_WIDTH, LINE_SIZE);

  // Every bank holds all the ways of every set: line address = {set index, way}
  localparam int RAM_ADDR_WIDTH = INDEX_WIDTH + $clog2(CACHE_WAYS);
  wire [RAM_ADDR_WIDTH-1:0] line_addr = {addr_index_in, way_offset_in};

  logic [DATA_WIDTH-1:0] read_data_set[data_bank_config.total];
  logic [DATA_WIDTH-1:0] write_data_set[data_bank_config.total];
  logic [(DATA_WIDTH/8)-1:0] we_set[data_bank_config.total];

  generate
    for (genvar i = 0; i < data_bank_config.total; i++) begin
      assign write_data_set[i] = line_data_in[i*DATA_WIDTH+:DATA_WIDTH];
      assign line_data_out[i*DATA_WIDTH+:DATA_WIDTH] = read_data_set[i];
      assign we_set[i] = we[i*(DATA_WIDTH/8)+:DATA_WIDTH/8];
    end
  endgenerate

  generate
    if (data_bank_config.b72 > 0) begin : data_bank_72_gen
      ram_sdp_3d #(
          .NUM_RAMS     (data_bank_config.b72),
          .ADDRESS_WIDTH(RAM_ADDR_WIDTH),
          .DATA_WIDTH   (DATA_WIDTH)
      ) ram_sdp_3d (
          .clk  (clk),
          .wea  (we_set),
          .ena  (en),
          .addra(line_addr),
          .dina (write_data_set),
          .enb  (en),
          .addrb(line_addr),
          .doutb(read_data_set)
      );
    end else if (data_bank_config.b36 > 0) begin : data_bank_36_gen
      ram_sdp_3d #(
          .NUM_RAMS     (data_bank_config.b36),
          .ADDRESS_WIDTH(RAM_ADDR_WIDTH),
          .DATA_WIDTH   (DATA_WIDTH)
      ) ram_sdp_3d (
          .clk  (clk),
          .wea  (we_set),
          .ena  (en),
          .addra(line_addr),
          .dina (write_data_set),
          .enb  (en),
          .addrb(line_addr),
          .doutb(read_data_set)
      );
    end else if (data_bank_config.b18 > 0) begin : data_bank_18_gen
      ram_sdp_3d #(
          .NUM_RAMS     (data_bank_config.b18),
          .ADDRESS_WIDTH(RAM_ADDR_WIDTH),
          .DATA_WIDTH   (DATA_WIDTH)
      ) ram_sdp_3d (
          .clk  (clk),
          .wea  (we_set),
          .ena  (en),
          .addra(line_addr),
          .dina (write_data_set),
          .enb  (en),
          .addrb(line_addr),
          .doutb(read_data_set)
      );
    end
  endgenerate

endmodule
