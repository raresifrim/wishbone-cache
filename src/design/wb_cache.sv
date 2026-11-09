`include "includes/util.svh"
`include "includes/wb_interface.sv"
import util_pkg::*;

module wb_cache #(
    parameter int CACHE_SIZE = 4096,  //bytes
    parameter int LINE_SIZE = 32,  //bytes
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int CACHE_WAYS = 4 //setting this to 1 will make the cache direct mapped, otherwise it will be set associative
) (
    input logic clk,
    (*direct_reset="true"*) input logic rst,
    wishboneIf.Slave wb_cpu,
    wishboneIf.Master wb_mem
);

  /* 
    Cache parameters
    The cache will be structed as follows:
    - The cache is set associative, with a number of ways defined by the CACHE_WAYS parameter. If CACHE_WAYS is set to 1, the cache will be direct mapped.
    - The cache is organized in lines, with a number of logical lines defined by the CACHE_SIZE / LINE_SIZE parameter.
    - The physical number of lines will actually be CACHE_WAYS * (CACHE_SIZE / LINE_SIZE)
    - The data array of the cache will be partitioned into banks, each bank holding a word of data, which is further defined by DATA_WIDTH.
    - The number of banks will be equal to the number of words per line, which is defined by LINE_SIZE / DATA_WIDTH.
    - Each Bank is implemented as a separate BRAM, and will be accessed in parallel to provide the full line of data.
    - Each Bank holds all the ways of evevery line, so the total size of each bank will be CACHE_WAYS * (CACHE_SIZE / LINE_SIZE) * DATA_WIDTH bits.
*/

  localparam int CACHE_LINES = CACHE_SIZE / LINE_SIZE;
  localparam int TAG_LINES = CACHE_SIZE / LINE_SIZE;
  localparam int CACHE_INDEX_WIDTH = $clog2(CACHE_LINES / CACHE_WAYS);
  localparam int CACHE_TAG_WIDTH = ADDR_WIDTH - CACHE_INDEX_WIDTH - $clog2(LINE_SIZE);
  localparam int SELECT_WIDTH = (DATA_WIDTH / 8);
  localparam int BANKS = (LINE_SIZE * 8) / DATA_WIDTH;

  localparam ram_config_t data_bank_config = getDataBankConfig(DATA_WIDTH, LINE_SIZE);

  generate


  endgenerate


endmodule
