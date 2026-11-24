`include "includes/util.svh"
`include "includes/wb_interface.sv"
import util_pkg::*;

module wb_cache #(
    parameter int unsigned CACHE_SIZE = 4096,  //bytes
    parameter byte unsigned LINE_SIZE = 64,  //bytes
    parameter byte unsigned ADDR_WIDTH = 32,
    parameter byte unsigned CACHE_WAYS = 4, //setting this to 1 will make the cache direct mapped, otherwise it will be set associative
    //posible options: "write-back"/"write-through"
    //if write-back selected then write allocate style is used
    parameter string WRITE_STYLE = "write-back",
    //1: the tag is provided by a translation unit (TLB/MMU)
    //0: the tag is taken from the request address (no MMU / VIVT), the
    //   translated_tag_* ports are ignored and can be tied off
    parameter bit TAG_TRANSLATION = 1'b1
) (
    input logic clk,
    (*direct_reset="true"*) input logic rst,
    input logic en,
    input logic i_flush,  //invalidate the entire cache at once

    //interface to translation unit (only used when TAG_TRANSLATION == 1)
    input logic [CACHE_TAG_WIDTH-1:0] translated_tag_in,
    input logic translated_tag_valid,
    input logic translated_tag_kill,
    output logic translated_tag_ready,

    //interface to CPU
    wishboneIf.Slave wb_cpu,

    //interface to lower level memory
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


endmodule
