`include "includes/util.svh"
import util_pkg::*;

module mshr #(
    parameter byte unsigned DATA_WIDTH = 64,  //bits
    parameter byte unsigned NUM_ENTRIES = 4,  //how many MSHR entries are supported
    parameter byte unsigned LINE_SIZE = 64,  //bytes
    parameter byte unsigned ADDR_WIDTH = 32,
    parameter byte unsigned CPU_TAG_WIDTH = 6,
    parameter byte unsigned SELECT_WIDTH = 8
) (
    input logic clk,
    input logic reset,
    input logic en,
    //signals comming at the end of a request resolution for MSHR validation and retention
    input logic cache_resp_valid,
    input logic cache_hit,
    input logic cache_we,
    input logic [SELECT_WIDTH-1:0] cache_word_sel,
    input logic [ADDR_WIDTH-1:0] cache_address,
    input logic [CPU_TAG_WIDTH-1:0] cache_cpu_tag,
    input logic [DATA_WIDTH-1:0] cache_cpu_data,
    //address and valid signal coming from request_resolution when a refill is requested
    input logic [$clog2(NUM_ENTRIES)-1:0] mshr_address_in,
    input logic mshr_address_valid,
    //data coming from lower level memory
    input logic data_line_valid,
    input logic [LINE_SIZE*8-1:0] data_line_in,
    //data line needed by a refill
    output logic [LINE_SIZE*8-1:0] data_line_out,
    //output ports used for a replay, sent to request resolution
    output logic req_valid,
    output logic [ADDR_WIDTH-1:0] req_addr,
    output logic [DATA_WIDTH-1:0] req_data,
    //this is the complete cache block returned by MSHR during refill
    output logic req_we,
    output logic [SELECT_WIDTH-1:0] req_sel,
    output logic [CPU_TAG_WIDTH-1:0] req_tga
);




endmodule


//module that contain the logic for one entry
//contains the tag register, the line buffer and the fsm logic for handling it
module mshr_entry #(
    parameter byte unsigned LINE_SIZE = 64,  //bytes
    parameter byte unsigned ADDR_WIDTH = 32,  //bits
    localparam byte unsigned TAG_WIDTH = ADDR_WIDTH - ($clog2(LINE_SIZE))
) (
    input logic clk,
    input logic reset,
    input logic en,
    //MSHR controller signal for flaging that a miss needs to be registered
    input logic valid_miss,
    //flag that the refilled line has been evicted and must be requested again
    //the entry still appears as busy, but it stops any drainage and only registers further misses
    input logic line_evicted,
    //the line was refilled in cache and the drainage of the waiters can start
    input logic refill_valid,
    //no waiters depending on this entry, can be cleared
    input logic drain_empty,
    //mark that the line is ready to be collected
    input logic line_buffer_valid,
    //flag that the request line can be served by the request port
    input logic req_line_valid,
    //tag comming from a missed request
    input logic [ADDR_WIDTH-1:0] address_in,
    //data beat comming from lower level memory
    input logic [LINE_SIZE*8-1:0] line_buffer_in,
    //entry occupied and not available to be used yet
    output logic busy,
    //entry has a complete line buffer ready to be refilled
    output logic refill_ready,
    //entry refilled and ready to drain it's waiters
    output logic drain_ready,
    //output the entire line buffer to be used for refill
    output logic [LINE_SIZE*8-1:0] line_buffer_out,
    //mark that the input tag matches the entry tag and can be served by this entry
    output logic tag_hit,
    //request line enbale
    output logic req_line_ready,
    //output address to next level for line request
    output logic [ADDR_WIDTH-1:0] address_out
);

  typedef enum bit [2:0] {
    IDLE,  //entry not busy, can take a new miss
    REQUEST_LINE,  //start the request to next level memory for the missing line
    COLLECT_LINE,  //wait for the entire line to be collected
    REFILL_LINE,  //send a refill request down the cache pipeline
    DRAIN_WAITERS  //let the waiters know they can be scheduled and wait until last one is completed
  } mshr_entry_fsm;


  //state regs
  mshr_entry_fsm current = IDLE, next;
  logic [ ADDR_WIDTH-1:0] address_reg;
  logic [LINE_SIZE*8-1:0] line_buffer_reg;

  //outputs
  //always bind the address and line buffers regs to their outputs
  assign address_out = address_reg;
  assign line_buffer_out = line_buffer_reg;
  assign tag_hit = busy &&
                  (address_reg[ADDR_WIDTH-1-:TAG_WIDTH] == address_in[ADDR_WIDTH-1-:TAG_WIDTH]);

  //sequential logic
  always_ff @(posedge clk) begin
    if (reset) begin
      current <= IDLE;
      address_reg <= '0;
    end else if (en) begin
      current <= next;
      if (valid_miss && !busy) address_reg <= address_in;
      if (line_buffer_valid) line_buffer_reg <= line_buffer_in;
    end
  end

  always_comb begin

    //default values
    next = current;
    busy = '1;  //we are almost always busy except when idle
    req_line_ready = '0;
    refill_ready = '0;
    drain_ready = '0;

    unique case (current)
      IDLE: begin
        busy = '0;
        if (valid_miss && !busy) next = REQUEST_LINE;
      end
      REQUEST_LINE: begin
        req_line_ready = '1;
        if (req_line_valid) next = COLLECT_LINE;
      end
      COLLECT_LINE: begin
        if (line_buffer_valid) next = REFILL_LINE;
      end
      REFILL_LINE: begin
        refill_ready = '1;
        if (refill_valid) next = DRAIN_WAITERS;
      end
      DRAIN_WAITERS: begin
        drain_ready = '1;
        if (drain_empty) next = IDLE;
        else if (line_evicted) next = REQUEST_LINE;
      end
    endcase
  end

endmodule
