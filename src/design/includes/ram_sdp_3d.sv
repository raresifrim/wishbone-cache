// 3-D RAM (simple dual port) with byte write enable.
// One 2-D memory per RAM: Vivado infers a byte-write block RAM from a 2-D array,
// but not from a single 3-D array with byte enables.
module ram_sdp_3d #(
    parameter int NUM_RAMS = 2,
    parameter int ADDRESS_WIDTH = 10,
    parameter int DATA_WIDTH = 32,
    localparam int BYTE_WIDTH = 8
) (
    input clk,

    // Port A: Write-Only Port, allows specification of which RAM to write to, and which bytes to write to
    input [(DATA_WIDTH/BYTE_WIDTH)-1:0] wea[NUM_RAMS],
    input ena,
    input [ADDRESS_WIDTH-1:0] addra,
    input [DATA_WIDTH-1:0] dina[NUM_RAMS],

    // Port B: Read-Only Port, reads from all RAMs in parallel, allowing for a full line of data to be read at once
    input enb,
    input [ADDRESS_WIDTH-1:0] addrb,
    output reg [DATA_WIDTH-1:0] doutb[NUM_RAMS]
);

  generate
    for (genvar i = 0; i < NUM_RAMS; i = i + 1) begin : g_ram
      (* ram_style = "block" *)
      reg [DATA_WIDTH-1:0] mem[2**ADDRESS_WIDTH];

      // PORT_A
      always @(posedge clk) begin
        if (ena) begin
          for (int j = 0; j < DATA_WIDTH / BYTE_WIDTH; j++) begin
            if (wea[i][j]) mem[addra][j*BYTE_WIDTH+:BYTE_WIDTH] <= dina[i][j*BYTE_WIDTH+:BYTE_WIDTH];
          end
        end
      end

      // PORT_B (read-first: a read of the address being written returns the old data)
      always @(posedge clk) begin
        if (enb) doutb[i] <= mem[addrb];
      end
    end
  endgenerate

endmodule
