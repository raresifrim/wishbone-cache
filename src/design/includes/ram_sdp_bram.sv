// Xilinx Recommended Simple Dual-Port BRAM Inference Template
// Validated for Vivado Synthesis
module ram_sdp_bram #(
    parameter int DATA_WIDTH = 32,  // Width of data bus
    parameter int ADDR_WIDTH = 10   // Depth is 2**ADDR_WIDTH (e.g., 10 = 1024 depth)
) (
    input logic clk,
    input logic en,
    input logic we,   // Write Enable

    // Port A: Write-Only Port
    input logic [ADDR_WIDTH-1:0] addra,  // Write Address
    input logic [DATA_WIDTH-1:0] dina,   // Data Input

    // Port B: Read-Only Port
    input  logic [ADDR_WIDTH-1:0] addrb,  // Read Address
    output logic [DATA_WIDTH-1:0] doutb   // Data Output
);

  localparam int RAM_DEPTH = 1 << ADDR_WIDTH;

  // Force Vivado to use Block RAM resources instead of LUTRAM
  (* ram_style = "block" *)
  logic [DATA_WIDTH-1:0] bram_array[RAM_DEPTH-1:0];

  // Port A: Synchronous Write Process
  always_ff @(posedge clk) begin
    if (en) begin
      if (we) begin
        bram_array[addra] <= dina;
      end
    end
  end

  // Port B: Synchronous Read Process
  always_ff @(posedge clk) begin
    if (en) begin
      doutb <= bram_array[addrb];
    end
  end

endmodule
