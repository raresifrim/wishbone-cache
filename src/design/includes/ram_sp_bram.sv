// Single-port block RAM, read-first: on a write the output returns the old
// content of the address, the new data is visible from the next cycle on
module ram_sp_bram #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 10   // 1024 depth
) (
    input  wire                  clk,
    input  wire                  en,    // Memory enable
    input  wire                  we,    // Write enable
    input  wire [ADDR_WIDTH-1:0] addr,  // Address bus
    input  wire [DATA_WIDTH-1:0] din,   // Data input
    output reg  [DATA_WIDTH-1:0] dout   // Data output
);

  (* ram_style = "block" *)
  reg [DATA_WIDTH-1:0] ram[(1 << ADDR_WIDTH)-1:0];

  always @(posedge clk) begin
    if (en) begin
      if (we) begin
        ram[addr] <= din;
      end
      dout <= ram[addr];  // Non-blocking assignment captures old value
    end
  end

endmodule
