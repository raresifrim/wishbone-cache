// 3-D Ram Inference Example (Simple Dual port) with byte write enable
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

  (* ram_style = "block" *)
  reg [DATA_WIDTH-1:0] mem[NUM_RAMS][2**ADDRESS_WIDTH];
  wire [NUM_RAMS-1:0] ena_w, enb_w;
  wire [ADDRESS_WIDTH-1:0] addra_w[NUM_RAMS], addrb_w[NUM_RAMS];

  // PORT_A
  genvar i;
  generate
    for (i = 0; i < NUM_RAMS; i = i + 1) begin : port_a_ops
      assign ena_w[i]   = ena;
      assign addra_w[i] = addra;
      always @(posedge clk) begin
        if (ena_w[i]) begin
          for (int j = 0; j < DATA_WIDTH / BYTE_WIDTH; j++) begin
            if (wea[i][j]) begin
              mem[i][addra_w[i]][j*BYTE_WIDTH+:BYTE_WIDTH] <= dina[i][j*BYTE_WIDTH+:BYTE_WIDTH];
            end
          end
        end
      end
    end
  endgenerate

  //PORT_B
  generate
    for (i = 0; i < NUM_RAMS; i = i + 1) begin : port_b_ops
      assign enb_w[i]   = enb;
      assign addrb_w[i] = addrb;
      always @(posedge clk) begin
        if (enb_w[i]) doutb[i] <= mem[i][addrb_w[i]];
      end
    end
  endgenerate

endmodule
