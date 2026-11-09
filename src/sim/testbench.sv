module tb ();

  logic clk;
  logic rst;

  always #5 clk = ~clk;

  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb);
    clk = 0;
    rst = 1;
    #10 rst = 0;
  end

  initial begin
    // TODO: add testbench stimulus here
  end

endmodule
