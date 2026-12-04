`timescale 1ns/1ps
module tb_top;
  reg clk=0;
  always #10 clk=~clk;
  reg [1:0] KEY=2'b10; // KEY0 held reset, KEY1 unpressed
  reg [9:0] SW=0;
  wire [9:0] LEDR;
  wire [7:0] HEX0,HEX1,HEX2,HEX3,HEX4,HEX5;
  wire [3:0] VGA_R,VGA_G,VGA_B;
  wire VGA_HS,VGA_VS;
  green_corridor_top #(.TICK_DIV(2),.VEHICLE_TICKS(5)) dut(
    .MAX10_CLK1_50(clk),.KEY(KEY),.SW(SW),.LEDR(LEDR),
    .HEX0(HEX0),.HEX1(HEX1),.HEX2(HEX2),.HEX3(HEX3),
    .HEX4(HEX4),.HEX5(HEX5),
    .UART_RX(1'b1),.UART_TX()
  );
  initial begin
    $dumpfile("top.vcd"); $dumpvars(0,tb_top);
    repeat (3) @(negedge clk); KEY[0]=1;
    if (!LEDR[6]) $fatal(1,"FAIL reset-release indicator");
    // KEY1 capture origin=0 and start first route.
    repeat (4) @(negedge clk); KEY[1]=0;
    repeat (5) @(negedge clk); KEY[1]=1;
    if (!LEDR[9]) $fatal(1,"FAIL KEY1-detected indicator");
    wait (LEDR[0] && LEDR[1]);
    $display("Top route ready. ETA=%0d, hops=%0d", dut.eta_cost, dut.route_hops);
    if (dut.eta_cost !== 16'd14) $fatal(1,"FAIL top route cost");
    wait (LEDR[4]);
    if (dut.vehicle_node !== 6'd63) $fatal(1,"FAIL vehicle destination");
    if (LEDR[3]) $fatal(1,"FAIL vehicle running after arrival");
    $display("ALL TOP TESTS PASSED");
    $finish;
  end
  initial begin #300000; $fatal(1,"TIMEOUT top"); end
endmodule
