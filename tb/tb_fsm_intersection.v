`timescale 1ns/1ps
module tb_fsm_intersection;
  reg clk=0;
  always #5 clk=~clk;
  reg rst_n=0, tick_en=1, request=0, request_ew=1;
  wire ns_green, ew_green, ns_yellow, ew_yellow, priority_granted;
  wire [3:0] state;
  integer cycles=0;
  integer saw_yellow=0, saw_clearance=0, saw_priority=0;
  fsm_intersection #(.NORMAL_TICKS(7),.YELLOW_TICKS(3),
     .CLEAR_TICKS(2),.RECOVERY_TICKS(2)) dut(
    .clk(clk),.rst_n(rst_n),.tick_en(tick_en),
    .request(request),.request_ew(request_ew),
    .ns_green(ns_green),.ew_green(ew_green),
    .ns_yellow(ns_yellow),.ew_yellow(ew_yellow),
    .priority_granted(priority_granted),.state(state));
  always @(negedge clk) if (rst_n) begin
    cycles=cycles+1;
    if (ns_green && ew_green) $fatal(1,"FAIL conflicting greens");
    if ((ns_yellow || ew_yellow) && (ns_green || ew_green))
      $fatal(1,"FAIL green during yellow");
    if (request && state==3) saw_yellow=1;
    if (request && state==5) saw_clearance=1;
    if (request && state==7) saw_priority=1;
  end
  initial begin
    $dumpfile("fsm_intersection.vcd"); $dumpvars(0,tb_fsm_intersection);
    repeat(2) @(negedge clk); rst_n=1;
    @(negedge clk); request=1; request_ew=1; // opposite NS => EW
    repeat(10) @(negedge clk);
    if (!(saw_yellow && saw_clearance && saw_priority && priority_granted))
      $fatal(1,"FAIL priority sequence yellow=%0d clearance=%0d priority=%0d",saw_yellow,saw_clearance,saw_priority);
    request=0;
    repeat(12) @(negedge clk);
    if (priority_granted) $fatal(1,"FAIL grant not revoked");
    $display("PASS conflicting-green invariant, yellow, all-red, priority and recovery");
    $finish;
  end
endmodule
