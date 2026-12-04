`timescale 1ns/1ps
module tb_uart;
 reg clk=0; always #5 clk=~clk;
 reg rst_n=0, rx=1;
 wire tx,command;
 wire [5:0] origin,dest; wire [447:0] weights;
 localparam DIV=16;
 uart_link #(.DIV(DIV),.PERIOD(100)) dut(.clk(clk),.rst_n(rst_n),.rx(rx),.tx(tx),.telemetry(704'h1234),.command(command),.origin(origin),.dest(dest),.weights(weights));
 task send_byte(input [7:0] b);
 integer i;
 begin
  @(negedge clk);rx=0;repeat(DIV) @(negedge clk);
  for(i=0;i<8;i=i+1) begin rx=b[i];repeat(DIV) @(negedge clk);end
  rx=1;repeat(DIV) @(negedge clk);
 end endtask
 task receive_byte(output [7:0] b);
 integer i;
 begin
  @(negedge tx);repeat(DIV+DIV/2) @(posedge clk);
  for(i=0;i<8;i=i+1) begin b[i]=tx;repeat(DIV) @(posedge clk);end
  if(tx!==1) $fatal(1,"Bad stop bit");
 end endtask
 reg [7:0] b; integer j; reg got=0;
 always @(posedge clk) if(command) got<=1;
 initial begin
  repeat(4) @(negedge clk);rst_n=1;
  fork
   begin send_byte(8'hC0);send_byte(2);send_byte(63);for(integer k=0;k<112;k=k+1) send_byte(k%16);
    repeat(4) @(negedge clk);
    if(!got || origin!=2 || dest!=63 || weights[3:0]!=0 || weights[7:4]!=1 || weights[447:444]!=15) $fatal(1,"Bad command");end
   begin receive_byte(b);if(b!=8'hA6) $fatal(1,"Bad header 1");
    receive_byte(b);if(b!=8'h5A) $fatal(1,"Bad header 2");
    receive_byte(b);if(b!=8'h34) $fatal(1,"Bad payload 1");
    receive_byte(b);if(b!=8'h12) $fatal(1,"Bad payload 2");
    for(j=0;j<86;j=j+1) begin receive_byte(b);if(b!=0) $fatal(1,"Bad padding");end
   end
  join
  $display("PASS UART command and telemetry");$finish;
 end
 initial begin #1000000;$fatal(1,"Timeout UART");end
endmodule
