// 8N1 UART, 50 MHz default, 9600 baud. Simulation-only city telemetry.
module uart_link #(parameter DIV=5208, PERIOD=5000000)(
 input clk,rst_n,rx, output reg tx,
 input [703:0] telemetry, output reg command,
 output reg [5:0] origin,dest, output reg [447:0] weights);
 reg r1,r2; reg [3:0] rb; reg [31:0] rc; reg [7:0] rd;
 reg [6:0] pos; reg [5:0] o,d; reg [447:0] staging;
 reg [31:0] tc, timer; reg [3:0] tb; reg [9:0] sh;
 reg [6:0] idx; reg sending; reg [703:0] snap; reg [7:0] b;
 always @* begin
   case(idx) 0:b=8'hA6; 1:b=8'h5A; default:b=snap[7:0]; endcase
 end
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n) begin r1<=1;r2<=1;rb<=0;rc<=0;rd<=0;pos<=0;o<=0;d<=0;staging<={112{4'd1}};origin<=0;dest<=63;weights<={112{4'd1}};command<=0; end
  else begin
   r1<=rx;r2<=r1;command<=0;
   if(rb==0) begin if(!r2) begin rb<=1;rc<=DIV/2-1;end end
   else if(rc!=0) rc<=rc-1;
   else begin
    rc<=DIV-1;
    if(rb==1) begin if(!r2) rb<=2; else rb<=0; end
    else if(rb<=9) begin rd<={r2,rd[7:1]};rb<=rb+1;end
    else begin
     rb<=0;
     if(!r2) pos<=0;
     else if(rd==8'hC0) pos<=1;
     else if(rd<64 && pos!=0) begin
      if(pos==1) begin o<=rd[5:0];pos<=2;end
      else if(pos==2) begin d<=rd[5:0];pos<=3;end
      else if(rd<16) begin
        staging[(pos-3)*4+:4]<=rd[3:0];
        if(pos==114) begin weights<={rd[3:0],staging[443:0]};origin<=o;dest<=d;command<=1;pos<=0;end
        else pos<=pos+1;
      end else pos<=0;
     end else pos<=0;
    end
   end
  end
 end
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n) begin tx<=1;tc<=0;timer<=0;tb<=0;sh<=10'h3ff;idx<=0;sending<=0;snap<=0;end
  else begin
   if(!sending) begin
    if(timer>=PERIOD-1) begin timer<=0;snap<=telemetry;idx<=0;sending<=1;end
    else timer<=timer+1;
   end else if(tb==0) begin
    sh<={1'b1,b,1'b0};tx<=0;tb<=1;tc<=DIV-1;
   end else if(tc!=0) tc<=tc-1;
    else if(tb==10) begin
     // Hold the UART stop bit high for one complete bit period.
     tx<=1;tb<=11;tc<=DIV-1;
    end else if(tb==11) begin
     tb<=0;
    if(idx==89) sending<=0;
    else begin idx<=idx+1; if(idx>=2) snap<=snap>>8;end
   end else begin tx<=sh[1];sh<={1'b1,sh[9:1]};tb<=tb+1;tc<=DIV-1;end
  end
 end
endmodule
