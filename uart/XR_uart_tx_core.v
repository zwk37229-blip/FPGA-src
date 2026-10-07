`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 15:33
// Module Name: XR_uart_tx_core
// Revision: 1.1.0

// 8N1发送器，所有寄存器只用clk。valid&&ready在系统时钟边沿接收字节。
// 字节先进入pending快照，再在下一个tick启动，确保每一位恰好16个tick。
// busy期间ready为0；调用者必须等待握手，不能覆盖正在发送的数据。
module XR_uart_tx_core(input clk,input rst_n,input tick,input [7:0] data,
 input valid,output wire ready,output reg tx,output reg busy);
reg pending;
reg [9:0] bits;
reg [3:0] phase,index;
assign ready=!busy && !pending;
always @(posedge clk or negedge rst_n)begin
 if(!rst_n)begin tx<=1;busy<=0;pending<=0;bits<=10'h3ff;phase<=0;index<=0;end
 else begin
  if(valid && ready)begin bits<={1'b1,data,1'b0};pending<=1;end
  if(tick)begin
   if(pending && !busy)begin pending<=0;busy<=1;tx<=0;phase<=0;index<=0;end
   else if(busy)begin
    if(phase==15)begin
     phase<=0;
     if(index==9)begin tx<=1;busy<=0;end
     else begin index<=index+1'b1;tx<=bits[index+1'b1];end
    end else phase<=phase+1'b1;
   end
  end
 end
end
endmodule
