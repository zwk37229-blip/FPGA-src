`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 15:33
// Module Name: XR_uart_rx_core
// Revision: 1.1.0

// 单时钟8N1接收器：clk始终是50MHz，tick只决定什么时候采样，不作时钟。
// 外部rx先经过两级同步；发现起始低电平后，在半位处确认起始位，
// 后续每16个tick采样一个数据位，停止位必须为1才发出valid单拍。
// 上电/复位后要求连续10位高电平才重新武装，丢弃复位截断的物理字节。
// 短起始毛刺、错误停止位产生error，不向帧组装器提交字节。
module XR_uart_rx_core(input clk,input rst_n,input tick,input rx,
    output reg [7:0] data,output reg valid,output reg error,output wire busy);
reg [1:0] rx_sync;
reg [2:0] state,bit_idx;
reg [3:0] phase;
reg [7:0] shift,idle_ticks;
localparam ARM=0,IDLE=1,START=2,DATA=3,STOP=4,REARM=5;
assign busy=(state==START)||(state==DATA)||(state==STOP);
always @(posedge clk or negedge rst_n)begin
 if(!rst_n)rx_sync<=2'b11;
 else rx_sync<={rx_sync[0],rx};
end
always @(posedge clk or negedge rst_n)begin
 if(!rst_n)begin state<=ARM;bit_idx<=0;phase<=0;shift<=0;data<=0;
  valid<=0;error<=0;idle_ticks<=0;end
 else begin
  valid<=0;error<=0;
  // IDLE的起始检测使用系统时钟，不能等待tick才发现输入边沿。
  if(state==IDLE && !rx_sync[1])begin state<=START;phase<=0;end
  else if(tick)case(state)
   ARM,REARM:begin
    if(!rx_sync[1])idle_ticks<=0;
    else if((state==ARM && idle_ticks==159)||(state==REARM && idle_ticks==15))begin
     state<=IDLE;idle_ticks<=0;end
    else idle_ticks<=idle_ticks+1'b1;
   end
   START:if(phase==7)begin
    phase<=0;
    if(!rx_sync[1])begin state<=DATA;bit_idx<=0;end
    else begin state<=REARM;idle_ticks<=0;error<=1;end
   end else phase<=phase+1'b1;
   DATA:if(phase==15)begin
    phase<=0;shift[bit_idx]<=rx_sync[1];
    if(bit_idx==7)state<=STOP;else bit_idx<=bit_idx+1'b1;
   end else phase<=phase+1'b1;
   STOP:if(phase==15)begin
    phase<=0;
    if(rx_sync[1])begin data<=shift;valid<=1;state<=IDLE;end
    else begin error<=1;state<=REARM;idle_ticks<=0;end
   end else phase<=phase+1'b1;
   default:begin end
  endcase
 end
end
endmodule
