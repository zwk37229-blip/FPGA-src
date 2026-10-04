`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-22 14:32
//Module Name: XR_uart_clkdiv
//Description: 对系统时钟做常数分频，产生波特率采样时钟
//Revision：1.1.1
//Revision change ： 参数化分频常数，拆分计数与输出时钟逻辑，功能不变
//                   v1.1.1----小改动，参数化分频常数并拆分计数与输出时钟逻辑
//-------------------------------
module XR_uart_clkdiv
(
	 input 						clk_sys			//系统时钟	
	,input						rst_n           //低位复位
	,output	reg				clkout			//采样时钟输出
);




/********************************************************
 parameter
********************************************************/
parameter CNT_MAX  = 9'd325;   //分频周期减1：50MHz/326 = 153.4kHz
parameter CNT_HALF = 9'd162;   //半周期翻转点，保证50%占空比

/******************************************************
   register 
******************************************************/  

reg [8:0] cnt;

/******************************************************
分频计数器：0 ~ CNT_MAX 循环计数
******************************************************/ 
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		cnt 		<= 		9'd0;
	else if(cnt == CNT_MAX)
		cnt 		<= 		9'd0;
	else
		cnt 		<= 		cnt + 9'd1;
end//always

/******************************************************
输出时钟：计到 CNT_HALF 拉高，计到 CNT_MAX 拉低
高 163 拍、低 163 拍 -> 50% 占空比
******************************************************/ 
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		clkout 		<= 		1'b0;
	else if(cnt == CNT_HALF)
		clkout 		<= 		1'b1;
	else if(cnt == CNT_MAX)
		clkout 		<= 		1'b0;
end//always
endmodule
