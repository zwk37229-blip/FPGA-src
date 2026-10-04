`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-22 15:38
//Module Name: XR_uart_RX0
//Description: 串口接收（WiFi口），每位取中点采样，起始位+8位数据+停止位共10位，约152个时钟完成一帧；输出 receive 供顶层做 WiFi 口优先仲裁
//Revision：1.1.1
//Revision change ： 删除未用的校验累加逻辑，合并冗余分支并参数化采样点，idle 更名 busy
//                   v1.1.1----小改动，删除 presult/paritymode，合并 case 分支，参数化采样点
//-------------------------------
module XR_uart_RX0
(
			 input						clk			//uart采样时钟
			,input						rx				//rx信号线输入电平
			,input						rst_n			//复位脚电平，低复位
			,output	reg	[7:0]		rxdata		//一个字节接受数据输出
			,output	reg				rdsig			//接受数据有效，高代表接受一个字节数据
			,output	reg	[7:0]		cnt
			,input						init_flag
			,output  reg				receive     //输出，给 XR_uart.v 做"WiFi 口优先"的仲裁
);

/********************************************************
 parameter
********************************************************/
localparam SMP_B0   = 8'd24;    //第1个数据bit的中点采样时刻
localparam SMP_B1   = 8'd40;
localparam SMP_B2   = 8'd56;
localparam SMP_B3   = 8'd72;
localparam SMP_B4   = 8'd88;
localparam SMP_B5   = 8'd104;
localparam SMP_B6   = 8'd120;
localparam SMP_B7   = 8'd136;   //第8个数据bit的中点采样时刻
localparam SMP_STOP = 8'd144;   //停止位时刻，拉高数据有效
localparam RX_END   = 8'd152;   //一帧结束，清 receive

/******************************************************
   register 
******************************************************/  
reg 						rxbuf;
reg						rxfall;
reg						busy;           //接收忙标志：1=正在接收，0=线路空闲（原 idle）

/******************************************************
   检测RX下降沿(空闲时为高电平) 
******************************************************/ 
always @(posedge clk)   
begin
  rxbuf 			<=				rx;
  rxfall 		<= 			rxbuf & (~rx);
end

/******************************************************
   接收状态标志--receive 1：开始接收 0：停止接收
******************************************************/ 
always @(posedge clk)
begin
  if (rxfall && (~busy) && init_flag)  //初始化完成之后，检测到线路的下降沿并且原先线路为空闲，启动接收数据进程
		receive			<=			1'b1;      //开始接收数据
		
  else if(cnt == RX_END)
		receive 			<= 		1'b0;
end

/******************************************************
   接收主进程：每位16个时钟，在每位中点采样
   起始位、8位数据、停止位共10位
******************************************************/ 
always @(posedge clk or negedge rst_n)
begin
	if(!rst_n)
	begin
		rxdata		<=			8'hFF;
		rdsig 		<= 		1'b0;
		cnt 			<= 		8'd0;
		busy 			<= 		1'b0;
	end
	else if(receive == 1'b1)
	begin
		busy 			<= 		1'b1;
		cnt 			<= 		cnt + 8'd1;
		case (cnt)
		SMP_B0:   rxdata[0] <= rx;
		SMP_B1:   rxdata[1] <= rx;
		SMP_B2:   rxdata[2] <= rx;
		SMP_B3:   rxdata[3] <= rx;
		SMP_B4:   rxdata[4] <= rx;
		SMP_B5:   rxdata[5] <= rx;
		SMP_B6:   rxdata[6] <= rx;
		SMP_B7:   rxdata[7] <= rx;
		SMP_STOP: rdsig 	<= 		1'b1;
		default: ;
		endcase
	end
	else
	begin
		cnt 			<= 		8'd0;
		busy 			<= 		1'b0;
		rdsig 		<= 		1'b0;
	end
end//always


endmodule
