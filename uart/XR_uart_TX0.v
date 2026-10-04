`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-22 19:01
//Module Name: XR_uart_TX0
//Description: 串口发送（第2路），每位16个时钟，起始位+8位数据+停止位，152个时钟完成一帧；由 send_flag[0] 门控
//Revision：1.1.1
//Revision change ： 删除未用的校验累加逻辑，合并冗余分支并参数化发送时刻，idle 更名 busy，补充低电平复位
//                   v1.1.1----小改动，删除 presult/paritymode，合并 case 分支，参数化发送时刻，新增 rst_n 复位
//-------------------------------
module XR_uart_TX0
(
			 input						clk
			,input						rst_n			//复位脚电平，低复位
			,input 			[7:0]		txdata      //要发送的数据（字节）
			,input						wrsig		//"发这个字节"的请求（上升沿有效）
			,output	reg				     tx
			,input			[3:0]		send_flag   //门控
);

/********************************************************
 parameter
********************************************************/
localparam TX_START = 8'd0;    //起始位开始时刻
localparam TX_BIT0  = 8'd16;   //第1个数据位时刻
localparam TX_BIT1  = 8'd32;   //第2个数据位时刻
localparam TX_BIT2  = 8'd48;   //第3个数据位时刻
localparam TX_BIT3  = 8'd64;   //第4个数据位时刻
localparam TX_BIT4  = 8'd80;   //第5个数据位时刻
localparam TX_BIT5  = 8'd96;   //第6个数据位时刻
localparam TX_BIT6  = 8'd112;  //第7个数据位时刻
localparam TX_BIT7  = 8'd128;  //第8个数据位时刻
localparam TX_STOP  = 8'd144;  //停止位时刻
localparam TX_END   = 8'd160;  //一帧结束时刻

/******************************************************
   register 
******************************************************/  
reg 						busy;           //发送忙标志：1=正在发送，0=线路空闲（原 idle）
reg 						send_en;        //发送进行中标志（原 send）
reg 						wrsigbuf;       //wrsig 打一拍寄存，用于上升沿检测
reg		 				wrsigrise;      //wrsig 的上升沿脉冲
reg			[7:0]		cnt;            //发送位计数

/******************************************************
   检测发送命令是否有效，判断wrsig的上升沿 
******************************************************/ 
always @(posedge clk)
begin
   wrsigbuf 			<= 			wrsig;
   wrsigrise 			<= 			(~wrsigbuf) & wrsig;
end

/******************************************************
   发送启动/结束控制：检测到请求且线路空闲时启动，一帧结束清零
******************************************************/ 
always @(posedge clk)
begin
  if (wrsigrise && (~busy) && send_flag[0])  //当发送命令有效、线路空闲且 send_flag[0] 使能时，启动新的数据发送进程
     send_en <= 1'b1;
  else if(cnt == TX_END)      //一帧数据发送结束
     send_en <= 1'b0;
end

/******************************************************
   发送主进程：使用152个时钟发送一个数据（起始位、8位数据、停止位）
   每位占用16个时钟，低电平复位
******************************************************/ 
always @(posedge clk or negedge rst_n)
begin
  if(!rst_n)                  //复位：线路保持空闲高电平，计数清零
  begin
    tx   <= 1'b1;
    cnt  <= 8'd0;
    busy <= 1'b0;
  end
  else if(send_en == 1'b1) begin
    cnt <= cnt + 8'd1;        //计数统一自增，简化各分支
    if(cnt != TX_END)
      busy <= 1'b1;           //发送期间置忙，末拍例外以便及时释放
    case(cnt)
    TX_START: tx <= 1'b0;         //起始位，拉低
    TX_BIT0:  tx <= txdata[0];    //发送数据位bit0
    TX_BIT1:  tx <= txdata[1];    //发送数据位bit1
    TX_BIT2:  tx <= txdata[2];    //发送数据位bit2
    TX_BIT3:  tx <= txdata[3];    //发送数据位bit3
    TX_BIT4:  tx <= txdata[4];    //发送数据位bit4
    TX_BIT5:  tx <= txdata[5];    //发送数据位bit5
    TX_BIT6:  tx <= txdata[6];    //发送数据位bit6
    TX_BIT7:  tx <= txdata[7];    //发送数据位bit7
    TX_STOP:  tx <= 1'b1;         //停止位，拉高
    TX_END:   begin tx <= 1'b1; busy <= 1'b0; end  //一帧结束，释放忙标志
    default: ;
    endcase
  end
  else begin
    tx   <= 1'b1;
    cnt  <= 8'd0;
    busy <= 1'b0;
  end
end


endmodule
