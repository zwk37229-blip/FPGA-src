`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 20:49
//Module Name: XR_uart_ctrl
//Description: 串口发送控制器，周期性把 send_data 打包为 FF-XX-XX-XX-FF 上传，接收时让出总线
//Revision：1.2.3
//Revision change ： v1.2.3----上传间隔 3.4s→100ms（20'h7FFFF→20'h3BEC），
//                              协议与其余逻辑不变
//                   v1.2.2----用 case 取代 send_reg[] 数组，触发时锁存 send_data 快照
//                   v1.2.1----新增 rst_n 低复位，上传间隔参数化
//                   v1.2.0----删除 store[] 问候串和 data_sel 透传逻辑，精简为遥测上传
//-------------------------------
module XR_uart_ctrl
(
    input       			clk
	,input					rst_n				//复位脚电平，低复位
	,input       			rdsig                //串口接收数据有效信号
	,output   	     		wrsig                //串口发送指示信号
	,output			[7:0]	dataout              //串口发送数据
	,input			[23:0]	send_data	
);

/********************************************************
 parameter
********************************************************/
localparam ST_IDLE  = 3'b000;   //空闲，等待上传触发
localparam ST_SEND  = 3'b001;   //逐字节发送数据包
localparam ST_DONE  = 3'b010;   //一包发送完成

localparam PKT_LAST    = 3'd4;      //数据包最后一个字节的索引
localparam BYTE_WAIT   = 8'd254;    //一个字节发送所需等待拍数（大于168）
localparam SEND_INTERVAL = 20'h3BEC; //两次上传之间的间隔拍数(15340@153.4kHz≈100ms)

/******************************************************
   register 
******************************************************/  
reg 	[19:0] 		uart_wait;                      //发送间隔计时
reg 	[7:0] 		uart_cnt;                       //字节发送计时
reg 				rx_data_valid;                  //一个发送数据包有效信号脉冲
reg 	[2:0] 		uart_stat;                      //发送状态机
reg 	[2:0] 		k;                              //当前发送到第几个字节
reg 	[7:0] 		dataout_reg;
reg 				wrsig_reg;
reg		[23:0]		send_snap;                      //触发时刻的 send_data 快照

assign dataout = dataout_reg;
assign wrsig   = wrsig_reg;

/******************************************************
  串口发送控制，每隔一段时间产生一个发送数据包的命令
  调整 SEND_INTERVAL 可改变上传间隔
******************************************************/ 
always @(negedge clk or negedge rst_n)
begin
  if(!rst_n)                    //复位：计时清零，不产生触发
  begin
		uart_wait 			<= 			20'd0;
		rx_data_valid 		<=			1'b0;
  end
  else if(rdsig == 1'b1) begin
		uart_wait 			<= 			0;
		rx_data_valid 		<=			1'b0;
  end
  else begin
    if (uart_wait == SEND_INTERVAL) begin
		uart_wait 			<= 			0;
		rx_data_valid 		<=			1'b1;
    end		
	 else begin
		uart_wait 			<= 			uart_wait+1'b1;
		rx_data_valid 		<=			1'b0;
	 end
  end
end 

/******************************************************
  发送状态机：依次发送数据包 FF + send_snap[23:0] + FF
  触发时锁存 send_data，保证一包数据来自同一时刻
******************************************************/
always @(posedge clk or negedge rst_n)
begin
	if(!rst_n)                    //复位：回到空闲
	begin
		uart_cnt 			<= 			0;
		uart_stat 			<= 			ST_IDLE; 
		k					<=			0;
		wrsig_reg 			<= 			1'b0;
		dataout_reg 		<= 			8'd0;
		send_snap 			<= 			24'd0;
	end
	else if(rdsig == 1'b1) 
	begin
		uart_cnt 			<= 			0;
		uart_stat 			<= 			ST_IDLE; 
		k					<=			0;
		wrsig_reg 			<= 			1'b0;
	end
	else begin
		case(uart_stat)
		ST_IDLE:
		begin
			if (rx_data_valid == 1'b1)
			begin
				send_snap <= send_data;     //触发时刻锁存整个数据
				uart_stat <= ST_SEND;
			end
		end
		ST_SEND:
		begin
			if(uart_cnt == 0)
			begin
				case(k)                 //按索引选择当前要发送的字节
				3'd0: dataout_reg <= 8'hFF;                  //包头
				3'd1: dataout_reg <= send_snap[23:16];       //数据高字节
				3'd2: dataout_reg <= send_snap[15:8];        //数据中字节
				3'd3: dataout_reg <= send_snap[7:0];         //数据低字节
				3'd4: dataout_reg <= 8'hFF;                  //包尾
				default: dataout_reg <= 8'hFF;
				endcase
				uart_cnt    <= uart_cnt + 1'b1;
				wrsig_reg   <= 1'b1;            //发送使能脉冲
			end
			else if(uart_cnt == BYTE_WAIT)  //等待一个字节发送完成
			begin
				uart_cnt  <= 0;
				wrsig_reg <= 1'b0;
				if(k == PKT_LAST) begin
					uart_stat <= ST_DONE;
					k         <= 0;
				end
				else begin
					k <= k + 1'b1;          //发送下一个字节
				end
			end
			else
			begin
				uart_cnt  <= uart_cnt + 1'b1;
				wrsig_reg <= 1'b0;
			end
		end
		ST_DONE:
		begin
			uart_stat <= ST_IDLE;
		end
		default: uart_stat <= ST_IDLE;
		endcase
	end
end

endmodule
