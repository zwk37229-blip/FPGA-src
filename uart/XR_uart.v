`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-22 20:58
//Module Name: XR_uart
//Description: 串口顶层，例化分频、三路收发与发送控制模块，WiFi口优先
//Revision：1.1.7
//Revision change ： wire 注释改为“来自/送往”的直白描述
//                   v1.1.5----小改动，显式声明 wrsig，补注释、统一缩进
//                   v1.1.6----小改动，wire 注释标注驱动/使用模块
//                   v1.1.7----小改动，wire 注释改为直白描述
//-------------------------------
module XR_uart(
	 input				sys_clk
	,input 				uart_a_rxd
	,output 			uart_a_txd
	,input 				uart_b_rxd
	,output 			uart_b_txd
	,input 				uart_c_rxd
	,output 			uart_c_txd
	,input 				sys_rst_n
	,output	[7:0]		rx_byte
	,output	[7:0]		rx_bit_cnt
	,output				uart_clk_16x
	,input	[3:0]		send_req
	,input	[23:0]		uplink_data	
	,input				init_done
);
	 
	 
/******************************************************
   net 
	以USB-TTL为主调试口，优先解析USB接口指令，其次解析uart0	
******************************************************/  
	 
wire 		[7:0] 		txdata;		//待发送数据（来自ctrl，送往TX/TX0/TX1）
wire		[7:0]		rxdata_u;	//调试口收到的数据（来自RX）
wire		[7:0]		rxdata_0;	//WiFi口收到的数据（来自RX0）
wire		[7:0]		rxdata_1;	//第3路收到的数据（来自RX1，未使用）
wire		[7:0]		cnt_u;		//调试口接收计数（来自RX）
wire		[7:0]		cnt_0;		//WiFi口接收计数（来自RX0）
wire		[7:0]		cnt_1;		//第3路接收计数（来自RX1，未使用）
wire 					rdsig;		//接收有效（送往ctrl）
wire					rdsig_u;	//调试口接收有效（来自RX）
wire					rdsig_0;	//WiFi口接收有效（来自RX0）
wire					rdsig_1;	//第3路接收有效（来自RX1，未使用）
wire					receive;	//WiFi口正在接收标志（来自RX0）
wire					wrsig;		//发送请求（来自ctrl，送往TX/TX0/TX1）

assign	rx_byte = receive ?	rxdata_0 : rxdata_u;	//WiFi口优先
assign	rx_bit_cnt = receive ?	cnt_0 : cnt_u;			//WiFi口优先
assign	rdsig = receive	? rdsig_0 : rdsig_u;	//WiFi口优先

/******************************************************
INSTANCE ./uart/XR_uart_clkdiv.v	 分频模块
******************************************************/  
XR_uart_clkdiv 	XR_uart_clkdiv_inst 
(
	.clk_sys				(sys_clk				),
	.rst_n					(sys_rst_n					),
	.clkout					(uart_clk_16x				)
);

/******************************************************
INSTANCE ./uart/XR_uart_RX.v	接收端（调试口）
******************************************************/   
XR_uart_RX 	XR_uart_RX_inst 
(
	.clk					(uart_clk_16x				),				
	.rx						(uart_a_rxd						),
	.rst_n					(sys_rst_n					),
	.rxdata					(rxdata_u				),
	.rdsig					(rdsig_u				),
	.cnt					(cnt_u					)		
);

/******************************************************
INSTANCE ./uart/XR_uart_TX.v	发送端（调试口）
******************************************************/ 
XR_uart_TX 	XR_uart_TX_inst 
(
	.clk					(uart_clk_16x				),			
	.rst_n					(sys_rst_n					),   //新增：给TX提供低复位
	.txdata					(txdata					),
	.wrsig					(wrsig					),
	.tx						(uart_a_txd						)
);
 
/******************************************************
INSTANCE ./uart/XR_uart_RX0.v	接收端（WiFi口）
	初始化完成后才接收，输出 receive 供仲裁
******************************************************/   
XR_uart_RX0 XR_uart_RX0_inst 
(
	.clk					(uart_clk_16x				),				
	.rx						(uart_b_rxd					),
	.rst_n					(sys_rst_n					),
	.rxdata					(rxdata_0				),
	.rdsig					(rdsig_0				),
	.cnt					(cnt_0					),
	.init_flag				(init_done				),
	.receive				(receive				)
 );
 
/******************************************************
INSTANCE ./uart/XR_uart_TX0.v	发送端（WiFi口）
	由 send_req[0] 门控
******************************************************/ 
XR_uart_TX0 XR_uart_TX0_inst 
(
	.clk					(uart_clk_16x				),			
	.rst_n					(sys_rst_n					),   //新增：给TX0提供低复位
	.txdata					(txdata					),
	.wrsig					(wrsig					),
	.tx						(uart_b_txd					),
	.send_flag				(send_req				)
);

/******************************************************
INSTANCE ./uart/XR_uart_RX1.v	接收端（第3路，输出未使用）
******************************************************/   
XR_uart_RX1 XR_uart_RX1_inst 
(
	.clk					(uart_clk_16x				),				
	.rx						(uart_c_rxd					),
	.rst_n					(sys_rst_n					),
	.rxdata					(rxdata_1				),
	.rdsig					(rdsig_1				),
	.cnt					(cnt_1					)
);
  
/******************************************************
INSTANCE ./uart/XR_uart_TX1.v	发送端（第3路，输出未使用）
******************************************************/ 
XR_uart_TX1 XR_uart_TX1_inst 
(
	.clk					(uart_clk_16x				),			
	.rst_n					(sys_rst_n					),   //新增：给TX1提供低复位
	.txdata					(txdata					),
	.wrsig					(wrsig					),
	.tx						(uart_c_txd					)
);
 
/******************************************************
INSTANCE ./uart/XR_uart_ctrl.v	发送控制
	周期性把 uplink_data 打包上传
******************************************************/  
XR_uart_ctrl XR_uart_ctrl_inst 
(
	.clk        			(uart_clk_16x				),                           
	.rst_n      			(sys_rst_n					),   //新增：给ctrl提供低复位
	.rdsig     				(rdsig					),              
	.wrsig  				(wrsig					),              
	.dataout   				(txdata					),
	.send_data				(uplink_data				)
);
 
endmodule
