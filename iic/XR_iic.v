`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-24 02:34
//Module Name: XR_iic
//Description: I2C 协议顶层封装，把 XR_iic_ctrl（业务时序）与 XR_iic_com（物理时序）接起来
//Revision：1.1.2
//Revision change ： v1.1.1----缩减多余空行（32 行 -> 3 行）；
//                   补注释说明 Start_Sig/Addr_Sig/WrData/RdData/Done_Sig 的用途
//                   v1.1.2----握手总线注释措辞更正为“下面 4 根在 net 区显式声明”；
//                   补充 Done_Sig 未显式声明（隐式 1 位 wire）的隐患说明
//-------------------------------
module XR_iic
(	 
	 input				sys_clk
	,input 				sys_rst_n
	,input	[1:0]		i2c_op
	,output				i2c_scl
	,inout				i2c_sda
	//,output	[7:0]		RdData
	,input	[63:0]	servo_cmd
	,output	[63:0]	servo_saved
);

/******************************************************
  net 
******************************************************/  
wire 	[1:0]		Start_Sig;
wire 	[7:0]		Addr_Sig;
wire 	[7:0]		WrData;
// ctrl 与 com 之间的握手总线（下面 5 根在 net 区显式声明）：
//   Start_Sig=2'b01 写 / 2'b10 读 / 2'b00 空闲；com 用 Done_Sig 回报一次事务完成
wire				Done_Sig;		//事务完成回报（原为隐式 1 位 wire，此处显式声明）
wire	[7:0]		RdData;
/******************************************************
INSTANCE ./iic/XR_iic_ctrl.v	
******************************************************/   
XR_iic_ctrl XR_iic_ctrl_inst (
		.clk_sys						(sys_clk			),
		.rst_n						(sys_rst_n			),
		.Start_Sig            	(Start_Sig		),//read or write command
		.Addr_Sig              	(Addr_Sig		),//eeprom words address
		.WrData                	(WrData			),//eeprom write data
		.RdData               	(RdData			),//eeprom read data
		.Done_Sig               (Done_Sig		),   //eeprom read/write finish
		.i2c_rw						(i2c_op			),
		.servo_temp					(servo_cmd		),
		.servo_rd					(servo_saved		)
 );
 
/******************************************************
INSTANCE ./iic/XR_iic_com.v	
******************************************************/   
XR_iic_com 		XR_iic_com_inst (
	   .clk_sys						(sys_clk			),
		.rst_n						(sys_rst_n			),
		.Start_Sig            	(Start_Sig		),//read or write command
		.Addr_Sig              	(Addr_Sig		),//eeprom words address
		.WrData                	(WrData			),//eeprom write data
		.RdData               	(RdData			),//eeprom read data
		.Done_Sig               (Done_Sig		),   //eeprom read/write finish
		.scl							(i2c_scl				),
		.sda							(i2c_sda				)
 );

endmodule