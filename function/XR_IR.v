`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-07 19:32
//Module Name: XR_IR
//Description: 红外传感器数据处理模块。根据 3 路红外反射信号同时生成两套电机
//             控制输出：避障模式 motor_Avoiding（中间传感器判定前进/停车）、
//             循迹模式 motor_Follow_Line（左右传感器判定直行/转向）。
//Revision：1.3.0
//Revision change：v1.3.0----循迹直行统一1010前进码，避免输出0101后退码；
//                   v1.2.0----两个独立 always 块合并为一个；
//                            电机指令码 localparam 参数化并语义命名；
//                            端口区乱码注释清理重写
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys           : 系统时钟 50MHz
// rst_n             : 异步复位，低电平有效
// motor_Follow_Line : 循迹模式电机输出
// motor_Avoiding    : 避障模式电机输出
// IR                : 3 路红外传感器输入
//                     IR[0]=中间、IR[1]=左边、IR[2]=右边；高电平为有反射
//
//==================== 工作原理 ====================
// 两套输出各自独立、同步更新，均在一个时钟内完成。
// 避障模式：只看中间传感器 IR[0]。无反射(低电平)说明前方有障碍，停车；
//           有反射(高电平)则前进(1010)。
// 循迹模式：只看左右传感器 IR[2:1]（低电平为压住黑线）：
//           右压线 -> 左转(0110)；左压线 -> 右转(1001)；
//           两侧都压线 -> 直行(1010)；都未压线 -> 停车(0000)。
//
module XR_IR
(
	 input						clk_sys
	,input						rst_n
	,output	reg	[3:0]			motor_Follow_Line		//循迹模式
	,output	reg	[3:0]			motor_Avoiding			//避障模式
	,input		[2:0]			IR
);

//==================== 参数定义 ====================
//---- 电机指令码 ----
localparam	P_STOP			=	4'b0000;	//停车
localparam	P_FWD			=	4'b1010;	//前进(避障模式)
localparam	P_LINE_GO		=	4'b1010;	//循迹直行(两侧压线)
localparam	P_LINE_TURN_L	=	4'b0110;	//循迹左转(右压线)
localparam	P_LINE_TURN_R	=	4'b1001;	//循迹右转(左压线)
//---- 左右传感器状态编码 IR[2:1] ----
localparam	P_LINE_BOTH		=	2'b00;		//两侧都压线
localparam	P_LINE_R_ON		=	2'b01;		//仅右侧压线
localparam	P_LINE_L_ON		=	2'b10;		//仅左侧压线
localparam	P_LINE_NONE		=	2'b11;		//都未压线

//==================== 内部信号 ====================
wire	[1:0]		line_sensor;			//左右传感器状态(IR[2:1])

assign	line_sensor	=	IR[2:1];

//==================== 电机控制输出 ====================
// 避障与循迹两套逻辑独立，同一时钟沿同步更新
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		motor_Avoiding		<=		P_STOP;
		motor_Follow_Line	<=		P_STOP;
	end
	else
	begin
		//---- 避障模式: 中间传感器无反射(前方有障碍)则停车, 否则前进 ----
		if(!IR[0])
			motor_Avoiding	<=		P_STOP;
		else
			motor_Avoiding	<=		P_FWD;

		//---- 循迹模式: 按左右压线情况选择直行/转向/停车 ----
		case(line_sensor)
			P_LINE_BOTH		:	motor_Follow_Line	<=	P_LINE_GO;		//两侧压线: 直行
			P_LINE_R_ON		:	motor_Follow_Line	<=	P_LINE_TURN_L;	//右压线: 左转
			P_LINE_L_ON		:	motor_Follow_Line	<=	P_LINE_TURN_R;	//左压线: 右转
			P_LINE_NONE		:	motor_Follow_Line	<=	P_STOP;			//都未压线: 停车
		endcase
	end
end

endmodule
