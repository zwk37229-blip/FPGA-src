`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-09-24 23:54
//Module Name: XR_motor_led_process
//Description: 控制模式选择器。按 ctrl_mode 从 6 路电机指令中选一路寄存输出给
//             电机/LED：0000 手动（串口）、0001 手势、0010 红外巡线、
//             0011 红外避障、0100 超声波避障、0111 超声波摇头避障。
//             未列出的模式保持上一拍输出（原设计如此，有意为之）；
//             motor_Follow_Track 为预留端口，本模块未使用；
//             异步复位输出清零，其余情况在时钟上升沿更新。
//Revision：1.2.0
//Revision change：v1.2.0----组合选择与寄存输出拆分为两级；
//                            模式编码 localparam 参数化并语义命名；
//                            内部信号改名、模板头替换、注释全部重写
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys              系统时钟 50MHz
// rst_n                异步复位，低电平有效
// motor_led            选出的电机指令（同时送电机与 LED）
// ctrl_mode            控制模式选择
// motor_ctrl           手动控制电机（串口直接给）
// motor_Follow_Track   跟随模式（预留，本模块未使用）
// motor_Follow_Line    红外巡线算出的电机码
// motor_Avoiding       红外避障算出的电机码
// motor_AvoidByRadar   超声波避障算出的电机码
// motor_Wave_Avoidance 超声波摇头避障（走迷宫）算出的电机码
// hand_data            手势控制数据
//====================================================
module XR_motor_led_process
(
	 input							clk_sys
	,input							rst_n
    ,output			[3:0]			motor_led					//电机及LED输出
	,input			[3:0]			ctrl_mode					//控制模式选择
	,input			[3:0]			motor_ctrl					//手动控制电机（串口直给）
	,input			[3:0]			motor_Follow_Track			//跟随模式（预留，未使用）
	,input			[3:0]			motor_Follow_Line			//红外巡线电机码
	,input			[3:0]			motor_Avoiding				//红外避障电机码
	,input			[3:0]			motor_AvoidByRadar			//超声波避障电机码
	,input			[3:0]			motor_Wave_Avoidance		//超声波摇头避障电机码
	,input 			[3:0] 			hand_data 					//手势控制数据
);

//---- 控制模式编码（与上层模块的约定，逐位与原设计一致）----
localparam	P_MODE_MANUAL	= 4'b0000;		//手动（串口）
localparam	P_MODE_GESTURE	= 4'b0001;		//手势
localparam	P_MODE_LINE		= 4'b0010;		//红外巡线
localparam	P_MODE_IR_AVOID	= 4'b0011;		//红外避障
localparam	P_MODE_RADAR	= 4'b0100;		//超声波避障
localparam	P_MODE_WAVE		= 4'b0111;		//超声波摇头避障

reg		[3:0]		mode_sel_out;				//输出寄存器
reg		[3:0]		mode_sel_next;				//组合选择出的次态

assign motor_led = mode_sel_out;

//---- 组合选择：按 ctrl_mode 挑一路电机码，未列出的模式保持旧值 ----
always @(*)
begin
	case(ctrl_mode)
		P_MODE_MANUAL	:	mode_sel_next = motor_ctrl;				//手动：串口直给
		P_MODE_GESTURE	:	mode_sel_next = hand_data;				//手势：传感器数据
		P_MODE_LINE		:	mode_sel_next = motor_Follow_Line;		//巡线：红外电机码
		P_MODE_IR_AVOID	:	mode_sel_next = motor_Avoiding;			//避障：红外电机码
		P_MODE_RADAR	:	mode_sel_next = motor_AvoidByRadar;		//避障：超声波电机码
		P_MODE_WAVE		:	mode_sel_next = motor_Wave_Avoidance;	//摇头避障：走迷宫
		default			:	mode_sel_next = mode_sel_out;			//其余模式：保持原输出
	endcase
end

//---- 寄存输出：异步复位清零，时钟上升沿采样次态 ----
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		mode_sel_out	<=	4'b0000;
	else
		mode_sel_out	<=	mode_sel_next;
end

endmodule
