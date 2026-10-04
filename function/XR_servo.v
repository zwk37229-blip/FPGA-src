`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-23 12:35
//Module Name: XR_servo
//Description: 8 路舵机 PWM 输出驱动。0~180 度对应高电平 0.5~2.5ms，周期 20ms；
//             角度来源由 i2c_rw[1] 选择(EEPROM 读回值或串口值)。
//Revision：1.2.0
//Revision change ：v1.2.0----8 路独立 always 块合并为 generate 循环，
//                            常量参数化、内部信号改名、注释全部重写
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys      : 系统时钟 50MHz(周期 20ns)
// rst_n        : 异步复位，低电平有效
// servo_temp   : 8 路目标角度，每 8 位一路(来自串口)
// servo        : 8 路 PWM 输出
// i2c_rw       : 角度来源选择，bit[1]=1 时取 servo_rd，否则取 servo_temp
// servo_rd     : 从 EEPROM 读回的 8 路角度
// servo7_angle : 第 7 路角度折算为 0~179 度(供数码管与超声波模块)
//
//==================== 工作原理 ====================
// pwm_cnt 按 0~999_999 循环计数，一个周期 1_000_000 x 20ns = 20ms。
// 每路 PWM 在计数到 (999_991 + 通道号) 时置高(8 路各错开一拍启动)，
// 在计数到 (24_999 + 555 x 角度) 时置低，因此第 ch 路高电平宽度为
//   (25_008 + 555 x 角度 - ch) 个时钟：角度 0 时约 0.5ms，180 时约 2.5ms。
// 角度字节 181~255 仍按公式输出(超出舵机量程)。
//
module XR_servo
(
	 input						clk_sys
	,input						rst_n
	,input		[63:0]			servo_temp
	,output	reg	[7:0]			servo
	,input		[1:0]			i2c_rw
	,input		[63:0]			servo_rd
	,output		[7:0]			servo7_angle
);

//==================== 参数定义 ====================
localparam	P_PERIOD_CLKS		=	20'd999_999;		//周期计数上限(20ms)
localparam	P_PULSE_BASE		=	20'd24_999;			//0 度脉宽基数
localparam	P_PULSE_SLOPE		=	12'd555;			//每度增加 555 个时钟
localparam	P_SET_START			=	20'd999_991;		//置位起点(第 0 路)
localparam	P_CHANNELS			=	4'd8;				//舵机路数

//==================== 内部信号 ====================
reg		[19:0]		pwm_cnt;			//20ms 周期计数器
wire	[63:0]		angle_sel;			//数据源选择后的 8 路角度

assign	angle_sel	=	(i2c_rw[1] == 1'b1) ? servo_rd : servo_temp;

//==================== 20ms 周期计数 ====================
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		pwm_cnt		<=		20'd0;
	else if(pwm_cnt == P_PERIOD_CLKS)
		pwm_cnt		<=		20'd0;
	else
		pwm_cnt		<=		pwm_cnt + 20'd1;
end

//==================== 8 路 PWM 输出 ====================
// 每路独立比较: 计到置位点拉高, 计到清零点拉低, 其余拍保持
genvar		gv_ch;
generate
	for (gv_ch = 0; gv_ch < P_CHANNELS; gv_ch = gv_ch + 1)
	begin : g_pwm_ch
		always @(posedge clk_sys or negedge rst_n)
		begin
			if(!rst_n)
				servo[gv_ch]	<=		1'b0;
			else if(pwm_cnt == (P_SET_START + gv_ch))
				servo[gv_ch]	<=		1'b1;
			else if(pwm_cnt == (angle_sel[gv_ch*8 +: 8] * P_PULSE_SLOPE + P_PULSE_BASE))
				servo[gv_ch]	<=		1'b0;
		end
	end
endgenerate

//==================== 第 7 路角度折算 ====================
// 角度字节 x 折算为 0~179 度: x*180/256 == x*45/64，右移实现
assign	servo7_angle	=	(angle_sel[55:48] * 45) >> 6;

endmodule
