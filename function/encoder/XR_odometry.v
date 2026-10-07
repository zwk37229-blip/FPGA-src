`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 23:40
//Module Name: XR_odometry
//Description: 编码器航迹推算模块（阶段 1 编码器闭环）。每个测速窗口节拍
//             (window_end, 100Hz)按左右轮净脉冲更新一次位姿：
//             里程增量 ddist = (dl + dr)/2，其中 dl/dr 为左右轮行程
// dtheta (turns, Q16) = (dr - dl) * round(2^24 / (2*pi*wheelbase_mm)) >> 24
//             (圈, Q16, 自然按模 1 回绕)；位置按中点航向
//             theta_mid = theta + dtheta/2 更新：
//             dx = ddist*cos(theta_mid), dy = ddist*sin(theta_mid)。
//             cos/sin 由 1024 项 Q15 余弦表查表得到（sin 用索引减
//             256 回绕），表文件 odom_cos_lut.mem 与工程同根目录、
//             需加入 Gowin 工程（$readmemh 初始化）。全部换算常数为
//             参数化常量，待上车标定(见 src/电机优化修改记录.md 阶段 1)。
//Revision：1.1.0
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys     : 系统时钟 50MHz（周期 20ns）
// rst_n       : 异步复位，低电平有效
// ticks_l     : 左轮上一个测速窗口的净脉冲数（带符号，来自 XR_quad_decoder）
// ticks_r     : 右轮上一个测速窗口的净脉冲数（带符号）
// window_end  : 测速窗口节拍（高 1 拍，此时 ticks_l/r 有效）
// pos_x       : 车体 x 坐标（mm, Q16, 带符号，x 前向，y 左向）
// pos_y       : 车体 y 坐标（mm, Q16, 带符号）
// pos_theta   : 航向角（圈, Q16, 无符号自然回绕，逆时针为正）
//
module XR_odometry
(
	 input					clk_sys
	,input					rst_n
	,input signed	[15:0]	ticks_l
	,input signed	[15:0]	ticks_r
	,input					window_end
	,output reg signed [31:0]	pos_x
	,output reg signed [31:0]	pos_y
	,output reg		[15:0]	pos_theta
);

//==================== 参数化常量（待上车标定） ====================
//假设：轮径 65mm、编码器 13 线、减速比 30:1 ->
//每圈脉冲 = 4*13*30 = 1560，轮周长 = pi*65 = 204.2mm，
//每脉冲行程 = 204.2/1560 = 0.1309mm -> Q16 约 8580
localparam signed [31:0]	P_MM_PER_TICK_Q16	=	32'sd8580;
// dtheta (turns, Q16) = (dr - dl) * round(2^24 / (2*pi*wheelbase_mm)) >> 24
localparam	[8:0]			P_WHEELBASE_MM		=	9'd170;
localparam signed [23:0]	P_TURNS_GAIN		=	24'sd15707;
localparam	[4:0]			P_TURNS_SHIFT		=	5'd24;

//==================== 左右轮行程（组合逻辑） ====================
wire signed [31:0]	dl		=	ticks_l * P_MM_PER_TICK_Q16;	//mm, Q16
wire signed [31:0]	dr		=	ticks_r * P_MM_PER_TICK_Q16;
wire signed [31:0]	ddist	=	(dl + dr) >>> 1;				//里程增量, 算术右移 1 位
wire signed [31:0]	drdl	=	dr - dl;						//差速(右-左), 决定航向增量

//==================== 航向增量（组合逻辑） ====================
wire signed [55:0]	dtheta_raw	=	drdl * P_TURNS_GAIN;		//32x24=56 位带符号
wire signed [31:0]	dtheta_shift=	dtheta_raw >>> P_TURNS_SHIFT;
//饱和钳位到 ±32767(仅极端毛刺输入才触发, 物理上 |dtheta|<<32767)
function [15:0] sat16;
	input signed [31:0] v;
	begin
		if(v > 32'sd32767)
			sat16		=	16'sd32767;
		else if(v < -32'sd32767)
			sat16		=	-16'sd32767;
		else
			sat16		=	v[15:0];
	end
endfunction
wire signed [15:0]	dtheta		=	sat16(dtheta_shift);
//theta 按 16 位无符号相加, 自然按模 1 圈回绕(Q16 圈)
wire		[15:0]	theta_next	=	pos_theta + dtheta;
//中点航向 = 旧航向 + 半程航向增量。注意: 不能写成
//pos_theta + (dtheta>>>1)——pos_theta 为无符号, 混合符号规则会把
//dtheta 零扩展成无符号, >>> 退化为逻辑右移; 须先经有符号中间量
wire signed	[15:0]	dtheta_half	=	dtheta >>> 1;
wire		[15:0]	th_mid		=	pos_theta + dtheta_half;

//==================== 余弦表（1024 项, Q15, 查表组合读出） ====================
reg signed	[15:0]	cos_lut	[0:1023];
initial $readmemh("function/encoder/odom_cos_lut.mem", cos_lut);
wire		[9:0]	idx			=	th_mid[15:6];		//角度量化 10 位, 自然回绕
wire		[9:0]	idx_sin		=	idx - 10'd256;		//sin(x)=cos(x-1/4 圈), 10 位回绕
wire signed [15:0]	cos_v		=	cos_lut[idx];
wire signed [15:0]	sin_v		=	cos_lut[idx_sin];

//==================== 位置增量（组合逻辑） ====================
//32x16=48 位带符号, >>15 得 Q16 毫米; 结果 |dx|<=|ddist| 恒在 32 位内
wire signed [47:0]	dx_full		=	ddist * cos_v;
wire signed [47:0]	dy_full		=	ddist * sin_v;
wire signed [31:0]	dx			=	dx_full >>> 15;
wire signed [31:0]	dy			=	dy_full >>> 15;
//33 位求和后饱和, 防极端毛刺输入把坐标翻转到负
function [31:0] sat32;
	input signed [32:0] v;
	begin
		if(v > 33'sd2147483647)
			sat32		=	32'sh7FFFFFFF;
		else if(v < -33'sd2147483648)
			sat32		=	32'sh80000000;
		else
			sat32		=	v[31:0];
	end
endfunction
wire signed [32:0]	pos_x_33	=	{pos_x[31], pos_x} + {dx[31], dx};
wire signed [32:0]	pos_y_33	=	{pos_y[31], pos_y} + {dy[31], dy};

//==================== 时序更新 ====================
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		pos_x		<=		32'sd0;
		pos_y		<=		32'sd0;
		pos_theta	<=		16'd0;
	end
	else if(window_end)
	begin
		pos_x		<=		sat32(pos_x_33);
		pos_y		<=		sat32(pos_y_33);
		pos_theta	<=		theta_next;
	end
end

endmodule
