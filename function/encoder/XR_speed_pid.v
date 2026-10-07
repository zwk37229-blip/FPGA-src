`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 23:05
//Module Name: XR_speed_pid
//Description: 编码器闭环速度 PI 控制器（阶段 1）。每个测速窗口节拍
//             (window_end, 100Hz)更新一次：先把本窗口净脉冲 ticks 换算
//             为实测速度 meas = min(2046, |ticks|*2500>>6)，再按
//             err = target - meas 计算比例积分输出：
//             pwm = clamp( (KP*err + KI*(acc+err)) >>> 8, 0, 2046 )。
//             抗积分饱和：当输出在误差方向上达到限幅时冻结积分器
//             (acc 保持不变)；积分器另设 ±P_ACC_MAX 安全钳位。目标
//             为 0 时每拍立即清积分并输出 0(不等测速节拍)。实测速度
//             输出供上位机调试。所有增益/换算为参数化常量，待上车
//             标定(见 src/电机优化修改记录.md 阶段 1)。
//Revision：1.1.0
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys     : 系统时钟 50MHz（周期 20ns）
// rst_n       : 异步复位，低电平有效
// target      : 目标速度 0..2046（0=停，2046=全速，与 XR_motor 同刻度）
// ticks       : 编码器上一个测速窗口的净脉冲数（带符号，来自 XR_quad_decoder）
// window_end  : 测速窗口节拍（高 1 拍，此时 ticks 有效）
// pwm_speed   : 闭环输出 0..2046，接 XR_motor 的 speed_a/speed_b
// meas_speed  : 实测速度 0..2046（幅值，不带方向），供调试/上传
//
module XR_speed_pid
(
	 input					clk_sys
	,input					rst_n
	,input		[10:0]		target
	,input signed [15:0]	ticks
	,input					window_end
	,output reg	[10:0]		pwm_speed
	,output reg	[10:0]		meas_speed
);

//==================== 参数化常量（待上车标定） ====================
localparam	P_GAIN_TICKS	=	21'd2500;		//ticks 到速度单位的换算系数
localparam	P_GAIN_SHIFT	=	5'd6;			//meas = |ticks|*P_GAIN_TICKS >> P_GAIN_SHIFT
localparam	P_KP			=	8'sd64;			//比例增益(带符号, 乘负误差须符号扩展)
localparam	P_KI			=	8'sd8;			//积分增益(带符号, 乘负误差须符号扩展)
localparam	P_K_SHIFT		=	5'd8;			//pwm = (KP*err + KI*acc) >>> P_K_SHIFT
localparam signed [23:0] P_ACC_MAX = 24'sh400000;	//积分器安全钳位 ±4194304(带符号, 比较须按有符号)
localparam	P_PWM_MAX		=	11'd2046;		//输出限幅(与 XR_motor 同刻度)

//==================== 测速换算（组合逻辑） ====================
//取幅值：负脉冲(反转)按绝对值计速，方向由上层电机码决定
wire	[16:0]		ticks_mag	=	ticks[15] ? ({1'b0, ~ticks[15:0]} + 17'd1) : {1'b0, ticks[15:0]};
wire	[37:0]		meas_prod	=	ticks_mag * P_GAIN_TICKS;		//17x21=38 位
wire	[31:0]		meas_raw	=	meas_prod >> P_GAIN_SHIFT;
wire	[10:0]		meas_next	=	(meas_raw > P_PWM_MAX) ? P_PWM_MAX : meas_raw[10:0];

//==================== PI 计算（组合逻辑） ====================
wire signed	[11:0]		err_n		=	$signed({1'b0, target}) - $signed({1'b0, meas_next});	//-2046..2046
wire signed	[23:0]		acc_inc		=	acc + $signed({{12{err_n[11]}}, err_n});				//暂不钳位
wire signed	[19:0]		pterm		=	P_KP * err_n;							//8x12=20 位
wire signed	[31:0]		iterm		=	P_KI * acc_inc;							//8x24=32 位
wire signed	[33:0]		pwm_raw_n	=	(pterm + iterm) >>> P_K_SHIFT;			//算术右移
//抗积分饱和：输出在误差方向上达到限幅时冻结积分器
wire					freeze		=	((pwm_raw_n > 34'sd2046) && (err_n > 12'sd0))
									 ||	((pwm_raw_n < 34'sd0) && (err_n < 12'sd0));
wire signed	[23:0]		acc_clamped	=	(acc_inc > P_ACC_MAX)	? P_ACC_MAX
									 :	((acc_inc < -P_ACC_MAX)	? -P_ACC_MAX : acc_inc);
wire signed	[23:0]		acc_strobe	=	(target == 11'd0) ? 24'sd0
									 :	(freeze ? acc : acc_clamped);
wire		[10:0]		pwm_next	=	(target == 11'd0) ? 11'd0
									 :	((pwm_raw_n > 34'sd2046) ? 11'd2046
									 :	((pwm_raw_n < 34'sd0) ? 11'd0 : pwm_raw_n[10:0]));

//==================== 时序更新 ====================
reg signed	[23:0]		acc;
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		pwm_speed	<=	11'd0;
		meas_speed	<=	11'd0;
		acc			<=	24'sd0;
	end
	else if(window_end)
	begin
		meas_speed	<=	meas_next;
		acc			<=	acc_strobe;
		pwm_speed	<=	pwm_next;
	end
	else if(target == 11'd0)
	begin
		//目标为 0：不等测速节拍，立即清积分并输出 0
		pwm_speed	<=	11'd0;
		acc			<=	24'sd0;
	end
end

endmodule
