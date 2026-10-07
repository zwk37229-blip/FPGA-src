`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 21:49
//Module Name: XR_quad_decoder
//Description: 正交编码器解码 + 测速窗口计数模块（阶段 1 编码器闭环）。
//             对 A/B 两相做两级同步与稳定滤波（连续稳定 P_STABLE_CLKS+1
//             拍才提交，滤除毛刺），按四倍频状态机解码：每个有效跳变
//             ±1（正转为 00->10->11->01->00，反转为反向，00<->11/01<->10
//             等非法跳变忽略）。输出 32 位累计位置与每 P_WINDOW_CLKS
//             （10ms）一个测速窗口的净脉冲数 speed_ticks（带符号 16 位，
//             饱和钳位），window_end 为窗口结束单拍节拍。若实际编码器
//             为单路霍尔：脉冲接 enc_a、enc_b 固定电平，speed_ticks 的
//             绝对值仍正确（方向不可用）。
//Revision：1.1.0
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys     : 系统时钟 50MHz（周期 20ns）
// rst_n       : 异步复位，低电平有效（复位时按当前输入电平播种状态）
// enc_a       : 编码器 A 相
// enc_b       : 编码器 B 相
// pos_cnt     : 累计位置（脉冲数，带符号，正转加/反转减，32 位自然回绕）
// speed_ticks : 上一个测速窗口的净脉冲数（带符号，饱和钳位 ±32767）
// window_end  : 测速窗口结束节拍（1 拍脉冲，此时 speed_ticks 更新有效）
//
//==================== 工作原理 ====================
// 两级同步消除亚稳态；稳定滤波要求候选状态连续保持 P_STABLE_CLKS+1
// 拍才提交，窄毛刺被丢弃。提交时按 {旧状态,新状态} 查四倍频跳变表
// 计数：4'b0010/1011/1101/0100 正转 +1，4'b0001/0111/1110/1000
// 反转 -1，其余（对角跳变）忽略。每 10ms（P_WINDOW_CLKS=500000 拍）
// 锁存一次本窗口净计数到 speed_ticks 并清零重计，窗口边界上的跳变
// 归入下一窗口不丢失。
//
module XR_quad_decoder
(
	 input						clk_sys
	,input						rst_n
	,input						enc_a
	,input						enc_b
	,output reg	[31:0]			pos_cnt
	,output reg	signed	[15:0]	speed_ticks
	,output reg					window_end
);

//==================== 时序常量 ====================
localparam	P_STABLE_CLKS	=	6'd25;		//候选状态稳定拍数(26 拍=520ns 毛刺滤波)
localparam	P_WINDOW_CLKS	=	20'd500000;	//测速窗口 10ms(500000x20ns)

//==================== 输入同步 ====================
reg		[1:0]		a_sync;					//A 相两级同步
reg		[1:0]		b_sync;					//B 相两级同步
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		a_sync		<=		2'b00;
		b_sync		<=		2'b00;
	end
	else
	begin
		a_sync		<=		{a_sync[0], enc_a};
		b_sync		<=		{b_sync[0], enc_b};
	end
end
wire			a_f			=	a_sync[1];		//滤波用输入(同步后)
wire			b_f			=	b_sync[1];

//==================== 稳定滤波与状态提交 ====================
reg		[1:0]		state;					//已提交的滤波状态
reg		[1:0]		cand;					//候选状态
reg		[5:0]		stab_cnt;				//候选状态稳定计数
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		//复位释放沿同步寄存器尚未更新, 故按原始引脚当前电平播种:
		//编码器静止于 11/01/10 任意状态时首个跳变即可正确解码
		state		<=		{enc_a, enc_b};
		cand		<=		{enc_a, enc_b};
		stab_cnt	<=		6'd0;
	end
	else
	begin
		if({a_f, b_f} != cand)
		begin
			cand		<=		{a_f, b_f};	//出现新候选, 重新计时
			stab_cnt	<=		6'd0;
		end
		else if(cand != state)
		begin
			if(stab_cnt == P_STABLE_CLKS)
			begin
				state		<=		cand;	//候选稳定 P_STABLE_CLKS+1 拍, 提交
				stab_cnt	<=		6'd0;
			end
			else
				stab_cnt	<=		stab_cnt + 6'd1;
		end
		//cand==state 时输入稳定, 无事
	end
end

//==================== 四倍频解码 ====================
wire			commit		=	(cand != state) && (stab_cnt == P_STABLE_CLKS);
wire			fwd			=	commit && (({state, cand} == 4'b0010) || ({state, cand} == 4'b1011)
										||	({state, cand} == 4'b1101) || ({state, cand} == 4'b0100));
wire			rev			=	commit && (({state, cand} == 4'b0001) || ({state, cand} == 4'b0111)
										||	({state, cand} == 4'b1110) || ({state, cand} == 4'b1000));
wire signed [1:0]	commit_inc	=	fwd ? 2'sd1 : (rev ? -2'sd1 : 2'sd0);

//累计位置: 每个有效跳变 ±1, 32 位自然回绕
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		pos_cnt		<=		32'd0;
	else if(fwd)
		pos_cnt		<=		pos_cnt + 32'd1;
	else if(rev)
		pos_cnt		<=		pos_cnt - 32'd1;
end

//==================== 测速窗口 ====================
// 窗口计数 win_cnt 从 0 计到 P_WINDOW_CLKS(恰好 500000 拍),
// 锁存本窗口净脉冲并清零重计; 边界上的跳变归入下一窗口
reg			[19:0]		win_cnt;
reg signed	[23:0]		win_acc;				//本窗口净脉冲累计(宽位防噪)
function [15:0] sat16;
	input signed [23:0] v;
	begin
		if(v > 24'sd32767)
			sat16		=	16'sd32767;
		else if(v < -24'sd32768)
			sat16		=	-16'sd32768;
		else
			sat16		=	v[15:0];
	end
endfunction
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		win_cnt		<=		20'd0;
		win_acc		<=		24'sd0;
		speed_ticks	<=		16'sd0;
		window_end	<=		1'b0;
	end
	else if(win_cnt == P_WINDOW_CLKS)
	begin
		win_cnt		<=		20'd0;
		window_end	<=		1'b1;
		speed_ticks	<=		sat16(win_acc);
		win_acc		<=		commit_inc;		//边界跳变转入下一窗口, 每个跳变只计一次
	end
	else
	begin
		win_cnt		<=		win_cnt + 20'd1;
		window_end	<=		1'b0;
		win_acc		<=		win_acc + commit_inc;
	end
end

endmodule
