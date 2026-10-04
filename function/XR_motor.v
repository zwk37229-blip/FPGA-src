`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-09-23 13:14
//Module Name: XR_motor
//Description: 直流电机 PWM 驱动模块。PWM 周期 2048 个时钟（50MHz 下约 24.4kHz），
//             占空比 speed_a/2048（speed_b 同理）。高电平宽度 = speed+1 个时钟
//             （1<=speed<=2046）；speed=0 时输出恒为低电平，speed=2047 时
//             输出同样恒为低电平（运行中改为 2047 时当前脉冲在回绕点结束）。
//             motor 输出为 motor_led 延迟一拍（方向/刹车直通）。
//Revision：1.2.0
//Revision change：v1.2.0----A/B 两段相同 PWM 块合并为 generate 循环；
//                            内部信号改名、localparam 参数化、注释全部重写
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys    : 系统时钟 50MHz(周期 20ns)
// rst_n      : 异步复位，低电平有效
// speed_a    : A 路目标速度(高电平时钟数基准)
// speed_b    : B 路目标速度
// ena        : A 路 PWM 输出
// enb        : B 路 PWM 输出
// motor_led  : 电机方向/刹车控制输入
// motor      : 电机控制输出(motor_led 延迟一拍)
//
//==================== 工作原理 ====================
// 两路 PWM 结构完全相同，由 generate 循环例化。
// 计数器 pwm_cnt 在 0~2047 间循环，一个完整周期 2048 x 20ns = 40.96us。
// 计数器回绕(2047->0)时输出置高，计数到 speed 时输出拉低，
// 因此高电平宽度为 speed+1 个时钟、周期恒为 2048 个时钟。
// 注意边界行为：speed=0 时计数保持 0 且输出恒低；
// speed=2047 时由于"计数到 speed"分支先于回绕分支命中，
// 输出同样恒为低电平(若运行中改为 2047，当前高脉冲在计数到
// 2047 时结束，之后恒低)。以上均为原设计行为，予以保留。
//
module XR_motor
(
	 input						clk_sys
	,input						rst_n
	,input		[10:0]			speed_a
	,input		[10:0]			speed_b
	,output	reg					ena
	,output	reg					enb
	,input		[3:0]			motor_led
	,output	reg	[3:0]			motor
);

//==================== 参数定义 ====================
localparam	P_PWM_PERIOD		=	11'd2047;	//计数最大值(0~2047,周期 2048 拍)
localparam	P_CHANNELS			=	4'd2;		//PWM 通道数(A/B 两路)
localparam	P_MOTOR_IDLE		=	4'h0;		//复位时电机输出

//==================== 内部信号 ====================
reg		[10:0]		pwm_cnt	[0:1];			//两路 PWM 周期计数器
wire	[3:0]		motor_next;					//motor_led 的同步输入

assign	motor_next	=	motor_led;

//==================== 电机方向输出(延迟一拍) ====================
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		motor		<=		P_MOTOR_IDLE;
	else
		motor		<=		motor_next;
end

//==================== 两路 PWM 生成(generate 循环) ====================
// 分支优先级: 速度为零 > 计数到速度 > 计数到周期末, 与原实现一致
genvar		gv_ch;
generate
	for (gv_ch = 0; gv_ch < P_CHANNELS; gv_ch = gv_ch + 1)
	begin : g_pwm_ch
		always @(posedge clk_sys or negedge rst_n)
		begin
			if(!rst_n)
			begin
				if(gv_ch == 0)
					ena			<=		1'b0;
				else
					enb			<=		1'b0;
				pwm_cnt[gv_ch]	<=		11'd0;
			end
			else if(gv_ch == 0 ? (speed_a == 11'd0) : (speed_b == 11'd0))
			begin
				if(gv_ch == 0)
					ena			<=		1'b0;
				else
					enb			<=		1'b0;
				pwm_cnt[gv_ch]	<=		11'd0;
			end
			else if(pwm_cnt[gv_ch] == (gv_ch == 0 ? speed_a : speed_b))
			begin
				if(gv_ch == 0)
					ena			<=		1'b0;
				else
					enb			<=		1'b0;
				pwm_cnt[gv_ch]	<=		pwm_cnt[gv_ch] + 11'd1;
			end
			else if(pwm_cnt[gv_ch] == P_PWM_PERIOD)
			begin
				if(gv_ch == 0)
					ena			<=		1'b1;
				else
					enb			<=		1'b1;
				pwm_cnt[gv_ch]	<=		11'd0;
			end
			else
			begin
				pwm_cnt[gv_ch]	<=		pwm_cnt[gv_ch] + 11'd1;
			end
		end
	end
endgenerate

endmodule
