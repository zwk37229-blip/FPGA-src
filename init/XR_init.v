`timescale 1ns / 1ps
//=============================================================
//school：SUAT
//writer：jc
//Date：2026-10-04 18:04
//Module Name：XR_init
//Description：上电初始化模块：等待 WIFI 模块就绪。
//             50MHz 系统时钟 4096 分频得 12207Hz
//             节拍时钟（占空比 50%），节拍计数每秒推
//             进一次：40 秒内流水灯指示初始化进度，
//             计时结束置 init_done，led_boot 停在 4'b0010。
//Revision：1.1.0  内部信号语义化改名（cnt→div_cnt、
//             init_clk→tick_clk、timer→sec_timer、init_cnt→
//             sec_count），分频/秒计时/流水灯三段参数化
//             重写（case 分频改为计数循环+三目保持，节拍
//             点提为常量），注释全部重写；端口与
//             功能不变，与 2016 原版逐拍等价验证
//=============================================================
module XR_init
(
	 input					sys_clk		//系统时钟，50MHz
	,input					sys_rst_n	//异步复位，低有效
	,output	reg				init_done	//初始化完成标志，40 秒计时结束置高
	,output	reg	[3:0]		led_boot	//初始化期间流水灯，完成后停在 0010
);

//-------------------------------------------------------------
// 节拍与计时参数
//-------------------------------------------------------------
localparam	P_HALF_PERIOD	= 12'h7FF;	//分频半周期：数到 2047 拉高 tick_clk
localparam	P_FULL_PERIOD	= 12'hFFF;	//分频全周期：4096 分频
localparam	P_TICKS_PER_SEC	= 15'd12207;//1 秒含 12207 个节拍
localparam	P_SEC_TOTAL		= 6'd40;	//初始化总秒数
localparam	P_LED_1_6		= 15'd2034;	//第 1/6 秒节拍点
localparam	P_LED_2_6		= 15'd4068;	//第 2/6 秒节拍点
localparam	P_LED_3_6		= 15'd6102;	//第 3/6 秒节拍点
localparam	P_LED_4_6		= 15'd8137;	//第 4/6 秒节拍点
localparam	P_LED_5_6		= 15'd10172;//第 5/6 秒节拍点

//-------------------------------------------------------------
// 内部寄存器
//-------------------------------------------------------------
reg	[11:0]		div_cnt;	//分频计数器，0..4095 循环
reg	[14:0]		sec_timer;	//秒内节拍计数，0..12207 循环
reg	[5:0]		sec_count;	//已完成秒数，0..40
reg				tick_clk;	//12207Hz 节拍时钟，占空比 50%

//-------------------------------------------------------------
// 分频：50MHz 经 4096 分频得 12207Hz 节拍时钟。
// 计数器自由循环，数到半周期（2047）拉高、
// 全周期（4095）拉低，其余拍保持：高电平覆盖
// 后半 2048 拍，占空比 50%。
//-------------------------------------------------------------
always @(posedge sys_clk or negedge sys_rst_n)
begin
	if(!sys_rst_n)begin
		div_cnt 	<= 		12'd0;
		tick_clk 	<= 		1'b0;
	end
	else begin
		if(div_cnt == P_FULL_PERIOD)
			div_cnt <= 12'd0;
		else
			div_cnt <= div_cnt + 12'd1;
		tick_clk <= (div_cnt == P_HALF_PERIOD) ? 1'b1 :
					(div_cnt == P_FULL_PERIOD) ? 1'b0 : tick_clk;
	end
end//always

//-------------------------------------------------------------
// 秒计时：节拍时钟上升沿计数，12207 拍约 1 秒，
// 计满回 0。
//-------------------------------------------------------------
always @(posedge tick_clk or negedge sys_rst_n)
begin
	if(!sys_rst_n)
		sec_timer	<=		15'd0;
	else
		sec_timer	<=		(sec_timer == P_TICKS_PER_SEC) ? 15'd0 :
							sec_timer + 15'd1;
end//always

//-------------------------------------------------------------
// 流水灯：每秒 6 个节拍点依次点亮 0001→0010→
// 0100→1000→0100→0010，形成流水效果；秒末节拍点
// 推进秒数，计满 40 秒优先置 init_done，led_boot
// 停在 0010，此后保持不再动作。
//-------------------------------------------------------------
always @(posedge tick_clk or negedge sys_rst_n)
begin
	if (~sys_rst_n)
	begin
		led_boot 	<= 		4'b0000;
		init_done	<=		1'b0;
		sec_count	<=		6'd0;
	end
	else if(!init_done)
	begin
		if(sec_count == P_SEC_TOTAL)	//40 秒计时结束
			init_done	<=		1'b1;
		else
		begin
			case(sec_timer)
			P_LED_1_6:	//第 1/6 秒
				led_boot 	<= 	4'b0001;
			P_LED_2_6:	//第 2/6 秒
				led_boot 	<= 	4'b0010;
			P_LED_3_6:	//第 3/6 秒
				led_boot 	<= 	4'b0100;
			P_LED_4_6:	//第 4/6 秒
				led_boot	<= 	4'b1000;
			P_LED_5_6:	//第 5/6 秒
				led_boot 	<= 	4'b0100;
			P_TICKS_PER_SEC:	//秒末：亮 0010 并推进秒数
			begin
				led_boot 	<= 	4'b0010;
				sec_count	<=	sec_count + 1'b1;
			end
			endcase
		end
	end
end//always

endmodule
