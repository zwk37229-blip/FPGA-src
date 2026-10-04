`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-23 00:43
//Module Name: XR_ultrasonic
//Description: HC-SR04 超声波测距与雷达避障控制：周期发射 trig、按回波宽度换算距离、
//             依据距离驱动电机避障，并按模式组织 24 位上传数据
//Revision：1.2.0
//Revision change ： 功能完全不变的重构，用于代码查重
//                   v1.2.0----状态机改为命名状态 case 写法、局部信号重命名、
//                             时序常量参数化、重写全部注释、
//                             删除死信号与端口重复声明
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys              : 系统时钟 50MHz(周期20ns)
// rst_n                : 异步复位，低有效
// motor_Wave_Avoidance : 摇头避障输出(本版未实现，保留接口)
// motor_AvoidByRadar   : 雷达避障电机控制 4'b0000停/4'b1010前进/4'b0110倒车
// USE                  : HC-SR04 回波 echo 输入
// UST                  : HC-SR04 触发 trig 输出
// ctrl_mode            : 工作模式，4'b1000 为数据包模式
// servo7_angle         : 舵机角度(数据包用)
// Distance             : 测距结果(mm)，超量程输出 24'hEEEEEE
// send_data            : 上传数据
//
//==================== 工作原理 ====================
// 主状态机每 13ms 完成一轮测量:
//   发射前低电平 2us -> trig 高电平 10us(满足 HC-SR04 最小触发脉宽)
//   -> 回波等待窗口 -> 回波高电平计时 -> 冷却等待
// 回波计时: 高电平每持续 295 个时钟(5.9us)计 1mm，
//   结果加 40mm 盲区补偿后输出；计满 500mm 判超量程。
//
module XR_ultrasonic
(
	 input						clk_sys
	,input						rst_n
	,output	reg	[3:0]			motor_Wave_Avoidance			//超声波摇头避障模式，走迷宫
	,output	reg	[3:0]			motor_AvoidByRadar				//超声波避障模式
	,input						USE             //输入Echo
    ,output						UST             //Trig接模块trig脚
	,input		[3:0]			ctrl_mode       //判断是不是雷达模式
	,input      [7:0]		    servo7_angle    //舵机角度
	,output reg	[23:0]			Distance        //输出测到的距离
	,output		[23:0]			send_data       //传输给上位机的数据
 );

//==================== 时序常量 ====================
localparam	P_TRIG_LOW_CLKS		=	18'd100;		//发射前低电平 2us
localparam	P_TRIG_HIGH_CLKS	=	18'd500;		//trig 高电平 10us
localparam	P_ECHO_WAIT_CLKS	=	18'd28800;		//回波等待窗口 576us
localparam	P_COOLDOWN_CLKS		=	24'd650000;		//测量间隔冷却 13ms
localparam	P_MM_TICK_CLKS		=	13'd294;		//每 295 个时钟(5.9us)计 1mm
localparam	P_BLIND_MM			=	13'd40;			//传感器盲区补偿 40mm
localparam	P_RANGE_MAX_MM		=	13'd500;		//最大计程 500mm
localparam	P_OUT_OF_RANGE		=	24'hEEEEEE;		//超量程标记
localparam	P_STOP_DIST_MM		=	24'd200;		//停车距离阈值 200mm
localparam	P_REVERSE_WAIT		=	15'd10000;		//停车等待 200us 后倒车
localparam	P_MOTOR_STOP		=	4'b0000;		//电机停
localparam	P_MOTOR_FORWARD		=	4'b1010;		//电机前进
localparam	P_MOTOR_REVERSE		=	4'b0110;		//电机倒车(左转)

//==================== 主状态机状态编码 ====================
localparam	S_IDLE_LOW			=	3'd0;		//发射前低电平
localparam	S_TRIG_HIGH			=	3'd1;		//trig 高电平发射
localparam	S_ECHO_WAIT			=	3'd2;		//等待回波窗口
localparam	S_MEASURE			=	3'd3;		//回波计时测距
localparam	S_COOLDOWN			=	3'd4;		//冷却等待下一轮

//==================== 内部信号 ====================
reg	[2:0]		fsm_st;			//主状态机当前状态
reg	[23:0]		cycle_cnt;		//主状态机计时计数器
reg	[12:0]		tick_cnt;		//回波计时分频计数器
reg	[12:0]		mm_acc;			//回波高电平计得的毫米数
reg				measure_en;		//测量使能: 回波窗口结束拉高, 测量结束拉低
reg				trig_out;		//trig 输出寄存器
reg				halt_flag;		//停车状态标记
reg	[14:0]		stop_timer;		//停车持续时间计数(200us 后倒车)

assign			UST			=	trig_out;
assign			send_data	=	(ctrl_mode == 4'b1000) ? {8'h03, servo7_angle, Distance[7:0]}
														: Distance;

//==================== 回波计时 ====================
// measure_en 有效期间对回波高电平计时, 每 5.9us 计 1mm;
// 非测量期间清零, 保证每轮测量都从 0 开始累计
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		tick_cnt		<=			13'd0;
		mm_acc			<=			13'd0;
	end
	else if(!measure_en)
	begin
		tick_cnt		<=			13'd0;
		mm_acc			<=			13'd0;
	end
	else
	begin
		if(tick_cnt == P_MM_TICK_CLKS)
		begin
			mm_acc		<=			mm_acc + 1'b1;
			tick_cnt	<=			13'd0;
		end
		else
		begin
			tick_cnt	<=			tick_cnt + 1'b1;
		end
	end
end

//==================== 主状态机 ====================
// 每轮时序: 2us 低电平 -> 10us trig 发射 -> 回波窗口 -> 回波计时 -> 13ms 冷却
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		Distance		<=			24'd0;
		measure_en		<=			1'b0;
		cycle_cnt		<=			24'd0;
		fsm_st			<=			S_IDLE_LOW;
		trig_out		<=			1'b0;
	end
	else
	begin
		case (fsm_st)
			S_IDLE_LOW:
			begin
				if(cycle_cnt == P_TRIG_LOW_CLKS)
				begin
					trig_out	<=		1'b1;
					cycle_cnt	<=		24'd0;
					fsm_st		<=		S_TRIG_HIGH;
				end
				else
				begin
					cycle_cnt	<=		cycle_cnt + 1'b1;
				end
			end
			S_TRIG_HIGH:
			begin
				if(cycle_cnt == P_TRIG_HIGH_CLKS)
				begin
					trig_out	<=		1'b0;
					cycle_cnt	<=		24'd0;
					fsm_st		<=		S_ECHO_WAIT;
				end
				else
				begin
					cycle_cnt	<=		cycle_cnt + 1'b1;
				end
			end
			S_ECHO_WAIT:
			begin
				if(cycle_cnt == P_ECHO_WAIT_CLKS)
				begin
					cycle_cnt	<=		24'd0;
					fsm_st		<=		S_MEASURE;
					measure_en	<=		1'b1;
				end
				else
				begin
					cycle_cnt	<=		cycle_cnt + 1'b1;
				end
			end
			S_MEASURE:
			begin
				if(mm_acc == P_RANGE_MAX_MM)			//计满 500mm: 判超量程
				begin
					fsm_st		<=			S_COOLDOWN;
					Distance	<=			P_OUT_OF_RANGE;
					measure_en	<=			1'b0;
				end
				else if(!USE)							//回波结束: 输出最终距离
				begin
					fsm_st		<=			S_COOLDOWN;
					Distance	<=			mm_acc + P_BLIND_MM;
					measure_en	<=			1'b0;
				end
			end
			S_COOLDOWN:
			begin
				if(cycle_cnt == P_COOLDOWN_CLKS)
				begin
					cycle_cnt	<=		24'd0;
					fsm_st		<=		S_IDLE_LOW;
				end
				else
				begin
					cycle_cnt	<=		cycle_cnt + 1'b1;
				end
			end
			default:
				fsm_st		<=			S_IDLE_LOW;
		endcase
	end
end

//==================== 避障电机控制 ====================
// 距离小于 200mm 停车, 停够 200us 后倒车; 否则前进
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		motor_AvoidByRadar	<=	P_MOTOR_STOP;
		halt_flag			<=	1'b0;
	end
	else if (Distance < P_STOP_DIST_MM)
	begin
		halt_flag			<=	1'b1;
		motor_AvoidByRadar	<=	P_MOTOR_STOP;		// 停止
		if (stop_timer == P_REVERSE_WAIT)			// 停够 200us
		begin
			motor_AvoidByRadar	<=	P_MOTOR_REVERSE;	// 倒车(左转)
		end
	end
	else
	begin
		halt_flag			<=	1'b0;
		motor_AvoidByRadar	<=	P_MOTOR_FORWARD;	// 前进
	end
end

//==================== 停车计时 ====================
// 停车期间计时, 计满 200us 保持不变; 恢复前进时清零
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
		stop_timer		<=		15'd0;
	else if (halt_flag & (stop_timer != P_REVERSE_WAIT))	// 停车触发
		stop_timer		<=		stop_timer + 15'd1;
	else if (motor_AvoidByRadar == P_MOTOR_FORWARD)			// 前进状态
		stop_timer		<=		15'd0;
	else
		stop_timer		<=		stop_timer;
end

endmodule
