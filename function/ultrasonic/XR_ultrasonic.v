`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 20:49
//Module Name: XR_ultrasonic
//Description: HC-SR04 超声波测距与雷达避障控制：周期发射 trig、按回波宽度换算距离、
//             依据距离驱动电机分级减速避障（停车-倒车-转向绕障），
//             输出避障速度 avoid_speed，并按模式组织 24 位上传数据
//Revision：1.3.0
//Revision change ： v1.3.0----功能优化：量程 500mm→2500mm；避障逻辑改为状态机
//                             （按距离分级减速、直线倒车、交替方向螺旋绕障），
//                             新增避障速度输出 avoid_speed；摇头避障模式复用
//                             同一避障输出（原为死信号）
//                   v1.2.0----状态机改为命名状态 case 写法、局部信号重命名、
//                             时序常量参数化、重写全部注释、
//                             删除死信号与端口重复声明
//-------------------------------
//
//==================== 端口说明 ====================
// clk_sys              : 系统时钟 50MHz(周期20ns)
// rst_n                : 异步复位，低有效
// motor_Wave_Avoidance : 摇头避障输出(与雷达避障输出同值)
// motor_AvoidByRadar   : 雷达避障电机控制 4'b0000停/4'b1010前进/
//                        4'b0101倒车/4'b0110左转/4'b1001右转
// avoid_speed          : 避障速度输出(11位, 分级减速)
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
//   结果加 40mm 盲区补偿后输出；计满 2500mm 判超量程。
// 避障状态机按 Distance 分级减速前进，遇障(<200mm)后
//   停车 50ms -> 直线倒车 300ms -> 原地转向绕障 -> 重新前进；
//   转向方向每次交替、连续遇障转角逐级增大(螺旋搜索)。
//
module XR_ultrasonic
(
	 input						clk_sys
	,input						rst_n
	,output		[3:0]			motor_Wave_Avoidance			//超声波摇头避障模式，与雷达避障同值
	,output	reg	[3:0]			motor_AvoidByRadar				//超声波避障模式
	,input						USE             //输入Echo
    ,output						UST             //Trig接模块trig脚
	,input		[3:0]			ctrl_mode       //判断是不是雷达模式
	,input      [7:0]		    servo7_angle    //舵机角度
	,output reg	[23:0]			Distance        //输出测到的距离
	,output		[23:0]			send_data       //传输给上位机的数据
	,output reg	[10:0]			avoid_speed     //避障速度输出(分级减速)
 );

//==================== 时序常量 ====================
localparam	P_TRIG_LOW_CLKS		=	18'd100;		//发射前低电平 2us
localparam	P_TRIG_HIGH_CLKS	=	18'd500;		//trig 高电平 10us
localparam	P_ECHO_WAIT_CLKS	=	18'd28800;		//回波等待窗口 576us
localparam	P_COOLDOWN_CLKS		=	24'd650000;		//测量间隔冷却 13ms
localparam	P_MM_TICK_CLKS		=	13'd294;		//每 295 个时钟(5.9us)计 1mm
localparam	P_BLIND_MM			=	13'd40;			//传感器盲区补偿 40mm
localparam	P_RANGE_MAX_MM		=	13'd2500;		//最大计程 2500mm
localparam	P_OUT_OF_RANGE		=	24'hEEEEEE;		//超量程标记

//==================== 避障控制常量 ====================
localparam	P_STOP_MM			=	24'd200;		//停车距离阈值 200mm
localparam	P_SLOW2_MM			=	24'd400;		//低速档距离阈值 400mm
localparam	P_SLOW1_MM			=	24'd600;		//中速档距离阈值 600mm
localparam	P_SPEED_FULL		=	11'd2040;		//全速档(距离>600 或无遮挡)
localparam	P_SPEED_MID			=	11'd1224;		//中速档 60%(400~600mm/倒车/转向)
localparam	P_SPEED_LOW			=	11'd612;		//低速档 30%(200~400mm/首轮测距前蠕行)
localparam	P_SPEED_STOP		=	11'd0;			//停车
localparam	P_STOP_HOLD_CLKS	=	26'd2500000;	//遇障停车保持 50ms
localparam	P_REVERSE_CLKS		=	26'd15000000;	//直线倒车 300ms
localparam	P_TURN_BASE_CLKS	=	26'd7500000;	//转向基准 150ms(≈45°@中速, 实测校准)
localparam	P_TURN_STEP_CLKS	=	26'd7500000;	//每次重试递增 150ms(≈45°)
localparam	P_RETRY_MAX			=	3'd6;			//绕障重试次数上限(螺旋搜索封顶 315°)
localparam	P_MOTOR_STOP		=	4'b0000;		//电机停
localparam	P_MOTOR_FORWARD		=	4'b1010;		//电机前进
localparam	P_MOTOR_BACK		=	4'b0101;		//电机直线倒车
localparam	P_MOTOR_TURN_L		=	4'b0110;		//原地左转
localparam	P_MOTOR_TURN_R		=	4'b1001;		//原地右转

//==================== 主状态机状态编码 ====================
localparam	S_IDLE_LOW			=	3'd0;		//发射前低电平
localparam	S_TRIG_HIGH			=	3'd1;		//trig 高电平发射
localparam	S_ECHO_WAIT			=	3'd2;		//等待回波窗口
localparam	S_MEASURE			=	3'd3;		//回波计时测距
localparam	S_COOLDOWN			=	3'd4;		//冷却等待下一轮

//==================== 避障状态机状态编码 ====================
localparam	AV_FWD				=	2'd0;		//前进(按距离分级减速)
localparam	AV_STOP				=	2'd1;		//遇障停车保持
localparam	AV_REV				=	2'd2;		//直线倒车
localparam	AV_TURN				=	2'd3;		//原地转向绕障

//==================== 内部信号 ====================
reg	[2:0]		fsm_st;			//主状态机当前状态
reg	[23:0]		cycle_cnt;		//主状态机计时计数器
reg	[12:0]		tick_cnt;		//回波计时分频计数器
reg	[12:0]		mm_acc;			//回波高电平计得的毫米数
reg				measure_en;		//测量使能: 回波窗口结束拉高, 测量结束拉低
reg				trig_out;		//trig 输出寄存器
reg				meas_valid;		//已得到首轮有效测距结果
reg	[1:0]		av_fsm;			//避障状态机当前状态
reg	[25:0]		av_timer;		//避障状态计时计数器
reg	[2:0]		avoid_retry;	//连续绕障次数(0~6, 决定转向角)
reg				turn_dir;		//本次绕障转向方向(每次交替)

assign			UST					=	trig_out;
assign			send_data			=	(ctrl_mode == 4'b1000) ? {8'h03, servo7_angle, Distance[7:0]}
															: Distance;
assign			motor_Wave_Avoidance=	motor_AvoidByRadar;	//摇头避障与雷达避障同值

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
		meas_valid		<=			1'b0;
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
				if(mm_acc == P_RANGE_MAX_MM)			//计满 2500mm: 判超量程
				begin
					fsm_st		<=			S_COOLDOWN;
					Distance	<=			P_OUT_OF_RANGE;
					measure_en	<=			1'b0;
					meas_valid	<=			1'b1;
				end
				else if(!USE)							//回波结束: 输出最终距离
				begin
					fsm_st		<=			S_COOLDOWN;
					Distance	<=			mm_acc + P_BLIND_MM;
					measure_en	<=			1'b0;
					meas_valid	<=			1'b1;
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

//==================== 避障状态机 ====================
// 前进时按距离分级减速: >600mm 或无遮挡(EEEEEE) 全速, 400~600mm 中速,
// 200~400mm 低速, <200mm 停车。首轮测距完成前保持低速蠕行,
// 避免上电时 Distance=0 误判停车。
// 遇障流程: 停车 50ms -> 直线倒车 300ms -> 原地转向绕障 -> 重新前进。
// 转向方向每次交替; 连续遇障时转向时长 = 基准 + 步进x次数,
// 即 45°+45°x重试次数 逐级增大(螺旋搜索), 封顶 315°;
// 前方恢复开阔(>600mm)后重试次数清零。
always @(posedge clk_sys or negedge rst_n)
begin
	if(!rst_n)
	begin
		motor_AvoidByRadar	<=	P_MOTOR_STOP;
		avoid_speed			<=	P_SPEED_LOW;
		av_fsm				<=	AV_FWD;
		av_timer			<=	26'd0;
		avoid_retry			<=	3'd0;
		turn_dir			<=	1'b0;
	end
	else
	begin
		case (av_fsm)
			AV_FWD:
			begin
				motor_AvoidByRadar	<=	P_MOTOR_FORWARD;
				if(!meas_valid)								//首轮测距完成前: 低速蠕行
					avoid_speed		<=	P_SPEED_LOW;
				else if((Distance >= P_SLOW1_MM) || (Distance == P_OUT_OF_RANGE))
				begin											//开阔/无遮挡: 全速
					avoid_speed		<=	P_SPEED_FULL;
					avoid_retry		<=	3'd0;				//已远离障碍, 重试清零
				end
				else if(Distance >= P_SLOW2_MM)				//400~600mm: 中速
					avoid_speed		<=	P_SPEED_MID;
				else if(Distance >= P_STOP_MM)				//200~400mm: 低速
					avoid_speed		<=	P_SPEED_LOW;
				else										//<200mm: 停车并进入绕障流程
				begin
					avoid_speed		<=	P_SPEED_STOP;
					av_timer		<=	26'd0;
					turn_dir		<=	~turn_dir;			//本次绕障转向方向
					avoid_retry		<=	(avoid_retry == P_RETRY_MAX) ? avoid_retry : avoid_retry + 3'd1;
					av_fsm			<=	AV_STOP;
				end
			end
			AV_STOP:
			begin
				motor_AvoidByRadar	<=	P_MOTOR_STOP;
				avoid_speed			<=	P_SPEED_STOP;
				if(av_timer == P_STOP_HOLD_CLKS)
				begin
					av_timer		<=	26'd0;
					av_fsm			<=	AV_REV;
				end
				else
					av_timer		<=	av_timer + 26'd1;
			end
			AV_REV:
			begin
				motor_AvoidByRadar	<=	P_MOTOR_BACK;		//直线倒车
				avoid_speed			<=	P_SPEED_MID;
				if(av_timer == P_REVERSE_CLKS)
				begin
					av_timer		<=	26'd0;
					av_fsm			<=	AV_TURN;
				end
				else
					av_timer		<=	av_timer + 26'd1;
			end
			AV_TURN:
			begin
				if(turn_dir)								//交替方向原地转向
					motor_AvoidByRadar	<=	P_MOTOR_TURN_L;
				else
					motor_AvoidByRadar	<=	P_MOTOR_TURN_R;
				avoid_speed			<=	P_SPEED_MID;
				if(av_timer == P_TURN_BASE_CLKS + P_TURN_STEP_CLKS*avoid_retry)
				begin
					av_timer		<=	26'd0;
					av_fsm			<=	AV_FWD;
				end
				else
					av_timer		<=	av_timer + 26'd1;
			end
			default:
				av_fsm				<=	AV_FWD;
		endcase
	end
end

endmodule
