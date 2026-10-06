`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：jc
//Date：2026-10-06 20:49
//Module Name: XR_communication
//Description: 串口指令解析器。负责把收到的字节组装成 FF-XX-XX-XX-FF 数据帧并
//             翻译成各执行机构的控制量：手动电机（10 种动作）、8 路舵机角度、
//             角度存/取 EEPROM（i2c_op 请求）、工作模式切换、大灯开关。
//             帧组装：rx_bit_cnt==152 时取样 rx_byte，FF 复位字节索引，3 个数据字节
//             依次装入 rx_buf[0..2]；译码每个时钟执行（不受 rx_bit_cnt 门控）。
//             led_cmd 为旧版指示灯输出（XR_led 已改用 motor_led），保留端口。
//Revision：1.3.0
//Revision change：v1.3.0----右前/右后(07/08) 的 led_cmd 与电机码统一：
//                            右前 0110→1010、右后 1001→0101，仅改 LED 显示
//                            一致性，电机动作与速度不变
//                   v1.2.0----指令分发 if-else 链改为 case 结构并全常量命名；
//                            8 路舵机 case 项合并为按通道号计算字节位；
//                            帧组装分支合并、内部信号改名、注释全部重写
//-------------------------------
//
//==================== 端口说明 ====================
// uart_clk_16x        通信时钟（uart_clk_16x，153.6kHz）
// rx_byte     串口收到的字节（来自 WiFi/UART）
// led_cmd   灯状态（已废弃，XR_led 已改用 motor_led）
// rx_bit_cnt        帧内计数，rx_bit_cnt==152 表示一帧收完
// sys_rst_n      复位，低电平有效
// mode_cmd  工作模式（送给 XR_motor_led_process 仲裁）
// motor_cmd 手动模式的电机码（前进/后退/左转/右转）
// send_req  发送模式（bit3:上传标志 0=问候串 1=数据包; bit0:uart0使能）
// speed_l    左轮速度（0~2047，占空比=speed/2048）
// speed_r    右轮速度（0~2047）
// servo_cmd 8 路舵机角度（每 8 位一路，共 8 路）
// i2c_op     EEPROM 读写请求（10=读, 01=写, 00=空闲）
// head_led       大灯
// servo_saved   从 EEPROM 读回的舵机角度
//====================================================
module XR_communication     //负责翻译接受到的字节
(
	 input				uart_clk_16x			// 通信时钟（uart_clk_16x，153.6kHz）
	,input 		[7:0] 	rx_byte		// 串口收到的字节（来自 WiFi/UART）
	,output	reg	[3:0]	led_cmd	// 灯状态（已废弃，XR_led 已改用 motor_led）
	,input		[7:0]	rx_bit_cnt			// 帧内计数，rx_bit_cnt==152 表示一帧收完
	,input				sys_rst_n		// 复位，低电平有效
	,output	reg	[3:0]	mode_cmd	// 工作模式（送给 XR_motor_led_process 仲裁）
	,output	reg	[3:0]	motor_cmd	// 手动模式的电机码（前进/后退/左转/右转）
	,output	reg	[3:0]	send_req	// 发送模式（bit3:上传标志 0=问候串 1=数据包; bit0:uart0使能）
	,output	reg	[10:0]	speed_l		// 左轮速度（0~2047，占空比=speed/2048）
	,output	reg	[10:0]	speed_r		// 右轮速度（0~2047）
	,output	reg	[63:0]	servo_cmd	// 8 路舵机角度（每 8 位一路，共 8 路）
	,output	reg	[1:0]	i2c_op		// EEPROM 读写请求（10=读, 01=写, 00=空闲）
	,output	reg			head_led		// 大灯
	,input		[63:0]	servo_saved	// 从 EEPROM 读回的舵机角度
);

//---- 帧协议常量 ----
localparam	P_FRAME_TAIL	= 8'hFF;		// 包头/包尾
localparam	P_FRAME_END_CNT	= 8'd152;		// 帧收完时的 rx_bit_cnt 值
localparam	P_BUF_LAST_IDX	= 2'd2;			// 数据缓冲区末位索引

//---- 帧头（rx_buf[0]）指令编码 ----
localparam	P_CMD_MANUAL		= 8'h00;	// 手动控制小车
localparam	P_CMD_SERVO			= 8'h01;	// 手动控制 8 路舵机
localparam	P_CMD_SAVE_ANGLE	= 8'h32;	// 角度存入 EEPROM
localparam	P_CMD_LOAD_ANGLE	= 8'h33;	// 从 EEPROM 读回角度
localparam	P_CMD_MODE_SWITCH	= 8'h13;	// 工作模式切换
localparam	P_CMD_HEADLIGHT		= 8'h05;	// 大灯开关

//---- 手动动作（rx_buf[1]）编码 ----
localparam	P_MOVE_FWD		= 8'h01;	// 前进
localparam	P_MOVE_BACK		= 8'h02;	// 后退
localparam	P_MOVE_TURN_L	= 8'h03;	// 左转
localparam	P_MOVE_TURN_R	= 8'h04;	// 右转
localparam	P_MOVE_STOP		= 8'h00;	// 停止
localparam	P_MOVE_FWD_L	= 8'h05;	// 左前
localparam	P_MOVE_BACK_L	= 8'h06;	// 左后
localparam	P_MOVE_FWD_R	= 8'h07;	// 右前
localparam	P_MOVE_BACK_R	= 8'h08;	// 右后

//---- 电机指令码 ----
localparam	P_MOTOR_FWD		= 4'b1010;	// 前进
localparam	P_MOTOR_BACK	= 4'b0101;	// 后退
localparam	P_MOTOR_TURN_L	= 4'b0110;	// 左转
localparam	P_MOTOR_TURN_R	= 4'b1001;	// 右转
localparam	P_MOTOR_STOP	= 4'b0000;	// 停止

//---- 速度档位 ----
localparam	P_SPEED_DEFAULT	= 11'd835;		// 复位后的默认速度
localparam	P_SPEED_MAX		= 11'd1020;		// 直线/转弯满速档
localparam	P_SPEED_RESET	= 11'd2040;		// 模式切换时的速度档
localparam	P_SPEED_STOP	= 11'd0;		// 停车

//---- 模式切换（rx_buf[1]）编码与对应的 mode_cmd 值 ----
localparam	P_CMDM_FOLLOW		= 8'h01;	// 跟随（手势）
localparam	P_CMDM_LINE			= 8'h02;	// 红外巡线
localparam	P_CMDM_IR_AVOID		= 8'h03;	// 红外避障
localparam	P_CMDM_RADAR		= 8'h04;	// 超声波避障
localparam	P_CMDM_WAVE			= 8'h07;	// 超声波摇头避障
localparam	P_CMDM_RADAR_MODE	= 8'h08;	// 雷达模式

localparam	P_MODE_MANUAL		= 4'b0000;	// 手动
localparam	P_MODE_FOLLOW		= 4'b0001;	// 跟随
localparam	P_MODE_LINE			= 4'b0010;	// 红外巡线
localparam	P_MODE_IR_AVOID		= 4'b0011;	// 红外避障
localparam	P_MODE_RADAR		= 4'b0100;	// 超声波避障
localparam	P_MODE_WAVE			= 4'b0111;	// 超声波摇头避障
localparam	P_MODE_RADAR_MODE	= 4'b1000;	// 雷达

//---- 舵机通道（rx_buf[1]）编码与角度上限 ----
localparam	P_SERVO_CH1	= 8'h01;
localparam	P_SERVO_CH2	= 8'h02;
localparam	P_SERVO_CH3	= 8'h03;
localparam	P_SERVO_CH4	= 8'h04;
localparam	P_SERVO_CH5	= 8'h05;
localparam	P_SERVO_CH6	= 8'h06;
localparam	P_SERVO_CH7	= 8'h07;	// 云台 1
localparam	P_SERVO_CH8	= 8'h08;	// 云台 2
localparam	P_SERVO_MAX	= 8'd180;	// 角度上限（>=180 拒写）

//---- 大灯（rx_buf[1]）编码 ----
localparam	P_LIGHT_ON	= 8'h00;	// 开灯
localparam	P_LIGHT_OFF	= 8'h01;	// 关灯

//---- 其余常量 ----
localparam	P_LED_OFF		= 4'b0000;	// 灯全灭
localparam	P_I2C_IDLE		= 2'b00;	// i2c 空闲
localparam	P_I2C_WRITE		= 2'b01;	// i2c 写（存角度）
localparam	P_I2C_READ		= 2'b10;	// i2c 读（取角度）
localparam	P_SEND_IDLE		= 4'b0001;	// 发送问候串
localparam	P_SEND_UPLOAD	= 4'b1001;	// 发送数据包

/*********************************************************************
  register
**********************************************************************/
reg	[1:0] 				byte_idx;
reg [7:0] 	rx_buf[2:0];

/*********************************************************************
 帧组装：FF-XX-XX-XX-FF，去掉包头、包尾，取出 3 个数据字节
**********************************************************************/
always @(posedge uart_clk_16x or negedge sys_rst_n)
begin
	if(!sys_rst_n)
	begin
		rx_buf[0]	<=	P_FRAME_TAIL;
		rx_buf[1]	<=	P_FRAME_TAIL;
		rx_buf[2]	<=	P_FRAME_TAIL;
		byte_idx	<=	2'd0;
	end
	else if(rx_bit_cnt == P_FRAME_END_CNT)	// 仅在一帧收完时取样
	begin
		if(rx_byte == P_FRAME_TAIL)
			byte_idx	<=	2'd0;	// 包头/包尾 FF：字节索引复位
		else
		begin
			rx_buf[byte_idx]	<=	rx_byte;
			// 收满 3 字节后索引回绕，否则指向下一个字节位
			byte_idx	<=	(byte_idx == P_BUF_LAST_IDX) ? 2'd0 : byte_idx + 2'd1;
		end
	end
end

/*********************************************************************
 指令译码：每个时钟按 rx_buf[0] 分发（不受 rx_bit_cnt 门控，原设计如此）
**********************************************************************/
always @(posedge uart_clk_16x or negedge sys_rst_n)
begin
	if(!sys_rst_n)
	begin
		led_cmd	<=	P_LED_OFF;
		motor_cmd	<=	P_MOTOR_STOP;
		speed_l		<=	P_SPEED_DEFAULT;	// 复位后默认低速
		speed_r		<=	P_SPEED_DEFAULT;
		i2c_op		<=	P_I2C_READ;		// 上电先读回 EEPROM 中的角度
		mode_cmd	<=	P_MODE_MANUAL;
		send_req	<=	P_SEND_IDLE;
	end
	else
	begin
		// 读请求期间每个时钟回读角度。此句在舵机写分支之前：
		// 同一拍若又收到舵机写指令，被写的那个字节以写指令为准。
		if(i2c_op[1])
			servo_cmd	<=	servo_saved;

		case(rx_buf[0])
			//---- 手动控制小车运动 ----
			P_CMD_MANUAL:
			begin
				i2c_op		<=	P_I2C_IDLE;
				send_req	<=	P_SEND_IDLE;
				case(rx_buf[1])
					P_MOVE_FWD		: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end	// 前进
					P_MOVE_BACK		: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end	// 后退
					P_MOVE_TURN_L	: begin led_cmd <= P_MOTOR_TURN_L;	motor_cmd <= P_MOTOR_TURN_L;	speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end	// 左转
					P_MOVE_TURN_R	: begin led_cmd <= P_MOTOR_TURN_R;	motor_cmd <= P_MOTOR_TURN_R;	speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end	// 右转
					P_MOVE_STOP		: begin led_cmd <= P_MOTOR_STOP;	motor_cmd <= P_MOTOR_STOP;		speed_l <= P_SPEED_STOP;	speed_r <= P_SPEED_STOP;	end	// 停止
					P_MOVE_FWD_L	: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_DEFAULT;	speed_r <= P_SPEED_MAX;		end	// 左前
					P_MOVE_BACK_L	: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_DEFAULT;	speed_r <= P_SPEED_MAX;		end	// 左后
					P_MOVE_FWD_R	: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_DEFAULT;	end	// 右前
					P_MOVE_BACK_R	: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_DEFAULT;	end	// 右后
					default			: begin led_cmd <= P_MOTOR_STOP;	motor_cmd <= P_MOTOR_STOP;		speed_l <= P_SPEED_STOP;	speed_r <= P_SPEED_STOP;	end	// 其余：停止
				endcase
			end

			//---- 手动控制 8 路舵机 ----
			P_CMD_SERVO:
			begin
				i2c_op		<=	P_I2C_IDLE;
				send_req	<=	P_SEND_IDLE;
				if(rx_buf[2] < P_SERVO_MAX)	// 角度上限校验，超限不写入
				begin
					case(rx_buf[1])
						P_SERVO_CH1,
						P_SERVO_CH2,
						P_SERVO_CH3,
						P_SERVO_CH4,
						P_SERVO_CH5,
						P_SERVO_CH6,
						P_SERVO_CH7,
						P_SERVO_CH8:
						begin
							led_cmd						<=	rx_buf[1][3:0];	// 低 4 位即通道号
							servo_cmd[rx_buf[1]*8-1 -: 8]	<=	rx_buf[2];			// 写入对应字节
						end
						default	: led_cmd <= P_LED_OFF;	// 通道号越界只清灯
					endcase
				end
			end

			//---- 存储角度到 EEPROM ----
			P_CMD_SAVE_ANGLE:
			begin
				i2c_op		<=	P_I2C_WRITE;	// 发起一次写
				send_req	<=	P_SEND_IDLE;
			end

			//---- 从 EEPROM 读回并归位角度 ----
			P_CMD_LOAD_ANGLE:
			begin
				i2c_op		<=	P_I2C_READ;		// 发起一次读
				send_req	<=	P_SEND_IDLE;
			end

			//---- 模式切换开关 ----
			P_CMD_MODE_SWITCH:
			begin
				i2c_op		<=	P_I2C_IDLE;
				speed_l		<=	P_SPEED_RESET;
				speed_r		<=	P_SPEED_RESET;
				case(rx_buf[1])
					P_CMDM_FOLLOW		: begin mode_cmd <= P_MODE_FOLLOW;		send_req <= P_SEND_IDLE;	end	// 跟随模式，手势控制
					P_CMDM_LINE			: begin mode_cmd <= P_MODE_LINE;		send_req <= P_SEND_IDLE;	end	// 红外巡线模式
					P_CMDM_IR_AVOID		: begin mode_cmd <= P_MODE_IR_AVOID;	send_req <= P_SEND_IDLE;	end	// 红外避障模式
					P_CMDM_RADAR		: begin mode_cmd <= P_MODE_RADAR;		send_req <= P_SEND_UPLOAD;	end	// 超声波避障模式
					P_CMDM_WAVE			: begin mode_cmd <= P_MODE_WAVE;		send_req <= P_SEND_UPLOAD;	end	// 超声波摇头避障
					P_CMDM_RADAR_MODE	: begin mode_cmd <= P_MODE_RADAR_MODE;	send_req <= P_SEND_UPLOAD;	end	// 雷达模式
					default				: begin mode_cmd <= P_MODE_MANUAL;	motor_cmd <= P_MOTOR_STOP;	speed_l <= P_SPEED_STOP;	speed_r <= P_SPEED_STOP;	end	// 其余：回手动并停车
				endcase
			end

			//---- 大灯开关 ----
			P_CMD_HEADLIGHT:
			begin
				i2c_op		<=	P_I2C_IDLE;
				send_req	<=	P_SEND_IDLE;
				case(rx_buf[1])
					P_LIGHT_ON	: head_led <= 1'b1;		// 开灯
					P_LIGHT_OFF	: head_led <= 1'b0;		// 关灯
				endcase
			end

			//---- 未知帧头：全部保持 ----
			default: ;
		endcase
	end
end

endmodule
