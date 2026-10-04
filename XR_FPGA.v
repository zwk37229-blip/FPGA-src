`timescale 1ns / 1ps
//=============================================================
//school：SUAT
//writer：jc
//Date：2026-10-04 17:48
//Module Name：XR_FPGA
//Description：小车控制顶层汇总模块。按数据流例化初始化、串口、
//             指令解析、I2C 角度存取、功能执行与数码管显示六个
//             子模块：上电先跑 40 秒流水灯等待 WIFI 模块就绪，
//             随后串口收到的指令帧由解析模块译出模式/电机/舵机/
//             LED 命令，功能层据此驱动电机舵机与灯，测距与回传
//             数据经数码管显示。I2C 一路（EEPROM 角度存取）未
//             引出板级引脚，仅保留内部连线。
//Revision：1.1.0  顶层 17 个端口、全部内部连线与 6 处例化名
//             统一语义化改名，注释全部重写；端口连接关系与
//             整体功能均不变
//=============================================================
module XR_FPGA(
	//---- 时钟与复位 ----
	input					sys_clk,	// 系统时钟，50MHz
	input					sys_rst_n,	// 异步复位，低有效

	//---- 串口 A：调试口，经 J2 与 RK3588 通信 ----
	input					uart_a_rxd,	// 接收
	output					uart_a_txd,	// 发送

	//---- 串口 B：WIFI 模块口（收发优先级高于串口 A）----
	input					uart_b_rxd,	// 接收
	output					uart_b_txd,	// 发送

	//---- 电机与舵机 ----
	output		[3:0]		led_out,	// LED 灯
	output		[3:0]		motor_drv,	// 电机驱动，[3:2]=左轮、[1:0]=右轮
	output					motor_ena_l,// 左电机 PWM 使能
	output					motor_ena_r,// 右电机 PWM 使能
	output		[7:0]		servo_pwm,	// 8 路舵机 PWM

	//---- 传感器 ----
	input		[2:0]		ir_in,		// 红外三路：0 中、1 左、2 右
	input					echo_in,	// 超声波回波输入
	output					trig_out,	// 超声波触发输出
	output					head_led,	// 大灯

	//---- 数码管 ----
	output		[7:0]		smg_seg,	// 段选
	output		[5:0]		smg_sel		// 位选
);

//=============================================================
//  内部连线（子模块间互联）
//=============================================================

//---- 串口通道 ----
wire					uart_clk_16x;	// 波特时钟，9600×16
wire		[7:0]		rx_bit_cnt;		// 每字节接收计数，计满判一帧完成
wire		[7:0]		rx_byte;		// 收到的字节
wire		[3:0]		send_req;		// 上传请求：[3] 上传标志，[2:0] 串口选择
wire		[23:0]		uplink_data;	// 24 位上传数据（协议帧去掉首尾 FF 的 3 字节）

//---- 初始化与状态灯 ----
wire					init_done;		// 上电等待 WIFI 就绪 40 秒，完成置高
wire		[3:0]		led_boot;		// 初始化阶段流水灯
wire		[3:0]		led_cmd;		// 串口下达的 LED 状态

//---- 指令解析输出 ----
wire		[3:0]		mode_cmd;		// 运行模式码（见下）
wire		[3:0]		motor_cmd;		// 手动模式电机码
// 模式码：0000 手动  0001 跟随  0010 红外巡线  0011 红外避障
//        0100 雷达  0101 机械臂  0110 摇头  0111 超声波摇头避障

//---- 电机与舵机 ----
wire		[10:0]		speed_l;		// 左轮速度
wire		[10:0]		speed_r;		// 右轮速度
wire		[63:0]		servo_cmd;		// 串口设定的 8 路舵机角度
wire		[63:0]		servo_saved;	// EEPROM 读回的 8 路舵机角度
wire		[7:0]		servo_angle_7;	// 7 号舵机角度折算值

//---- I2C（原 EEPROM 方案，总线未引出板级引脚）----
wire		[1:0]		i2c_op;			// 读写控制：10=读、01=写
wire					i2c_scl;		// 串行时钟
wire					i2c_sda;		// 串行数据（三态）

//---- 传感回传 ----
wire		[23:0]		distance_cm;	// 超声波测距结果（mm）
wire		[3:0]		hand_keys;		// 手势键值：上 0001/下 0010/左 0100/右 1000

// 手势传感器原为预留输入，当前固定为 0
assign hand_keys = 4'b0;

//=============================================================
//  子模块例化
//=============================================================

//-------------------------------------------------------------
// 上电初始化：40 秒流水灯，等待 WIFI 模块启动
//-------------------------------------------------------------
XR_init u_init
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.init_done				(init_done		),
	.led_boot				(led_boot		)
);

//-------------------------------------------------------------
// 串口收发：A/B 两路，给出波特时钟、接收字节与帧计数
//-------------------------------------------------------------
XR_uart u_uart
(
	.sys_clk				(sys_clk		),
	.uart_a_rxd				(uart_a_rxd		),
	.uart_a_txd				(uart_a_txd		),
	.uart_b_rxd				(uart_b_rxd		),
	.uart_b_txd				(uart_b_txd		),
	.uart_c_rxd				(				),	// 第三路串口未接
	.uart_c_txd				(				),
	.sys_rst_n				(sys_rst_n		),
	.rx_byte				(rx_byte		),
	.rx_bit_cnt				(rx_bit_cnt		),
	.uart_clk_16x			(uart_clk_16x	),
	.send_req				(send_req		),
	.uplink_data			(uplink_data	),
	.init_done				(init_done		)
);

//-------------------------------------------------------------
// 指令帧解析：译出模式码、电机码、舵机角度与 LED 命令
//-------------------------------------------------------------
XR_communication u_comm
(
	.uart_clk_16x			(uart_clk_16x	),
	.rx_byte				(rx_byte		),
	.led_cmd				(led_cmd		),
	.rx_bit_cnt				(rx_bit_cnt		),
	.sys_rst_n				(sys_rst_n		),
	.mode_cmd				(mode_cmd		),
	.motor_cmd				(motor_cmd		),
	.send_req				(send_req		),
	.speed_l				(speed_l		),
	.speed_r				(speed_r		),
	.servo_cmd				(servo_cmd		),
	.i2c_op					(i2c_op			),
	.head_led				(head_led		),
	.servo_saved			(servo_saved	)
);

//-------------------------------------------------------------
// I2C 角度存取：EEPROM 读写通道（原方案已悬空，保留连线）
//-------------------------------------------------------------
XR_iic u_iic
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.i2c_op					(i2c_op			),
	.i2c_scl				(i2c_scl		),
	.i2c_sda				(i2c_sda		),
	.servo_cmd				(servo_cmd		),
	.servo_saved			(servo_saved	)
);

//-------------------------------------------------------------
// 功能执行：电机/舵机/LED 驱动与红外、超声波处理
//-------------------------------------------------------------
XR_function u_function
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.speed_l				(speed_l		),
	.speed_r				(speed_r		),
	.motor_ena_l			(motor_ena_l	),
	.motor_ena_r			(motor_ena_r	),
	.servo_cmd				(servo_cmd		),
	.servo_pwm				(servo_pwm		),
	.i2c_op					(i2c_op			),
	.servo_saved			(servo_saved	),
	.mode_cmd				(mode_cmd		),
	.motor_cmd				(motor_cmd		),
	.motor_drv				(motor_drv		),
	.led_cmd				(led_cmd		),
	.led_boot				(led_boot		),
	.init_done				(init_done		),
	.led_out				(led_out		),
	.uplink_data			(uplink_data	),
	.servo_angle_7			(servo_angle_7	),
	.distance_cm			(distance_cm	),
	.ir_in					(ir_in			),
	.echo_in				(echo_in		),
	.trig_out				(trig_out		),
	.hand_keys				(hand_keys		)
);

//-------------------------------------------------------------
// 数码管显示：段码与 6 态位选扫描
//-------------------------------------------------------------
XR_smg_interface u_smg
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.smg_seg				(smg_seg		),
	.smg_sel				(smg_sel		),
	.servo_angle_7			(servo_angle_7	),
	.distance_cm			(distance_cm	),
	.uplink_data			(uplink_data	)
);

endmodule
