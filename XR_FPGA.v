`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_FPGA
// Revision: 1.3.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【整机顶层】
// 本文件对应芯片最外层接口，端口名称应与XR_FPGA.cst约束一致。
// 数据流：串口收字节 -> u_comm命令解析 -> u_function运动执行；
// u_function的上传值同时交给u_uart和u_smg显示。
// 【硬件端口】
// sys_clk=50MHz；sys_rst_n低有效。uart_a/b_rxd为接收，txd为发送；第三路UART没有外接。
// motor_drv[3:2]左轮方向、[1:0]右轮方向；motor_ena_l/r为左右PWM。
// led_out为四个板载LED，head_led为车灯；smg_seg为数码管段选，smg_sel为六位位选。
// ir_in为旧三路红外输入，当前约束部分接板上按键，不能仅凭名字当成真实循迹传感器。
// echo_in/trig_out：前方，Echo=Y17/P7.33、Trig=Y16/P7.34。
// echo_left/trig_left：左前，Echo=R19/P7.24、Trig=P19/P7.23。
// echo_right/trig_right：右前，Echo=U21/P7.26、Trig=T21/P7.25。
// 探头供电按实际规格，5V Echo必须转换为FPGA允许的电平；3.3V约束不会自动转换外部电压。
// enc_l_a/b、enc_r_a/b为左右轮A/B输入，对应P10.11~14。
// 【兼容与预留】
// 舵机和专用角度EEPROM已删除；没有启动WiFi配置模块，init_done直接置1。
// hand_keys固定为0，所以当前没有真实手势输入。
// 位置输出和独立实测速度端口在顶层没有外接；速度在功能层还用于遥测，
// 位置无人使用则可能被综合优化掉，不能把实例存在当作导航已经实现。

module XR_FPGA(

	input					sys_clk,
	input					sys_rst_n,

	input					uart_a_rxd,
	output					uart_a_txd,

	input					uart_b_rxd,
	output					uart_b_txd,

	output		[3:0]		led_out,
	output		[3:0]		motor_drv,
	output					motor_ena_l,
	output					motor_ena_r,

	input		[2:0]		ir_in,
	input					echo_in,
	input echo_left,
	input echo_right,
	output trig_left,
	output trig_right,
	output					trig_out,
	output					head_led,

	output		[7:0]		smg_seg,
	output		[5:0]		smg_sel,

	input					enc_l_a,
	input					enc_l_b,
	input					enc_r_a,
	input					enc_r_b
);

// 【串口层内部连线】rx_bit_cnt用于单字节采样；uplink_data是去掉头尾FF后的三个数据字节。
wire					uart_clk_16x;
wire		[7:0]		rx_bit_cnt;
wire		[7:0]		rx_byte;
wire		[3:0]		send_req;
wire		[23:0]		uplink_data;

wire					init_done;
wire		[3:0]		led_boot;
// 初始化流程已移除，直接允许正常运行；led_boot只在LED模块选择启动显示时才使用。
assign init_done		= 1'b1;
assign led_boot		= 4'b0010;
wire		[3:0]		led_cmd;

// mode_cmd选择控制来源；motor_cmd只承载手动方向，自动方向在功能层生成。
wire		[3:0]		mode_cmd;
wire		[3:0]		motor_cmd;

// 串口目标刻度不等于实际轮速；PI输出和编码器反馈在u_function内部形成闭环。
wire		[10:0]		speed_l;
wire		[10:0]		speed_r;

// 保留distance_cm旧名，实际单位为毫米，不能再乘10后当作毫米。
wire		[23:0]		distance_cm;
wire		[3:0]		hand_keys;

// 当前没有手势硬件输入，固定为停止码0，避免悬空造成随机方向。
assign hand_keys = 4'b0;

// 【串口收发】第三路接收固定为1（UART空闲电平），不让未使用输入悬空。
XR_uart u_uart
(
	.sys_clk				(sys_clk		),
	.uart_a_rxd				(uart_a_rxd		),
	.uart_a_txd				(uart_a_txd		),
	.uart_b_rxd				(uart_b_rxd		),
	.uart_b_txd				(uart_b_txd		),
	.uart_c_rxd                (1'b1),
	.uart_c_txd				(				),
	.sys_rst_n				(sys_rst_n		),
	.rx_byte				(rx_byte		),
	.rx_bit_cnt				(rx_bit_cnt		),
	.uart_clk_16x			(uart_clk_16x	),
	.send_req				(send_req		),
	.uplink_data			(uplink_data	),
	.init_done				(init_done		)
);

// 【完整帧解析】只在收到有效尾FF后更新运动、模式或车灯命令。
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
	.head_led				(head_led		)
);

// 【运动与感知】三个探头持续轮询；任何模式的运动都要经过这里的统一安全检查。
XR_function u_function
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.speed_l				(speed_l		),
	.speed_r				(speed_r		),
	.motor_ena_l			(motor_ena_l	),
	.motor_ena_r			(motor_ena_r	),
	.mode_cmd				(mode_cmd		),
	.motor_cmd				(motor_cmd		),
	.motor_drv				(motor_drv		),
	.led_cmd				(led_cmd		),
	.led_boot				(led_boot		),
	.init_done				(init_done		),
	.led_out				(led_out		),
	.uplink_data			(uplink_data	),
	.distance_cm			(distance_cm	),
	.ir_in					(ir_in			),
	.echo_in				(echo_in		),
	.echo_left(echo_left),
	.echo_right(echo_right),
	.trig_left(trig_left),
	.trig_right(trig_right),
	.trig_out				(trig_out		),
	.hand_keys				(hand_keys		),
	.enc_l_a				(enc_l_a		),
	.enc_l_b				(enc_l_b		),
	.enc_r_a				(enc_r_a		),
	.enc_r_b				(enc_r_b		),
	.pos_x					(				),
	.pos_y					(				),
	.pos_theta				(				),
	.meas_speed_l			(				),
	.meas_speed_r			(				)
);

// 【数码管】显示上传的24位值，不再拼舵机角度；当前没有额外十进制单位换算。
XR_smg_interface u_smg
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(sys_rst_n		),
	.smg_seg				(smg_seg		),
	.smg_sel				(smg_sel		),
	.distance_cm			(distance_cm	),
	.uplink_data			(uplink_data	)
);

endmodule
