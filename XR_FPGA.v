`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 16:56
// Module Name: XR_FPGA
// Revision: 1.6.0
// Revision change: 接入完整状态、CRC消息、指令回复及手动失联停车。
//=============================================================
// 【整机顶层】
// 本文件对应芯片最外层接口，端口名称应与XR_FPGA.cst约束一致。
// 数据流：串口收字节/组完整帧 -> CRC完整消息握手 -> u_comm解释命令 -> u_function运动执行；
// 完整状态交给u_uart；旧24位显示值仅交给u_smg。
// 【硬件端口】
// sys_clk=50MHz；sys_rst_n低有效。只保留uart_a_rxd/txd：B13接收、C13发送。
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
// 位置输出没有外接；左右实测速度与安全目标完整接入状态报告，
// 位置无人使用则可能被综合优化掉，不能把实例存在当作导航已经实现。

module XR_FPGA(

	input					sys_clk,
	input					sys_rst_n,

	input					uart_a_rxd,
	output					uart_a_txd,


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

// 外部sys_rst_n只进入复位同步器。运动/测距/显示使用system_rst_n。
// 所有活动逻辑统一sys_clk，直接共用system_rst_n，不保留串口域复位别名。
wire system_rst_n;
XR_reset_sync u_reset_sys(.clk(sys_clk),.arst_n(sys_rst_n),.rst_n(system_rst_n));

// 【串口层连线】仅用完整帧data/valid/ready，单路不需要来源或仲裁选择。
wire [23:0] frame_data;
wire frame_valid,frame_ready;
wire [7:0] frame_type,frame_length,frame_seq,ack_seq,last_command_seq;
wire [31:0] ack_data,crc_errors,format_errors,rx_timeouts,rx_overflows;
wire ack_valid,ack_ready,manual_timeout;
wire [23:0] distance_left,distance_right;
wire [10:0] measured_l,measured_r,target_l,target_r;
wire [2:0] sensor_valid;
wire [3:0] avoid_state;
wire [8:0] sensor_status;
wire [15:0] motion_faults;
// 通信诊断位8~10是“复位以来出现过”，位7是尚未恢复的手动失联停车。
wire [15:0] all_faults=motion_faults | {5'b0,(format_errors!=0 || rx_timeouts!=0),
 (rx_overflows!=0),(crc_errors!=0),manual_timeout,7'b0};
// 毫秒计数自然32位回绕。仅用于运行时间观察，不参与安全计时。
reg [15:0] millisecond_divider;reg [31:0] uptime_ms;
always @(posedge sys_clk or negedge system_rst_n)begin
 if(!system_rst_n)begin millisecond_divider<=0;uptime_ms<=0;end
 else if(millisecond_divider==49999)begin millisecond_divider<=0;uptime_ms<=uptime_ms+1'b1;end
 else millisecond_divider<=millisecond_divider+1'b1;
end
// 【状态负载】低字节先发，多字节整数小端。FFFF表示当前距离无效，绝非65535mm。
wire [15:0] front_report=sensor_valid[0]?distance_cm[15:0]:16'hffff;
wire [15:0] left_report=sensor_valid[1]?distance_left[15:0]:16'hffff;
wire [15:0] right_report=sensor_valid[2]?distance_right[15:0]:16'hffff;
wire [223:0] status_data={uptime_ms,8'h01,last_command_seq,7'b0,sensor_status,
 5'b0,sensor_valid,4'b0,motor_drv,5'b0,target_r,5'b0,target_l,
 5'b0,measured_r,5'b0,measured_l,right_report,left_report,front_report,
 all_faults,4'b0,avoid_state,4'b0,mode_cmd};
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

// 【单路收发】A口沿用原引脚，完整帧直接交给命令解释器。
XR_uart u_uart(
 .sys_clk(sys_clk),.sys_rst_n(system_rst_n),
 .uart_a_rxd(uart_a_rxd),.uart_a_txd(uart_a_txd),.status_data(status_data),
 .frame_data(frame_data),.frame_valid(frame_valid),.frame_ready(frame_ready),
 .frame_type(frame_type),.frame_length(frame_length),.frame_seq(frame_seq),
 .ack_data(ack_data),.ack_seq(ack_seq),.ack_valid(ack_valid),.ack_ready(ack_ready),
 .crc_error_count(crc_errors),.format_error_count(format_errors),
 .timeout_count(rx_timeouts),.overflow_count(rx_overflows)
);

// 【命令解释】沿用旧时钟端口名，但连接的是50MHz系统时钟。
XR_communication u_comm(
 .uart_clk_16x(sys_clk),.sys_rst_n(system_rst_n),
 .led_cmd(led_cmd),.mode_cmd(mode_cmd),.motor_cmd(motor_cmd),
 .speed_l(speed_l),.speed_r(speed_r),.head_led(head_led),
 .frame_data(frame_data),.frame_valid(frame_valid),.frame_ready(frame_ready),
 .frame_type(frame_type),.frame_length(frame_length),.frame_seq(frame_seq),
 .ack_data(ack_data),.ack_seq(ack_seq),.ack_valid(ack_valid),.ack_ready(ack_ready),
 .manual_timeout(manual_timeout),.last_command_seq(last_command_seq)
);

// 红外外部输入也先两级同步，SDC仅豁免引脚进入同步链的异步路径。
reg [2:0] ir_meta,ir_sync;
always @(posedge sys_clk or negedge system_rst_n)begin
 if(!system_rst_n)begin ir_meta<=0;ir_sync<=0;end
 else begin ir_meta<=ir_in;ir_sync<=ir_meta;end
end

// 【运动与感知】三个探头持续轮询；任何模式的运动都要经过这里的统一安全检查。
XR_function u_function
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(system_rst_n	),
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
	.ir_in					(ir_sync			),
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
	.meas_speed_l(measured_l),.meas_speed_r(measured_r),
    .distance_left(distance_left),.distance_right(distance_right),
    .sensor_valid(sensor_valid),.avoid_state(avoid_state),
    .target_speed_l(target_l),.target_speed_r(target_r),
    .sensor_status_report(sensor_status),.fault_flags(motion_faults)
);

// 【数码管】显示上传的24位值，不再拼舵机角度；当前没有额外十进制单位换算。
XR_smg_interface u_smg
(
	.sys_clk				(sys_clk		),
	.sys_rst_n				(system_rst_n	),
	.smg_seg				(smg_seg		),
	.smg_sel				(smg_sel		),
	.distance_cm			(distance_cm	),
	.uplink_data			(uplink_data	)
);

endmodule
