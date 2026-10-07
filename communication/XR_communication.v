`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_communication
// Revision: 1.4.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【模块职责】
// 从串口接收层提供的字节中组装FF-CMD-D1-D2-FF五字节帧，只在尾FF到达后执行。
// 不负责物理串口位采样，也不直接产生电机PWM。数据字段仍不能包含FF，没有CRC或转义。
// 【端口说明】
// uart_clk_16x：串口16倍采样时钟；sys_rst_n：低有效复位。
// rx_byte：已接收字节；rx_bit_cnt：接收单个字节的采样计数，152表示该字节可以取用，
// 不是“整个五字节帧已完成”。byte_seen防止计数152保持多拍时重复取同一字节。
// mode_cmd：功能模式；motor_cmd：手动方向建议；speed_l/r：左右目标刻度。
// led_cmd：旧LED控制接口；send_req：沿用旧发送选择编码，1为空闲选择、9为数据上传选择，
// 具体是否发包还取决于XR_uart；head_led：车灯，复位关闭。
// 【协议命令】
// CMD=00：手动运动，D1选择动作，执行时切回手动，所以停止命令可以退出自动避障。
// 动作00停车、01前进、02后退、03/04原地左右转、05~08双轮同向差速弧线、
// 09/0A显式原地左右转。D2当前不参与这些动作计算。
// CMD=13：切模式，D1=1手势、2循迹、3红外避障、4/7三探头避障、8距离数据模式。
// CMD=05：D1=0开灯，1关灯。旧CMD=01/32/33及未知命令忽略，不能改变运动。
// 【限制】
// 等完整帧提交避免半帧提前执行，但没有校验和，仍不能发现所有数据损坏。
// 没有帧间超时，未完成的帧可能保留等待；FF可用于重新对齐。
// 部分保留localparam已不参与当前分支，例如P_SPEED_DEFAULT不是现行复位速度；以执行代码为准。

module XR_communication(
    input uart_clk_16x,input [7:0] rx_byte,input [7:0] rx_bit_cnt,input sys_rst_n,
    output reg [3:0] led_cmd,output reg [3:0] mode_cmd,output reg [3:0] motor_cmd,
    output reg [3:0] send_req,output reg [10:0] speed_l,output reg [10:0] speed_r,
    output reg head_led
);
localparam	P_FRAME_TAIL	= 8'hFF;
// 以下沿用协议常量；P_FRAME_END_CNT=152是单字节采样时刻，不是整帧完成通知。
localparam	P_FRAME_END_CNT	= 8'd152;
localparam	P_BUF_LAST_IDX	= 2'd2;
localparam	P_CMD_MANUAL		= 8'h00;
localparam	P_CMD_MODE_SWITCH	= 8'h13;
localparam	P_CMD_HEADLIGHT		= 8'h05;
localparam	P_MOVE_FWD		= 8'h01;
localparam	P_MOVE_BACK		= 8'h02;
localparam	P_MOVE_TURN_L	= 8'h03;
localparam	P_MOVE_TURN_R	= 8'h04;
localparam	P_MOVE_STOP		= 8'h00;
localparam	P_MOVE_FWD_L	= 8'h05;
localparam	P_MOVE_BACK_L	= 8'h06;
localparam	P_MOVE_FWD_R	= 8'h07;
localparam	P_MOVE_BACK_R	= 8'h08;
localparam P_MOVE_SPIN_L = 8'h09;
localparam P_MOVE_SPIN_R = 8'h0A;
localparam	P_MOTOR_FWD		= 4'b1010;
localparam	P_MOTOR_BACK	= 4'b0101;
localparam	P_MOTOR_TURN_L	= 4'b0110;
localparam	P_MOTOR_TURN_R	= 4'b1001;
localparam	P_MOTOR_STOP	= 4'b0000;
localparam	P_SPEED_DEFAULT	= 11'd835;
localparam	P_SPEED_MAX		= 11'd1020;
localparam	P_SPEED_RESET	= 11'd2040;
localparam	P_SPEED_STOP	= 11'd0;
localparam	P_CMDM_FOLLOW		= 8'h01;
localparam	P_CMDM_LINE			= 8'h02;
localparam	P_CMDM_IR_AVOID		= 8'h03;
localparam	P_CMDM_RADAR		= 8'h04;
localparam	P_CMDM_WAVE			= 8'h07;
localparam	P_CMDM_RADAR_MODE	= 8'h08;
localparam	P_MODE_MANUAL		= 4'b0000;
localparam	P_MODE_FOLLOW		= 4'b0001;
localparam	P_MODE_LINE			= 4'b0010;
localparam	P_MODE_IR_AVOID		= 4'b0011;
localparam	P_MODE_RADAR		= 4'b0100;
localparam	P_MODE_WAVE			= 4'b0111;
localparam	P_MODE_RADAR_MODE	= 4'b1000;
localparam	P_LIGHT_ON	= 8'h00;
localparam	P_LIGHT_OFF	= 8'h01;
localparam	P_LED_OFF		= 4'b0000;
localparam	P_SEND_IDLE		= 4'b0001;
localparam	P_SEND_UPLOAD	= 4'b1001;
// frame_idx：0等头FF，1收CMD，2收D1，3收D2，4核对尾FF。
reg [2:0] frame_idx;
// 三个字段先缓存；data2当前保留用于结构对齐，现有运动命令没有使用它。
reg [7:0] command,data1,data2;
// 同一字节只处理一次：离开计数152后才允许下一次取字节。
reg byte_seen;
// 解析和命令寄存器在串口时钟域更新；本次注释不改变原工程跨时钟连接方式。
always @(posedge uart_clk_16x or negedge sys_rst_n) begin
// 复位为手动停车，左右目标0；并非旧代码中的默认835。
    if(!sys_rst_n) begin
        frame_idx<=0; command<=0; data1<=0; data2<=0; byte_seen<=0;
        led_cmd<=0; mode_cmd<=0; motor_cmd<=0; speed_l<=0; speed_r<=0;
        send_req<=4'b0001; head_led<=0;
    end else begin
// 接收计数离开字节完成位置，解除上一字节的取用标记。
        if(rx_bit_cnt!=152) byte_seen<=0;
        if(rx_bit_cnt==152 && !byte_seen) begin
            byte_seen<=1;
// 只有收到一个新字节才推进帧状态；空闲的时钟不会重复执行旧命令。
            case(frame_idx)
// 第0步等FF；其他噪声字节丢弃。
            0: if(rx_byte==8'hFF) frame_idx<=1;
// 第1步收CMD；连续FF保持在等CMD，不把FF当命令。
            1: if(rx_byte!=8'hFF) begin command<=rx_byte; frame_idx<=2; end
// 第2步收D1；提前出现FF视为重新遇到帧头。
            2: if(rx_byte==8'hFF) frame_idx<=1; else begin data1<=rx_byte; frame_idx<=3; end
// 第3步收D2；这里仅缓存，仍没有执行运动。
            3: if(rx_byte==8'hFF) frame_idx<=1; else begin data2<=rx_byte; frame_idx<=4; end
// 第4步必须是尾FF才提交；尾字节错误则本帧不执行，回到找帧头。
            4: begin
                frame_idx<=0;
                if(rx_byte==8'hFF) begin
                    case(command)
// 完整手动帧先退出自动模式；下面动作表设置方向与目标，最终仍受功能层安全裁决。
                    P_CMD_MANUAL: begin
                        mode_cmd<=P_MODE_MANUAL; send_req<=P_SEND_IDLE;
// 左右弧线的两轮同方向、速度不同；原地转向是两轮反方向，不能混为一谈。
case(data1)
					P_MOVE_FWD		: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end
					P_MOVE_BACK		: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end
					P_MOVE_TURN_L	: begin led_cmd <= P_MOTOR_TURN_L;	motor_cmd <= P_MOTOR_TURN_L;	speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end
					P_MOVE_TURN_R	: begin led_cmd <= P_MOTOR_TURN_R;	motor_cmd <= P_MOTOR_TURN_R;	speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_MAX;		end
					P_MOVE_STOP		: begin led_cmd <= P_MOTOR_STOP;	motor_cmd <= P_MOTOR_STOP;		speed_l <= P_SPEED_STOP;	speed_r <= P_SPEED_STOP;	end
					P_MOVE_FWD_L	: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_DEFAULT;	speed_r <= P_SPEED_MAX;		end
					P_MOVE_BACK_L	: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_DEFAULT;	speed_r <= P_SPEED_MAX;		end
					P_MOVE_FWD_R	: begin led_cmd <= P_MOTOR_FWD;		motor_cmd <= P_MOTOR_FWD;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_DEFAULT;	end
					P_MOVE_BACK_R	: begin led_cmd <= P_MOTOR_BACK;	motor_cmd <= P_MOTOR_BACK;		speed_l <= P_SPEED_MAX;		speed_r <= P_SPEED_DEFAULT;	end
					P_MOVE_SPIN_L : begin led_cmd <= P_MOTOR_TURN_L; motor_cmd <= P_MOTOR_TURN_L; speed_l <= P_SPEED_MAX; speed_r <= P_SPEED_MAX; end
					P_MOVE_SPIN_R : begin led_cmd <= P_MOTOR_TURN_R; motor_cmd <= P_MOTOR_TURN_R; speed_l <= P_SPEED_MAX; speed_r <= P_SPEED_MAX; end
					default			: begin led_cmd <= P_MOTOR_STOP;	motor_cmd <= P_MOTOR_STOP;		speed_l <= P_SPEED_STOP;	speed_r <= P_SPEED_STOP;	end
				endcase
                    end
// 切模式先撤销旧手动方向，避免新模式误继承。自动速度在功能层由avoid_speed覆盖。
                    P_CMD_MODE_SWITCH: begin
                        motor_cmd<=0; led_cmd<=0;
                        speed_l<=P_SPEED_RESET; speed_r<=P_SPEED_RESET;
                        case(data1)
                            1: begin mode_cmd<=1; send_req<=P_SEND_IDLE; end
                            2: begin mode_cmd<=2; send_req<=P_SEND_IDLE; end
                            3: begin mode_cmd<=3; send_req<=P_SEND_IDLE; end
                            4: begin mode_cmd<=4; send_req<=P_SEND_UPLOAD; end
// 旧模式7仅兼容编号，不再转动探头；和模式4共用同一个三路避障会话。
                            7: begin mode_cmd<=7; send_req<=P_SEND_UPLOAD; end
// 模式8上传前方距离，功能层把此模式视为不可运动。
                            8: begin mode_cmd<=8; send_req<=P_SEND_UPLOAD; end
                            default: begin mode_cmd<=0; speed_l<=0; speed_r<=0; send_req<=P_SEND_IDLE; end
                        endcase
                    end
// 只改变车灯，不退出自动或重写电机方向；D1=0开灯，D1=1关灯。
                    P_CMD_HEADLIGHT: begin
                        if(data1==0) head_led<=1;
                        else if(data1==1) head_led<=0;
                    end

// 旧角度命令和未知CMD完整收到后仍无动作，保持现有运动/模式。
                    default: begin end
                    endcase
                end
            end
            default: frame_idx<=0;
            endcase
        end
    end
end
endmodule
