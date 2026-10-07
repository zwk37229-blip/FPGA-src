`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 16:56
// Module Name: XR_communication
// Revision: 3.0.0

// 【职责】只解释已通过CRC的完整消息，并保证每次握手都产生一条回复。
// uart_clk_16x只是保留的端口名，实际连接50MHz系统时钟。
// 回复负载第0字节CMD、第1字节结果、第2字节生效模式、第3字节命令方向。
// 结果0接受、1未知CMD、2参数错误、3类型错误、4长度错误。
// 回复“接受”不保证电机已启动：测距无效、障碍过近、换向等待仍会禁止运动。
// 【手动失联】只有合法CMD00刷新计时；灯光、坏包和未知命令都不能续命。
// 手动运动默认500ms期限，独立于回复反压计时；到期清方向/速度并锁存超时标志。
// 新合法手动命令可恢复，切入合法其他模式清标志并取消手动期限。
// 本地自动避障不依赖上位机心跳；这不是编码器断线或堵转保护。
module XR_communication #(parameter integer P_MANUAL_TIMEOUT_CLKS=25000000)(
 input uart_clk_16x,input sys_rst_n,
 output reg [3:0] led_cmd,output reg [3:0] mode_cmd,output reg [3:0] motor_cmd,
 output reg [10:0] speed_l,output reg [10:0] speed_r,output reg head_led,
 input [23:0] frame_data,input frame_valid,output frame_ready,
 input [7:0] frame_type,frame_length,frame_seq,
 output reg [31:0] ack_data,output reg [7:0] ack_seq,
 output reg ack_valid,input ack_ready,
 output reg manual_timeout,output reg [7:0] last_command_seq
);
localparam P_MOTOR_FWD=4'ha,P_MOTOR_BACK=4'h5,P_MOTOR_TURN_L=4'h6,P_MOTOR_TURN_R=4'h9,P_MOTOR_STOP=4'h0;
localparam P_SPEED_DEFAULT=11'd835,P_SPEED_MAX=11'd1020;
wire [7:0] command=frame_data[23:16],data1=frame_data[15:8];
assign frame_ready=sys_rst_n && (!ack_valid || ack_ready);
// 先把动作号解释成电机方向。LED与方向复用同一个结果，避免右前/右后灯码分歧。
function [3:0] manual_direction;
 input [7:0] action;
 begin
  case(action)
   8'h01,8'h05,8'h07:manual_direction=P_MOTOR_FWD;
   8'h02,8'h06,8'h08:manual_direction=P_MOTOR_BACK;
   8'h03,8'h09:manual_direction=P_MOTOR_TURN_L;
   8'h04,8'h0a:manual_direction=P_MOTOR_TURN_R;
   default:manual_direction=P_MOTOR_STOP;
  endcase
 end
endfunction
wire [3:0] manual_motor=manual_direction(data1);
// 差速弧线仍是两轮同方向，只降低内侧轮目标；这些刻度不是实际转速或PWM百分比。
wire [10:0] manual_left=(manual_motor==P_MOTOR_STOP)?11'd0:
 ((data1==8'h05 || data1==8'h06)?P_SPEED_DEFAULT:P_SPEED_MAX);
wire [10:0] manual_right=(manual_motor==P_MOTOR_STOP)?11'd0:
 ((data1==8'h07 || data1==8'h08)?P_SPEED_DEFAULT:P_SPEED_MAX);


wire good_mode=(data1==1 || data1==2 || data1==3 || data1==4 || data1==7 || data1==8);
wire [7:0] result=(frame_type!=8'h10)?8'd3:(frame_length!=3)?8'd4:
 (command==0)?((data1<=10)?8'd0:8'd2):
 (command==19)?(good_mode?8'd0:8'd2):
 (command==5)?((data1<=1)?8'd0:8'd2):8'd1;
wire accept=frame_valid && frame_ready;
wire manual_accept=accept && result==0 && command==0;
wire mode_accept=accept && result==0 && command==19;
reg armed;reg [31:0] age;
wire expired=armed && age>=P_MANUAL_TIMEOUT_CLKS-1;
always @(posedge uart_clk_16x or negedge sys_rst_n)begin
 if(!sys_rst_n)begin
  led_cmd<=0;mode_cmd<=0;motor_cmd<=0;speed_l<=0;speed_r<=0;head_led<=0;
  ack_data<=0;ack_seq<=0;ack_valid<=0;manual_timeout<=0;last_command_seq<=0;
  armed<=0;age<=0;
 end else begin
  if(ack_valid && ack_ready)ack_valid<=0;
  if(armed && !expired)age<=age+1'b1;
  if(accept)begin
   ack_valid<=1;ack_seq<=frame_seq;
   // 默认回复当前配置；成功的运动/模式命令则回复本拍将采用的新配置。
   ack_data<={4'b0,motor_cmd,4'b0,mode_cmd,result,command};
   if(result==0)begin
    last_command_seq<=frame_seq;
    case(command)
     0:begin
      mode_cmd<=0;motor_cmd<=manual_motor;led_cmd<=manual_motor;
      speed_l<=manual_left;speed_r<=manual_right;
      armed<=(manual_motor!=0);age<=0;manual_timeout<=0;
      ack_data<={4'b0,manual_motor,8'b0,8'b0,command};
     end
     19:begin
      mode_cmd<=data1[3:0];motor_cmd<=0;led_cmd<=0;speed_l<=2040;speed_r<=2040;
      armed<=0;age<=0;manual_timeout<=0;
      ack_data<={8'b0,data1,8'b0,command};
     end
     5:head_led<=(data1==0);
     default:begin end
    endcase
   end else if(frame_type==8'h10 && frame_length==3 && (command==0 || command==19))begin
    // 原协议错误运动参数会停车，本版继续保留这一安全行为，同时明确回复拒绝。
    mode_cmd<=0;motor_cmd<=0;led_cmd<=0;speed_l<=0;speed_r<=0;armed<=0;
    ack_data<={16'b0,result,command};
   end
  end
  // 放在命令处理之后，确保同拍灯光/错误包/回复阻塞不能覆盖到期停车。
  // 同拍合法运动心跳或合法切模式具有明确优先权，不产生一拍假超时。
  if(expired && !manual_accept && !mode_accept)begin
   motor_cmd<=0;led_cmd<=0;speed_l<=0;speed_r<=0;armed<=0;manual_timeout<=1;
   if(accept)ack_data<={8'b0,4'b0,mode_cmd,result,command};
  end
 end
end
endmodule
