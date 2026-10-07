`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 19:32
// Module Name: XR_motor_feedback_guard
// Revision: 1.1.0

// 【用途】有速度目标并施加持续驱动力，却长期没有编码器净位移时锁存故障。
// 无法仅凭编码器区分“车轮卡死、接线断开、编码器损坏、供电故障”，统一报告反馈超时。
// 这不是电流保护，也不能识别会伪造有效净位移的噪声；大电流还需驱动器硬件保护。
// 【触发流程】目标从0变为非0 -> 起动宽限 -> 有足够PWM且无净脉冲计时 -> 故障锁存。
// 默认50MHz：起动宽限300ms，之后连续200ms无净脉冲触发。参数均须>=1。
// PWM输入是PI输出的占空比刻度，不是每24kHz抖动的实际ena引脚！
// 低于128刻度(约6.3%)时暂停并清无脉冲计时，避免把低驱动力时静止直接判故障。
// 宽限仅在目标归零后重新计；正常速度更新、手动心跳不会不断刷新宽限。
// 【有效反馈】使用测速窗口净计数非0，而非任意A/B跳变，避免同窗口往返抖动相抵
// 后仍凭“产生过边沿”持续续命。正负计数均有效，本版不判断接线方向是否正确。
// 【清故障】只有rst_n=0能清除。停命令、切模式、后来恢复脉冲均不能自行重启。
// 上层把任一轮fault并入两轮公共门控，并清两个PI的目标与积分。
module XR_motor_feedback_guard #(
 parameter integer P_STARTUP_CLKS=15000000,
 parameter integer P_NO_PROGRESS_CLKS=10000000,
 parameter [10:0] P_MIN_PWM=11'd128
)(input clk_sys,input rst_n,input [10:0] target,input [10:0] pwm_speed,
 input window_end,input signed [15:0] ticks,
 output reg fault);
reg [31:0] startup_count,no_progress_count;
wire progress=window_end && ticks!=16'sd0;
always @(posedge clk_sys or negedge rst_n)begin
 if(!rst_n)begin startup_count<=0;no_progress_count<=0;fault<=0;end
 else if(fault)begin
  // 即使上层因故障把target清0，故障仍保持，不能形成“故障->停->清故障->再起动”循环。
  startup_count<=0;no_progress_count<=0;
 end else if(target==0)begin startup_count<=0;no_progress_count<=0;end
 else if(startup_count<P_STARTUP_CLKS)begin
  startup_count<=startup_count+1'b1;no_progress_count<=0;
 end else if(progress || pwm_speed<P_MIN_PWM)begin
  // 期限当拍恰好收到有效净位移，反馈优先，不产生误锁存。
  no_progress_count<=0;
 end else if(no_progress_count>=P_NO_PROGRESS_CLKS-1)begin
  fault<=1;
 end else no_progress_count<=no_progress_count+1'b1;
end
endmodule
