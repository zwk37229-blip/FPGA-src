`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_motor_led_process
// Revision: 1.3.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【模块职责】
// 只从不同控制来源中挑出一条“建议方向”，并延迟到时钟上升沿寄存输出。
// 本模块不测距离、不调速度、不生成PWM；XR_function会在其后执行安全检查。
// clk_sys默认50MHz；rst_n=0把motor_led清为停止码0000。
// ctrl_mode为模式：0取motor_ctrl手动码，1取hand_data手势码，
// 2取motor_Follow_Line循迹码，3取motor_Avoiding红外避障码，
// 4和7都取motor_AvoidByRadar三路超声波码。8及其他未知模式停止。
// motor_Follow_Track仅为保留接口，当前未使用，不能因此认定跟随功能已实现。
// 名字motor_led来自旧工程：这个4位值是方向码，不是PWM占空比或独立LED颜色编码。
// 手势/红外数据的编码必须符合电机方向约定，最终非法码会被功能层拒绝。

module XR_motor_led_process(
    input clk_sys,input rst_n,output reg [3:0] motor_led,
    input [3:0] ctrl_mode,input [3:0] motor_ctrl,
    input [3:0] motor_Follow_Track,input [3:0] motor_Follow_Line,
    input [3:0] motor_Avoiding,input [3:0] motor_AvoidByRadar,input [3:0] hand_data
);
// 每个时钟选择一次来源。default明确停车，不能保持上一条前进指令。
always @(posedge clk_sys or negedge rst_n)
    if(!rst_n) motor_led<=0;
    else case(ctrl_mode)
        0: motor_led<=motor_ctrl;
        1: motor_led<=hand_data;
        2: motor_led<=motor_Follow_Line;
        3: motor_led<=motor_Avoiding;
// 模式7是兼容别名，没有舵机摇头链路。
        4,7: motor_led<=motor_AvoidByRadar;
        default: motor_led<=0;
    endcase
endmodule
