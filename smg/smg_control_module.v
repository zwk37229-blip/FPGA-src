`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: smg_control_module
// Revision: 1.2.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【显示数据寄存】
// CLK为系统时钟，RSTn低有效；Number_Sig为送给扫描模块的24位数据。
// send_data为实际选择的输入，Distance是暂未使用的兼容输入。
// 复位显示0，之后每个时钟锁存完整send_data，比原先只取高16位保留更多信息。
// 这是一次寄存转发，不进行毫米转厘米、十进制BCD或物理量解析。

module smg_control_module(
    input CLK,input RSTn,output reg [23:0] Number_Sig,
    input [23:0] Distance,input [23:0] send_data
);
// 非阻塞赋值使Number_Sig在时钟沿后更新；输入连续变化时，输出保持一拍的寄存关系。
always @(posedge CLK or negedge RSTn)
    if(!RSTn) Number_Sig<=0;
    else Number_Sig<=send_data;
endmodule
