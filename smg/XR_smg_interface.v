`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_smg_interface
// Revision: 1.2.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【显示连接层】
// sys_clk为系统时钟，sys_rst_n低有效；smg_seg输出段选，smg_sel输出位选。
// uplink_data为要显示的24位值：手动可能是三个速度字节，其他模式通常是前方距离。
// distance_cm保留兼容输入（实际毫米），目前没有参与数据选择。
// u_data_select把上传值寄存一拍，u_display再拆为六个4位数并扫描显示。
// 本模块不计算距离，不控制舵机，不将毫米自动转换成厘米或十进制BCD。

module XR_smg_interface(
    input sys_clk,input sys_rst_n,output [7:0] smg_seg,output [5:0] smg_sel,
    input [23:0] distance_cm,input [23:0] uplink_data
);
// display_data把数据显示选择与位选扫描隔开，使显示模块只负责如何点亮数码管。
wire [23:0] display_data;
// 保留距离输入接口，但当前实际显示源只有uplink_data，不能认为两者自动切换。
smg_control_module u_data_select(
    .CLK(sys_clk),.RSTn(sys_rst_n),.Number_Sig(display_data),
    .Distance(distance_cm),.send_data(uplink_data)
);
// 底层负责六位扫描与段码输出，不在本连接层直接逐段点灯。
smg_interface u_display(
    .CLK(sys_clk),.RSTn(sys_rst_n),.Number_Sig(display_data),.SMG_Data(smg_seg),.Scan_Sig(smg_sel)
);
endmodule
