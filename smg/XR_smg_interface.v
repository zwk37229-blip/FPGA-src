`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-26 11:59
//Module Name: XR_smg_interface
//Description: 数码管显示顶层，连接显示数据选择和数码管显示中间层
//Revision：1.1.0
//Revision change ： 初次优化，实例名和内部连线改名，补充注释
//                   v1.1.0----实例名和内部连线改名，补充注释
//-------------------------------
module XR_smg_interface
(
    input  sys_clk,
    input  sys_rst_n,
    output [7:0] smg_seg,
    output [5:0] smg_sel,
    input  [7:0]  servo_angle_7,   // 预留输入，暂未参与显示
    input  [23:0] distance_cm,       // 预留输入，暂未参与显示
    input  [23:0] uplink_data
);

    wire [23:0] display_data;     // 送给数码管显示层的 24bit 数据

    // 显示数据选择：当前选择 uplink_data 作为显示数据
    smg_control_module u_data_select
    (
        .CLK          (sys_clk),
        .RSTn         (sys_rst_n),
        .Number_Sig   (display_data),
        .servo7_angle (servo_angle_7),
        .Distance     (distance_cm),
        .send_data    (uplink_data)
    );

    // 数码管显示：拆位、段码、位选
    smg_interface u_display
    (
        .CLK        (sys_clk),
        .RSTn       (sys_rst_n),
        .Number_Sig (display_data),
        .SMG_Data   (smg_seg),
        .Scan_Sig   (smg_sel)
    );

endmodule