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
    input  CLK,
    input  RSTn,
    output [7:0] SMG_Data,
    output [5:0] Scan_Sig,
    input  [7:0]  servo7_angle,   // 预留输入，暂未参与显示
    input  [23:0] Distance,       // 预留输入，暂未参与显示
    input  [23:0] send_data
);

    wire [23:0] display_data;     // 送给数码管显示层的 24bit 数据

    // 显示数据选择：当前选择 send_data 作为显示数据
    smg_control_module u_data_select
    (
        .CLK          (CLK),
        .RSTn         (RSTn),
        .Number_Sig   (display_data),
        .servo7_angle (servo7_angle),
        .Distance     (Distance),
        .send_data    (send_data)
    );

    // 数码管显示：拆位、段码、位选
    smg_interface u_display
    (
        .CLK        (CLK),
        .RSTn       (RSTn),
        .Number_Sig (display_data),
        .SMG_Data   (SMG_Data),
        .Scan_Sig   (Scan_Sig)
    );

endmodule