`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-24 19:48
//Module Name: smg_interface
//Description: 数码管显示中间层，连接数字拆位、段码译码和位选扫描三个子模块
//Revision：1.1.0
//Revision change ： 初次优化，实例名和内部连线改名，补充注释
//                   v1.1.0----实例名和内部连线改名，补充注释
//-------------------------------
module smg_interface
(
    input CLK,
    input RSTn,
    input [23:0] Number_Sig,
    output [7:0] SMG_Data,
    output [5:0] Scan_Sig
);

    wire [3:0] digit_data;   // 当前位对应的 4bit 数字

    // 数字拆位：24bit -> 每次输出一个 4bit 数字
    XR_smg_control_module u_digit_mux
    (
        .CLK         (CLK),
        .RSTn        (RSTn),
        .Number_Sig  (Number_Sig),
        .Number_Data (digit_data)
    );

    // 段码译码：4bit 数字 -> 8bit 段码
    XR_smg_encode_module u_seg_encode
    (
        .CLK         (CLK),
        .RSTn        (RSTn),
        .Number_Data (digit_data),
        .SMG_Data    (SMG_Data)
    );

    // 位选扫描：产生 6bit 位选信号
    XR_smg_scan_module u_scan
    (
        .CLK      (CLK),
        .RSTn     (RSTn),
        .Scan_Sig (Scan_Sig)
    );

endmodule