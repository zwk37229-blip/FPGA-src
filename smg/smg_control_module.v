`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-26 11:53
//Module Name: smg_control_module
//Description: 数码管显示数据选择模块，当前选择 send_data 作为显示数据
//Revision：1.1.0
//Revision change ： 初次优化，删除未使用的 BCD 计数逻辑，输出改为寄存器端口
//                   v1.1.0----删除未使用的 BCD 计数逻辑，输出改为寄存器端口
//-------------------------------
module smg_control_module
(
    input  CLK,
    input  RSTn,
    output reg [23:0] Number_Sig,
    input  [7:0]  servo7_angle,   // 预留输入，暂未参与显示
    input  [23:0] Distance,       // 预留输入，暂未参与显示
    input  [23:0] send_data
);

    // 显示数据选择：
    // 高 8 位补 0，取 send_data 的高 16 位，低 8 位不显示。
    // 若后续要显示舵机角度 + 距离，可改为：
    // Number_Sig <= {8'h03, servo7_angle, Distance[7:0]};
    always @ ( posedge CLK or negedge RSTn )
        if( !RSTn )
            Number_Sig <= 24'd0;
        else
            Number_Sig <= {8'h00, send_data[23:8]};

endmodule