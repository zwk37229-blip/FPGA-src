`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-24 19:26
//Module Name: XR_smg_control_module
//Description: 数码管位选扫描模块，将 24bit 数拆成 6 个 4bit 数字，每 1ms 输出一位
//Revision：1.1.0
//Revision change ： 初次优化，状态寄存器改为 3bit，输出改为寄存器端口
//                   v1.1.0----状态寄存器改为 3bit，输出改为寄存器端口
//-------------------------------
module XR_smg_control_module
(
    input  CLK,
    input  RSTn,
    input  [23:0] Number_Sig,
    output reg [3:0] Number_Data
);

    parameter T1MS = 16'd49999;   // 50MHz 下 1ms 计数值

    reg [15:0] rCnt;              // 1ms 计数器
    reg [2:0]  rState;            // 数字位选择状态 0~5

    always @ ( posedge CLK or negedge RSTn )
        if( !RSTn )
            rCnt <= 16'd0;
        else if( rCnt == T1MS )
            rCnt <= 16'd0;
        else
            rCnt <= rCnt + 1'b1;

    always @ ( posedge CLK or negedge RSTn )
        if( !RSTn )
            begin
                rState <= 3'd0;
                Number_Data <= 4'd0;
            end
        else if( rCnt == T1MS )
            begin
                if( rState == 3'd5 )
                    rState <= 3'd0;
                else
                    rState <= rState + 1'b1;
            end
        else
            case( rState )
                3'd0 : Number_Data <= Number_Sig[23:20];   // 第 1 位数码管
                3'd1 : Number_Data <= Number_Sig[19:16];   // 第 2 位数码管
                3'd2 : Number_Data <= Number_Sig[15:12];   // 第 3 位数码管
                3'd3 : Number_Data <= Number_Sig[11:8];    // 第 4 位数码管
                3'd4 : Number_Data <= Number_Sig[7:4];     // 第 5 位数码管
                3'd5 : Number_Data <= Number_Sig[3:0];     // 第 6 位数码管
                default : Number_Data <= 4'd0;             // 非法状态：输出 0
            endcase

endmodule