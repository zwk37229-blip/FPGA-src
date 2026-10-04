`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-23 22:03
//Module Name: XR_smg_scan_module
//Description: 数码管位选扫描模块，6 位共阳数码管每 1ms 轮流选通一位
//Revision：1.1.0
//Revision change ： 初次优化，复位位选对齐第 1 位，补充 default
//                   v1.1.0----复位位选对齐第 1 位，补充 default
//-------------------------------
module XR_smg_scan_module
(
    input CLK,
    input RSTn,
    output [5:0]Scan_Sig
);

    parameter T1MS = 16'd49999;   // 50MHz 下 1ms 计数值

    reg [15:0]rCnt;               // 1ms 计数器
    reg [3:0] rState;             // 位选状态 0~5
    reg [5:0] rScanSig;           // 6 位位选输出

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
                rState <= 4'd0;
                rScanSig <= 6'b011_111;   // 复位时选通第 1 个数码管
            end
        else
            case( rState )
                0:
                    if( rCnt == T1MS ) rState <= rState + 1'b1;
                    else rScanSig <= 6'b011_111;   // 第 1 个数码管
                1:
                    if( rCnt == T1MS ) rState <= rState + 1'b1;
                    else rScanSig <= 6'b101_111;   // 第 2 个数码管
                2:
                    if( rCnt == T1MS ) rState <= rState + 1'b1;
                    else rScanSig <= 6'b110_111;   // 第 3 个数码管
                3:
                    if( rCnt == T1MS ) rState <= rState + 1'b1;
                    else rScanSig <= 6'b111_011;   // 第 4 个数码管
                4:
                    if( rCnt == T1MS ) rState <= rState + 1'b1;
                    else rScanSig <= 6'b111_101;   // 第 5 个数码管
                5:
                    if( rCnt == T1MS ) rState <= 4'd0;
                    else rScanSig <= 6'b111_110;   // 第 6 个数码管
                default:
                    rScanSig <= 6'b111_111;        // 非法状态：全部熄灭
            endcase

    assign Scan_Sig = rScanSig;

endmodule