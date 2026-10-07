`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 15:13
// Module Name: XR_reset_sync
// Revision: 1.1.0

// 异步拉低、同步释放的低有效复位。每个真实时钟域独立例化。
// arst_n来自外部或上级复位；rst_n是本时钟域使用的复位。
// 释放需要两个同步拍，再等待P_HOLD_CLKS个有效时钟。参数必须>=1。
// 默认1024拍约20.48us（50MHz），不代替板卡电源/时钟稳定电路。
// 时钟停止时不会自行释放；arst_n拉低仍可立即使rst_n为0。
module XR_reset_sync #(parameter integer P_HOLD_CLKS=1024)(
    input clk,input arst_n,output rst_n
);
reg [1:0] release_sync;
reg [31:0] hold_count;
reg released;
always @(posedge clk or negedge arst_n) begin
    if(!arst_n)release_sync<=0;
    else release_sync<={release_sync[0],1'b1};
end
always @(posedge clk or negedge arst_n) begin
    if(!arst_n)begin hold_count<=0;released<=0;end
    else if(!release_sync[1])begin hold_count<=0;released<=0;end
    else if(!released)begin
        if(hold_count>=P_HOLD_CLKS-1)released<=1;
        else hold_count<=hold_count+1'b1;
    end
end
// 外部拉低直接撤销输出，不需要等待时钟或计数器。
assign rst_n=arst_n && released;
endmodule
