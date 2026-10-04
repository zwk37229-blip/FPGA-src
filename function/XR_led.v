`timescale 1ns / 1ps
//=============================================================
//school：SUAT
//writer：jc
//Date：2026-09-27 17:54
//Module Name：XR_led
//Description：LED 显示选择模块。上电初始化阶段（init_flag=0）显示
//             初始化状态灯 init_led；初始化完成后（init_flag=1）
//             切换为电机状态灯 motor_led。输出寄存一拍，异步复位
//             全部熄灭。注：端口 ctrl_led 为旧版输入源（原版本中
//             选用 ctrl_led 的 assign 已被注释），当前逻辑不参与
//             选择，端口为保持接口兼容而原样保留。
//Revision：1.2.0  合并组合选择与寄存两级为单 always，三元式改
//             if-else 分支，4'h0 改 localparam，功能不变
//=============================================================
module XR_led
(
     input              clk_sys     //系统时钟，50MHz
    ,input              rst_n       //异步复位，低有效
    ,input  [3:0]       ctrl_led    //旧版输入源，当前未参与选择（端口保留）
    ,input  [3:0]       init_led    //初始化阶段显示的状态灯
    ,input              init_flag   //=0 显示 init_led；=1 显示 motor_led
    ,input  [3:0]       motor_led   //运行阶段电机状态灯
    ,output reg [3:0]   led         //最终输出的 4 路灯
);

//----- 局部参数 -----
localparam P_LED_OFF = 4'h0;    //复位时全部灯灭

//----- 输出选择与寄存（组合选择并入寄存级，逐拍等价于原两级写法）-----
always @(posedge clk_sys or negedge rst_n)
begin
    if(!rst_n)
        led <= P_LED_OFF;       //异步复位：全灭
    else if(!init_flag)
        led <= init_led;        //初始化阶段：显示 init_led
    else
        led <= motor_led;       //运行阶段：显示 motor_led
end

endmodule
