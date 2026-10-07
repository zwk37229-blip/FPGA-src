`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_ultrasonic_measure
// Revision: 1.1.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【模块职责】
// 本模块只负责“一次超声波测距”，不决定电机方向。三路管理器选择一个探头，
// 把它的Echo接入本模块，并给一个start脉冲。测量完成后读取done、valid、status、distance_mm。
// 输入clk_sys默认50MHz，一拍20ns；rst_n=0异步复位。
// 【端口说明】
// start：空闲时接受的测量请求，建议只拉高一个时钟；忙时请求不排队。
// echo_in：探头原始回波输入，先经两级同步。trig_out：发给所选探头的触发脉冲。
// busy：当前测量尚未结束；done：本次结束的单拍通知，正常和异常都会产生。
// valid：本次结果是否在接受范围内；不是“done为1就一定有效”。
// status：0正常，1等上升沿超时，2高电平超时，3触发前已经高，
//         4计算距离超范围，5复位后尚无结果。
// distance_mm：正常结果，单位毫米；无效用24'hEEEEEE占位，这不是一个很大的实际距离。
// 结果寄存器通常保持到下一次start；start会先清valid和distance_mm，调用者应在done时取结果。
// 【测距步骤】
// IDLE空闲 -> TRIG发触发 -> RISE等真实上升沿 -> HIGH计高电平宽度 -> IDLE。
// 计数不从“发出触发”开始，因此正常范围内的回波到达延迟不会直接变成距离。
// 每295拍约5.9us，换算为1mm；测距往返传播的系数已包含在该刻度中，不再另除以2。
// 整数除法丢弃小数部分，且未做温度补偿；接受范围不代表传感器精度。
// 【阅读时注意】
// 两个always块同时运行；<=是非阻塞赋值，同一时钟内右侧读取更新前的寄存器值。
// 两级同步降低异步输入引起亚稳态的传播风险，不是保证绝不会发生亚稳态。
// 本版没有把无回波解释为空旷，也没有固定加40mm补偿。参数时间均要求为正整数。

module XR_ultrasonic_measure #(
    parameter integer P_TRIG_CLKS=500, // 触发高电平拍数：500×20ns=10us。
    parameter integer P_TIMEOUT_CLKS=1500000, // 等上升沿、等下降沿分别使用的超时上限；1500000拍=30ms，并非两阶段合计30ms。
    parameter integer P_TICKS_PER_MM=295, // 每毫米对应的高电平拍数；必须大于0，仿真可缩放但实车需按时钟校准。
    parameter integer P_MIN_MM=40, // 允许输出的最小距离40mm；这是软件接受下限，不是硬件盲区补偿。
    parameter integer P_MAX_MM=2500 // 允许输出的最大距离2500mm；超出范围即无效。
)(
    input clk_sys, input rst_n, input start, input echo_in,
    output reg trig_out, output reg busy, output reg done,
    output reg valid, output reg [2:0] status,
    output reg [23:0] distance_mm
);
// 状态编码只供本模块使用：0空闲、1触发、2等待回波开始、3测回波宽度。
localparam IDLE=0, TRIG=1, RISE=2, HIGH=3;
reg [1:0] state;
// echo_sync[0]接收原始输入，echo_sync[1]是后一级同步值；echo_prev保存上一拍同步值。
reg [1:0] echo_sync;
reg echo_prev;
// timer用于触发持续时间和等待超时；width_cnt只用于Echo高电平宽度，不能互相混用。
reg [31:0] timer, width_cnt;
// 当前同步值高、上一拍低就是上升沿；反过来就是下降沿，各通常持续一拍。
wire rising=echo_sync[1] && !echo_prev;
wire falling=!echo_sync[1] && echo_prev;
// 将完整高电平时间换算成整数毫米。尚未结束测量时此组合值仍在变化，不应当成最终结果。
wire [31:0] measured_mm=width_cnt/P_TICKS_PER_MM;

// 【输入同步】每个系统时钟采样一次；复位将同步链清零。
always @(posedge clk_sys or negedge rst_n) begin
    if(!rst_n) begin echo_sync<=0; echo_prev<=0; end
    else begin echo_sync<={echo_sync[0],echo_in}; echo_prev<=echo_sync[1]; end
end
// 【测量状态机】触发、等待和保存结果均在系统时钟上升沿推进。
always @(posedge clk_sys or negedge rst_n) begin
    if(!rst_n) begin
        state<=IDLE; trig_out<=0; busy<=0; done<=0; valid<=0;
        status<=5; distance_mm<=24'hEEEEEE; timer<=0; width_cnt<=0;
    end else begin
// 先默认撤销完成通知；下面结束分支再置1，保证done是单拍而非一直为高。
        done<=0;
        case(state)
// 空闲才接收start。若同步Echo已高，无法把当前脉冲归属本轮，直接报告状态3。
        IDLE: begin
            trig_out<=0; busy<=0;
            if(start) begin
                valid<=0; distance_mm<=24'hEEEEEE; timer<=0; width_cnt<=0;
                if(echo_sync[1]) begin status<=3; done<=1; end
                else begin state<=TRIG; busy<=1; trig_out<=1; end
            end
        end
// 从0计到P_TRIG_CLKS-1得到规定拍数；结束时拉低Trig并单独开始等回波。
        TRIG: begin
            if(timer>=P_TRIG_CLKS-1) begin trig_out<=0; timer<=0; state<=RISE; end
            else timer<=timer+1;
        end
// 必须检测到实际0->1变化才开始计宽，不能只固定等一段时间后盲计数。
        RISE: begin
// 上升沿拍计为第1拍；以后高电平每拍加1，下降沿拍保存此前累计值。
            if(rising) begin width_cnt<=1; timer<=0; state<=HIGH; end
            else if(timer>=P_TIMEOUT_CLKS-1) begin
                status<=1; done<=1; busy<=0; state<=IDLE;
            end else timer<=timer+1;
        end
// 优先处理下降沿；正常结束再检查范围。一直不下降则超时，不能无限卡在本状态。
        HIGH: begin
            if(falling) begin
// 范围边界包含40和2500；39或2501等结果不被当作可信距离。
                if(measured_mm<P_MIN_MM || measured_mm>P_MAX_MM) begin
                    valid<=0; status<=4; distance_mm<=24'hEEEEEE;
                end else begin valid<=1; status<=0; distance_mm<=measured_mm[23:0]; end
                done<=1; busy<=0; state<=IDLE;
            end else if(timer>=P_TIMEOUT_CLKS-1) begin
                valid<=0; status<=2; done<=1; busy<=0; state<=IDLE;
            end else begin timer<=timer+1; width_cnt<=width_cnt+1; end
        end
// 非法状态恢复空闲并撤销有效性。该兜底不是一次正常测量完成通知。
        default: begin state<=IDLE; busy<=0; trig_out<=0; valid<=0; status<=5; end
        endcase
    end
end
endmodule
