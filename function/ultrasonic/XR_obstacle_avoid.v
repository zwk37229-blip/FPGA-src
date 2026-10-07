`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_obstacle_avoid
// Revision: 1.1.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【模块职责】
// 根据三个方向的可靠距离决定停车、前进或原地转向，是第一阶段的局部避障控制。
// 本版没有自动倒车、提前弧线绕行、地图和路径点规划，也不直接生成PWM。
// 【端口说明】
// clk_sys默认50MHz；rst_n低有效；enable只在自动避障模式4/7为1。
// front_mm/left_mm/right_mm为三个方向的毫米距离；valid_mask和sample_update按位0前、1左、2右。
// motor_cmd：0000停止，1010前进，0110原地左转，1001原地右转。
// target_speed：提供给外层左右PI的目标刻度，不是PWM百分比，也不是已标定的mm/s。
// state_code用于调试当前步骤；attempts记录本轮连续转向尝试次数。
// blocked/fault分别表示受困锁定/故障状态，不是所有停车原因的汇总。
// 【状态表】
// 0 WAIT_READY：停车，等待本自动会话内三个方向都完成过更新且当前都有效。
// 1 RUN：前方>=600目标612，400~不足600目标408，200~不足400目标204。
// 2 STOP_DECIDE：停车至少50ms，再等待进入停车后前/左/右都更新，使用新数据选路。
// 3 TURN_LEFT / 4 TURN_RIGHT：低速原地转向；不是按编码器精确角度转动。
// 5 RECOVER：前方>=300才允许低速前进，连续3次新前方结果>=600才恢复RUN。
// 6 BLOCKED：尝试耗尽、空间不足等情况下锁定停车；退出自动模式再进入才能重试。
// 7 FAULT_STOP：有数据不可信即停车；恢复后回WAIT_READY，再取得三方向更新。
// 【选路与保护】
// 候选侧>=450mm、两侧均>=120mm才允许选择；左右差超过80mm选择宽的一侧，
// 差距较小时保持上次偏好，初始偏左。斜向读数不能直接当作通道宽度。
// 选定侧<250mm、任一侧<120mm、前方<80mm或转向超时都会结束转向。
// 成功转向也先停车取得新测量，不会立刻全速前进。三个探头不覆盖车身全部扫掠空间。
// 【两层逻辑】
// 组合块决定“现在能输出什么”，条件变差可先撤销输出；时序块决定“下一步到哪个状态”。
// 这里只对当前输入组合响应，最终电机停止仍要经过外层寄存器与实际驱动器。
// 所有参数都要结合车体和速度实测，不能把阈值视为绝对安全保证。

module XR_obstacle_avoid #(
    parameter integer P_STOP_HOLD_CLKS=2500000, // 停车判断前至少等待的拍数；默认2500000拍=50ms，还必须等待三路更新。
    parameter integer P_TURN_MIN_CLKS=5000000, // 允许确认转向成功前的最短计时；5000000拍=100ms，含外层起动等待。
    parameter integer P_TURN_MAX_CLKS=50000000, // 单次转向状态的最长时间；50000000拍=1s，不是精确转角。
    parameter integer P_MAX_ATTEMPTS=3, // 连续转向最多3次；不是每3次重新无限循环。受困需退出自动后重入。
    parameter integer P_CLEAR_SAMPLES=3, // 连续开阔的前方新样本数；默认3。计数器8位，调参应保持在1~255。
    parameter integer P_STOP_MM=200, // RUN中前方<200mm禁止继续前进；正好200mm仍是低速档。
    parameter integer P_RELEASE_MM=300, // 停车后允许恢复前进的前方门槛300mm，与200mm形成恢复缓冲区。
    parameter integer P_CLEAR_MM=600, // 确认开阔门槛600mm；用于RUN高速档和连续恢复确认。
    parameter integer P_SIDE_STOP_MM=120, // 任何运动所需的两侧基本余量120mm；不足就禁止运动。
    parameter integer P_SIDE_OPEN_MM=450, // 选择某一侧开始转向的门槛450mm，不等于实际通道宽度。
    parameter integer P_SIDE_TURN_MM=250, // 已经开始转向后，所选侧的最低余量250mm；比选路门槛低以避免抖动。
    parameter integer P_CHOICE_MARGIN_MM=80, // 左右差超过80mm才因宽窄改变偏好，接近相等则保持原方向。
    parameter integer P_SPEED_FULL=612, // 本版前进较高目标612，刻度尚待标定，不能称为电机100%功率。
    parameter integer P_SPEED_MID=408, // 中速目标408，前方400~不足600mm使用。
    parameter integer P_SPEED_LOW=204, // 低速目标204，近障前进和RECOVER使用。
    parameter integer P_SPEED_TURN=306 // 原地转向目标306，左右轮方向由motor_cmd决定。
)(
    input clk_sys, input rst_n, input enable,
    input [23:0] front_mm, input [23:0] left_mm, input [23:0] right_mm,
    input [2:0] valid_mask, input [2:0] sample_update,
    output reg [3:0] motor_cmd, output reg [10:0] target_speed,
    output [3:0] state_code, output [3:0] attempts,
    output blocked, output fault
);
// 状态编码与state_code对外调试值一致；不要只看状态名推断动作，输出还受安全条件约束。
localparam WAIT_READY=0, RUN=1, STOP_DECIDE=2, TURN_LEFT=3, TURN_RIGHT=4,
           RECOVER=5, BLOCKED=6, FAULT_STOP=7;
// state保存当前步骤；retry保存连续尝试次数，只有退出会话或确认恢复RUN后才清零。
reg [3:0] state, retry;
// timer用于停车/转向计时；seen收集进入当前等待步骤后的三路更新。
reg [31:0] timer;
reg [2:0] seen;
// clear_count数的是新前方测量，不是50MHz时钟；一次不满足开阔条件就重新计数。
reg [7:0] clear_count;
// 记录上次选择；相近读数时不轻易左右切换。复位偏左不是每次强制左转。
reg prefer_left;
// 归约与：只有valid_mask三个位全为1，ready才为1。错误占位值不参与正常距离授权。
wire ready=&valid_mask;
wire sides_safe=(left_mm>=P_SIDE_STOP_MM && right_mm>=P_SIDE_STOP_MM);
wire left_open=left_mm>=P_SIDE_OPEN_MM && sides_safe;
wire right_open=right_mm>=P_SIDE_OPEN_MM && sides_safe;
// 先看左侧是否可选；右侧不可选或左侧明显宽则选左；接近相等时使用历史偏好。
wire choose_left=left_open && (!right_open ||
    left_mm>right_mm+P_CHOICE_MARGIN_MM ||
    (!(right_mm>left_mm+P_CHOICE_MARGIN_MM) && prefer_left));
assign state_code=state; assign attempts=retry;
assign blocked=(state==BLOCKED); assign fault=(state==FAULT_STOP);

// 【组合输出】默认停车，只有列出的可运动状态及距离条件全部满足才开放目标。
always @(*) begin
    motor_cmd=0; target_speed=0;
    if(enable && ready && sides_safe) begin
        case(state)
// RUN分档使用当前距离，因此输入变近时可以先降低或撤销目标，随后时序块进入停车状态。
        RUN: if(front_mm>=P_STOP_MM) begin
            motor_cmd=4'b1010;
            target_speed=(front_mm>=P_CLEAR_MM)?P_SPEED_FULL:
                         ((front_mm>=400)?P_SPEED_MID:P_SPEED_LOW);
        end
// 恢复阶段始终低速，不因单次距离变大立即跳到较高目标。
        RECOVER: if(front_mm>=P_RELEASE_MM) begin motor_cmd=4'b1010; target_speed=P_SPEED_LOW; end
// 转向时前方仍可能有障碍，所以前方使用80mm硬限制，而非要求>=200mm才能原地转动。
        TURN_LEFT: if(left_mm>=P_SIDE_TURN_MM && front_mm>=80) begin
            motor_cmd=4'b0110; target_speed=P_SPEED_TURN;
        end
        TURN_RIGHT: if(right_mm>=P_SIDE_TURN_MM && front_mm>=80) begin
            motor_cmd=4'b1001; target_speed=P_SPEED_TURN;
        end
// 非法状态回到等待就绪，输出组合块默认停车。
        default: begin motor_cmd=0; target_speed=0; end
        endcase
    end
end
// 【状态推进】每个时钟判断状态转移；最上层先处理复位、退出自动以及测量失效。
always @(posedge clk_sys or negedge rst_n) begin
    if(!rst_n) begin
        state<=WAIT_READY; timer<=0; seen<=0; retry<=0; clear_count<=0; prefer_left<=1;
// 退出自动会话清空尝试次数、样本记录及偏好。4与7互切enable仍为1，不会自动重置会话。
    end else if(!enable) begin
        state<=WAIT_READY; timer<=0; seen<=0; retry<=0; clear_count<=0; prefer_left<=1;
// WAIT_READY本来就等待可信数据；BLOCKED保持锁定。其他状态失去任一路有效性进入故障停车。
    end else if(state!=WAIT_READY && state!=BLOCKED && !ready) begin
        state<=FAULT_STOP; timer<=0; seen<=0; clear_count<=0;
    end else begin
        case(state)
// seen|sample_update把当前这一拍的新样本也算进去，避免非阻塞赋值导致漏等一拍。
        WAIT_READY: begin
            seen<=seen|sample_update;
            if(ready && ((seen|sample_update)==3'b111)) begin state<=RECOVER; seen<=0; clear_count<=0; end
        end
        RUN: if(front_mm<P_STOP_MM || !sides_safe) begin
            state<=STOP_DECIDE; timer<=0; seen<=0; clear_count<=0;
        end
// 停车等待与三路新结果两个条件都满足才能选路，不能拿进入停车前的缓存直接开始转向。
        STOP_DECIDE: begin
            seen<=seen|sample_update;
            if(timer<P_STOP_HOLD_CLKS) timer<=timer+1;
            else if((seen|sample_update)==3'b111) begin
                seen<=0; timer<=0; clear_count<=0;
// 前方已经重新可走则先低速恢复；否则检查尝试上限、候选侧和硬近障条件。
                if(front_mm>=P_RELEASE_MM && sides_safe) state<=RECOVER;
                else if(retry>=P_MAX_ATTEMPTS || (!left_open && !right_open) || front_mm<80)
                    state<=BLOCKED;
                else begin
// 真正开始一次转向才加次数，不能每个时钟或每次测量都加。
                    retry<=retry+1'b1;
                    if(choose_left) begin state<=TURN_LEFT; prefer_left<=1; end
                    else begin state<=TURN_RIGHT; prefer_left<=0; end
                end
            end
        end
// 左右转共享计时和结束规则，差别只在检查哪一侧余量以及输出方向。
        TURN_LEFT,TURN_RIGHT: begin
            timer<=timer+1;
            if(!sides_safe || front_mm<80 ||
               (state==TURN_LEFT && left_mm<P_SIDE_TURN_MM) ||
               (state==TURN_RIGHT && right_mm<P_SIDE_TURN_MM) ||
               timer>=P_TURN_MAX_CLKS-1) begin
                state<=STOP_DECIDE; timer<=0; seen<=0; clear_count<=0;
// 只有前方新结果到来才累计“连续开阔”；反复读取同一结果不会伪造多次确认。
            end else if(sample_update[0]) begin
                if(front_mm>=P_CLEAR_MM && timer>=P_TURN_MIN_CLKS) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) begin
                        state<=STOP_DECIDE; timer<=0; seen<=0; clear_count<=0;
                    end else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
// 恢复时前方又变近或侧面不足，立即回停车判断；确认开阔后才清除本轮尝试次数。
        RECOVER: begin
            if(front_mm<P_RELEASE_MM || !sides_safe) begin state<=STOP_DECIDE; timer<=0; seen<=0; clear_count<=0; end
            else if(sample_update[0]) begin
                if(front_mm>=P_CLEAR_MM) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) begin state<=RUN; retry<=0; clear_count<=0; end
                    else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
// 受困状态不自动运动，即使后来某次距离变大也不直接重启。
        BLOCKED: begin end
// 三个方向恢复有效后仍不直接行驶，而是回到WAIT_READY要求新的测量确认。
        FAULT_STOP: if(ready) begin state<=WAIT_READY; seen<=0; clear_count<=0; end
        default: begin state<=WAIT_READY; seen<=0; timer<=0; end
        endcase
    end
end
endmodule
