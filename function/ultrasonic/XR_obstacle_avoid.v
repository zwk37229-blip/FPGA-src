`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:35
// Module Name: XR_obstacle_avoid
// Revision: 2.0.0
// 第二版：三路测距驱动的差速绕行。距离为mm；速度为PI内部刻度，非mm/s。
// valid_mask/sample_update：bit0前、bit1左、bit2右；更新脉冲不等于测量有效。
// 任一路无效立刻禁止运动。正常输出仅在三路可信且满足各状态净空时开放。
// 状态0等待、1巡航、2停车判断、3左原地转、4右原地转、5低速恢复、
// 6无路锁定、7故障、8减速、9左弧线、10右弧线。旧状态编号保持不变。
// 弧线两轮均向前：左绕时左轮慢，右绕时右轮慢；本次方向锁定到弧线退出。
// 距离变近立即限制速度/停车；距离变远需连续新前向样本确认，不能靠重复读缓存加速。
// 无后方传感器，不自动倒车；定时转向不等于编码器精确转角。
module XR_obstacle_avoid #(
    parameter integer P_STOP_HOLD_CLKS=2500000, // 停车至少50ms，还需收齐停车后的三路更新
    parameter integer P_TURN_MIN_CLKS=5000000, // 原地转向最短100ms
    parameter integer P_TURN_MAX_CLKS=50000000, // 原地转向上限1s
    parameter integer P_MAX_ATTEMPTS=3, // 弧线和原地转向共享重试预算，防止无限绕圈
    parameter integer P_CLEAR_SAMPLES=3, // 加速/退出绕行需要的连续新前向样本
    parameter integer P_STOP_MM=200, // 前进绝对停车线
    parameter integer P_RELEASE_MM=300, // 重新前进门限，也是弧线最低前方净空
    parameter integer P_CLEAR_MM=600, // 弧线退出/恢复确认门限
    parameter integer P_SIDE_STOP_MM=120, // 所有运动的侧向硬停车线
    parameter integer P_SIDE_OPEN_MM=450, // 选择一侧的开启门限
    parameter integer P_SIDE_TURN_MM=250, // 原地转向选中侧保持门限
    parameter integer P_CHOICE_MARGIN_MM=80, // 左右接近时保留偏好，避免抖动
    parameter integer P_SPEED_FULL=612,
    parameter integer P_SPEED_MID=408,
    parameter integer P_SPEED_LOW=204,
    parameter integer P_SPEED_TURN=306,
    parameter integer P_SLOW_ENTER_MM=600, // 巡航进入减速；接近立即生效
    parameter integer P_SLOW_EXIT_MM=700, // 减速退出门限，高于进入门限形成滞回
    parameter integer P_ARC_ENTER_MM=450, // 小于此距离尝试弧线，低于300则先停车
    parameter integer P_ARC_SIDE_MM=300, // 弧线选中侧必须始终保持至少300mm
    parameter integer P_ARC_OTHER_MM=200, // 弧线另一侧至少200mm，严于硬停车线
    parameter integer P_ARC_MAX_CLKS=100000000, // 弧线最多2s，超时停车重评估
    parameter integer P_ARC_MIN_CLKS=5000000, // 至少100ms后才确认退出
    parameter integer P_SPEED_ARC_OUTER=306 // 弧线外轮306、内轮204，均为正向
)(
    input clk_sys, input rst_n, input enable,
    input [23:0] front_mm, input [23:0] left_mm, input [23:0] right_mm,
    input [2:0] valid_mask, input [2:0] sample_update,
    output reg [3:0] motor_cmd, output [10:0] target_speed,
    output [3:0] state_code, output [3:0] attempts,
    output blocked, output fault,
    output reg [10:0] target_speed_l, output reg [10:0] target_speed_r
);
localparam WAIT_READY=0,RUN=1,STOP_DECIDE=2,TURN_LEFT=3,TURN_RIGHT=4,
           RECOVER=5,BLOCKED=6,FAULT_STOP=7,SLOW=8,ARC_LEFT=9,ARC_RIGHT=10;
reg [3:0] state,retry;
reg [31:0] timer;
reg [2:0] seen;
reg [7:0] clear_count;
reg prefer_left;
wire ready=&valid_mask;
wire sides_safe=left_mm>=P_SIDE_STOP_MM && right_mm>=P_SIDE_STOP_MM;
wire left_open=left_mm>=P_SIDE_OPEN_MM && sides_safe;
wire right_open=right_mm>=P_SIDE_OPEN_MM && sides_safe;
wire choose_left=left_open && (!right_open || left_mm>right_mm+P_CHOICE_MARGIN_MM ||
    (!(right_mm>left_mm+P_CHOICE_MARGIN_MM) && prefer_left));
wire arc_space=left_mm>=P_ARC_OTHER_MM && right_mm>=P_ARC_OTHER_MM;
wire arc_safe=front_mm>=P_RELEASE_MM && arc_space &&
    ((state==ARC_LEFT)?left_mm>=P_ARC_SIDE_MM:right_mm>=P_ARC_SIDE_MM);
assign state_code=state; assign attempts=retry;
assign blocked=state==BLOCKED; assign fault=state==FAULT_STOP;
// 保留旧单速度端口供调试兼容；实际驱动必须使用左右两个目标。
assign target_speed=(target_speed_l>target_speed_r)?target_speed_l:target_speed_r;
always @(*) begin
    motor_cmd=0;target_speed_l=0;target_speed_r=0;
    if(enable && ready && sides_safe) begin
        case(state)
        RUN,SLOW: if(front_mm>=P_STOP_MM) begin
            motor_cmd=4'b1010;
            target_speed_l=(state==RUN && front_mm>=P_SLOW_ENTER_MM)?P_SPEED_FULL:
                ((front_mm>=P_ARC_ENTER_MM)?P_SPEED_MID:P_SPEED_LOW);
            target_speed_r=target_speed_l;
        end
        RECOVER: if(front_mm>=P_RELEASE_MM) begin
            motor_cmd=4'b1010;target_speed_l=P_SPEED_LOW;target_speed_r=P_SPEED_LOW;
        end
        ARC_LEFT,ARC_RIGHT: if(arc_safe) begin
            motor_cmd=4'b1010;
            target_speed_l=(state==ARC_LEFT)?P_SPEED_LOW:P_SPEED_ARC_OUTER;
            target_speed_r=(state==ARC_LEFT)?P_SPEED_ARC_OUTER:P_SPEED_LOW;
        end
        TURN_LEFT: if(left_mm>=P_SIDE_TURN_MM && front_mm>=80) begin
            motor_cmd=4'b0110;target_speed_l=P_SPEED_TURN;target_speed_r=P_SPEED_TURN;
        end
        TURN_RIGHT: if(right_mm>=P_SIDE_TURN_MM && front_mm>=80) begin
            motor_cmd=4'b1001;target_speed_l=P_SPEED_TURN;target_speed_r=P_SPEED_TURN;
        end
        default: begin end
        endcase
    end
end
// 统一停车入口：每次停车都丢弃旧的seen，需要停车后的三路新测量。
task stop_recheck;
begin state<=STOP_DECIDE;timer<=0;seen<=0;clear_count<=0;end
endtask
always @(posedge clk_sys or negedge rst_n) begin
    if(!rst_n) begin
        state<=WAIT_READY;timer<=0;seen<=0;retry<=0;clear_count<=0;prefer_left<=1;
    end else if(!enable) begin
        state<=WAIT_READY;timer<=0;seen<=0;retry<=0;clear_count<=0;prefer_left<=1;
    end else if(state!=WAIT_READY && state!=BLOCKED && !ready) begin
        state<=FAULT_STOP;timer<=0;seen<=0;clear_count<=0;
    end else begin
        case(state)
        WAIT_READY: begin
            seen<=seen|sample_update;
            if(ready && ((seen|sample_update)==7)) begin state<=RECOVER;seen<=0;clear_count<=0;end
        end
        RUN,SLOW: begin
            if(front_mm<P_STOP_MM || !sides_safe) stop_recheck;
            else if(front_mm<P_ARC_ENTER_MM) begin
                clear_count<=0;
                if(front_mm>=P_RELEASE_MM && arc_space && (left_open || right_open) && retry<P_MAX_ATTEMPTS) begin
                    state<=choose_left?ARC_LEFT:ARC_RIGHT;prefer_left<=choose_left;
                    timer<=0;retry<=retry+1'b1;
                end else stop_recheck;
            end else if(state==RUN) begin
                if(front_mm<P_SLOW_ENTER_MM) begin state<=SLOW;clear_count<=0;end
            end else if(sample_update[0]) begin
                if(front_mm>=P_SLOW_EXIT_MM) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) begin state<=RUN;clear_count<=0;retry<=0;end
                    else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
        STOP_DECIDE: begin
            seen<=seen|sample_update;
            if(timer<P_STOP_HOLD_CLKS) timer<=timer+1'b1;
            else if((seen|sample_update)==7) begin
                seen<=0;timer<=0;clear_count<=0;
                // 近障区域300~449mm不直接恢复直行；有空间则先原地转开。
                if(front_mm>=P_ARC_ENTER_MM && sides_safe) state<=RECOVER;
                else if(retry>=P_MAX_ATTEMPTS || (!left_open && !right_open) || front_mm<80) state<=BLOCKED;
                else begin
                    retry<=retry+1'b1;prefer_left<=choose_left;
                    state<=choose_left?TURN_LEFT:TURN_RIGHT;
                end
            end
        end
        ARC_LEFT,ARC_RIGHT: begin
            timer<=timer+1'b1;
            if(!arc_safe || !sides_safe || timer>=P_ARC_MAX_CLKS-1) stop_recheck;
            else if(sample_update[0]) begin
                if(front_mm>=P_CLEAR_MM && timer>=P_ARC_MIN_CLKS) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) begin state<=RECOVER;clear_count<=0;timer<=0;end
                    else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
        TURN_LEFT,TURN_RIGHT: begin
            timer<=timer+1'b1;
            if(!sides_safe || front_mm<80 || (state==TURN_LEFT && left_mm<P_SIDE_TURN_MM) ||
                (state==TURN_RIGHT && right_mm<P_SIDE_TURN_MM) || timer>=P_TURN_MAX_CLKS-1) stop_recheck;
            else if(sample_update[0]) begin
                if(front_mm>=P_CLEAR_MM && timer>=P_TURN_MIN_CLKS) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) stop_recheck;
                    else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
        RECOVER: begin
            if(front_mm<P_RELEASE_MM || !sides_safe) stop_recheck;
            else if(front_mm<P_ARC_ENTER_MM) begin state<=SLOW;clear_count<=0;end
            else if(sample_update[0]) begin
                if(front_mm>=P_CLEAR_MM) begin
                    if(clear_count>=P_CLEAR_SAMPLES-1) begin state<=SLOW;clear_count<=0;end
                    else clear_count<=clear_count+1'b1;
                end else clear_count<=0;
            end
        end
        BLOCKED: begin end
        FAULT_STOP: if(ready) begin state<=WAIT_READY;seen<=0;clear_count<=0;end
        default: begin state<=WAIT_READY;seen<=0;timer<=0;end
        endcase
    end
end
endmodule
