`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 14:19
// Module Name: XR_ultrasonic
// Revision: 2.0.1
// Revision change: 仅完善中文注释和阅读结构，功能、端口、参数数值均不变。
//=============================================================
// 【模块职责】
// 管理三个固定探头，持续获取正前、左前、右前距离。这里不直接控制电机，
// 也不控制舵机；运动决策在XR_obstacle_avoid中完成。
// 三个探头复用一个XR_ultrasonic_measure核心，一次只允许一个探头发Trig。
// 【端口与通道约定】
// clk_sys：50MHz系统时钟；rst_n：低有效复位。
// USE/UST：保留的前方Echo/Trig名字；echo_left/trig_left：左前；echo_right/trig_right：右前。
// Distance：前方毫米距离；distance_left/right：左右前毫米距离。
// valid_mask[0/1/2]分别对应前/左/右，同时检查测量是否正常以及数据是否过期。
// sample_update[0/1/2]是对应方向“本轮完成”的单拍脉冲；异常完成也会置位，因此必须结合valid_mask。
// status_codes[2:0]前，[5:3]左，[8:6]右，含义见单路测距模块；状态0也可能因年龄过大而失效。
// age_front/left/right：距最近一次完成（包括失败）经过的系统时钟拍数，不是毫秒。
// send_data：前方完整24位结果，无舵机角度拼包；无效距离统一输出EEEEEE占位。
// 【轮询过程】
// phase 0、1、2、3依次选择通道0、1、0、2，即前 -> 左 -> 前 -> 右。
// 默认槽间隔60ms，所以正常轮询下前方约120ms更新一次，左右各约240ms一次。
// 复位后先等待一个槽间隔再发首次触发，三个方向就绪前上层保持停车。
// 若核心尚忙或完成通知尚未处理，槽计数保持到允许发起，实际间隔可更长。
// 【数据有效性】
// good记录最近测量是否成功；ages记录完成后经过多少拍。二者都满足才有效。
// 缓存不因开始新测量立即失效，而是到异常完成或年龄达到上限时失效。
// 300ms年龄上限大于默认侧向240ms周期；调整调度参数时需同步考虑最坏更新延迟。
// 无回波不等价于无限远；开阔无反射目标时本版可能保守停车。

module XR_ultrasonic #(
    parameter integer P_SLOT_CLKS=3000000, // 相邻测量请求的最小槽间隔；3000000拍=60ms，用于错开探头发声。
    parameter integer P_STALE_CLKS=15000000, // 数据年龄上限；15000000拍=300ms，达到此值即不再授权运动。
    parameter integer P_TRIG_CLKS=500, // 传给单路核心的触发脉冲长度；默认10us。
    parameter integer P_TIMEOUT_CLKS=1500000, // 传给核心的每阶段等待超时；默认30ms。
    parameter integer P_TICKS_PER_MM=295, // 高电平拍数到毫米的换算系数；默认295。
    parameter integer P_MIN_MM=40, // 单路正常距离的软件接受下限；默认40mm。
    parameter integer P_MAX_MM=2500 // 单路正常距离的软件接受上限；默认2500mm。
)(
    input clk_sys, input rst_n,
    input USE, input echo_left, input echo_right,
    output UST, output trig_left, output trig_right,
    output [23:0] Distance, output [23:0] distance_left, output [23:0] distance_right,
    output [23:0] send_data,
    output [2:0] valid_mask, output reg [2:0] sample_update,
    output [8:0] status_codes,
    output [31:0] age_front, output [31:0] age_left, output [31:0] age_right
);
// phase是四步轮询位置；active_channel是本次已锁定的探头，测量期间不能随意改变。
reg [1:0] phase, active_channel;
// 槽计数达到门槛后可保持等待，直到核心空闲；start寄存器提供单拍请求。
reg [31:0] slot_cnt;
reg start;
// 核心的busy/done防止重入；core_valid/status/distance必须作为同一轮结果一起接收。
wire core_trig, busy, done, core_valid;
wire [2:0] core_status;
wire [23:0] core_distance;
// 四步轮询映射为三个物理通道：0=前、1=左、2=右。前方出现两次以提高更新频率。
wire [1:0] next_channel=(phase==1)?2'd1:((phase==3)?2'd2:2'd0);
// 回波多路选择器：只把本次探头送入核心，另外两路不能改变本次距离。
wire selected_echo=(active_channel==0)?USE:((active_channel==1)?echo_left:echo_right);
// 把核心的单路触发移到相应输出位；任意时刻最多一个输出为高。
wire [2:0] trigger_bus=core_trig?(3'b001<<active_channel):3'b000;
assign {trig_right,trig_left,UST}=trigger_bus;
// 三个数组统一以[0]=前、[1]=左、[2]=右索引，保存每轮结果而非连续原始输入。
reg [23:0] distances[0:2];
reg [31:0] ages[0:2];
reg [2:0] statuses[0:2];
// good不是最终有效性：成功结果放久了也不可靠，还要结合ages判断。
reg [2:0] good;
// 这里是组合检查，年龄一达到上限即变无效，不必再等新一轮测量完成。
assign valid_mask={good[2] && ages[2]<P_STALE_CLKS,
                   good[1] && ages[1]<P_STALE_CLKS,
                   good[0] && ages[0]<P_STALE_CLKS};
// 对外屏蔽无效缓存：仍保留内部历史值，但距离端口用EEEEEE占位，禁止解释成空旷。
assign Distance=valid_mask[0]?distances[0]:24'hEEEEEE;
assign distance_left=valid_mask[1]?distances[1]:24'hEEEEEE;
assign distance_right=valid_mask[2]?distances[2]:24'hEEEEEE;
assign send_data=Distance;
// 状态与年龄分别输出：status描述最后一次测量，valid_mask描述现在是否还能使用。
assign status_codes={statuses[2],statuses[1],statuses[0]};
assign age_front=ages[0]; assign age_left=ages[1]; assign age_right=ages[2];
// 实例化唯一测距核心；参数在此透传，三路使用相同计时和距离接受范围。
XR_ultrasonic_measure #(
    .P_TRIG_CLKS(P_TRIG_CLKS), .P_TIMEOUT_CLKS(P_TIMEOUT_CLKS),
    .P_TICKS_PER_MM(P_TICKS_PER_MM), .P_MIN_MM(P_MIN_MM), .P_MAX_MM(P_MAX_MM)
) u_measure (
    .clk_sys(clk_sys),.rst_n(rst_n),.start(start),.echo_in(selected_echo),
    .trig_out(core_trig),.busy(busy),.done(done),.valid(core_valid),
    .status(core_status),.distance_mm(core_distance)
);
// for循环在综合中展开为三路寄存器更新，不是软件逐个花时间执行。
integer i;
// 【轮询时序】调度与三路缓存更新在一个时钟块中完成，互相保持通道对应。
always @(posedge clk_sys or negedge rst_n) begin
    if(!rst_n) begin
        phase<=0; active_channel<=0; slot_cnt<=0; start<=0; good<=0; sample_update<=0;
        for(i=0;i<3;i=i+1) begin distances[i]<=24'hEEEEEE; ages[i]<=0; statuses[i]<=5; end
    end else begin
// 默认清脉冲，只有发请求或收结果那一拍置位。
        start<=0; sample_update<=0;
// 年龄只增加到上限就保持，避免计数回绕后把很旧的数据误认为新鲜。
        for(i=0;i<3;i=i+1) if(ages[i]<P_STALE_CLKS) ages[i]<=ages[i]+1;

// 到槽门槛仍需确认busy/start/done均为低，避免重复启动或抢在结果入库前换通道。
        if(slot_cnt<P_SLOT_CLKS-1) slot_cnt<=slot_cnt+1;
        else if(!busy && !start && !done) begin
            slot_cnt<=0; active_channel<=next_channel; start<=1;
        end
// 核心完成后，同拍保存距离、成功标记、状态并清年龄；无效结果也必须覆盖旧成功标记。
        if(done) begin
            distances[active_channel]<=core_distance;
            good[active_channel]<=core_valid;
            ages[active_channel]<=0;
            statuses[active_channel]<=core_status;
            sample_update[active_channel]<=1;
// 只有本轮真正结束才推进轮询。两位加法从3自然回到0。
            phase<=phase+1'b1;
        end
    end
end
endmodule
