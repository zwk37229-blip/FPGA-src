`timescale 1ns / 1ps
//=============================================================
// school: SUAT
// writer: jc
// Date: 2026-10-07 19:32
// Module Name: XR_function
// Revision: 1.8.0
// Revision change: 两轮无净脉冲保护；任一轮故障锁存后统一停车并报告原因。
//=============================================================
// 【模块职责与阅读顺序】
// 这里把传感器、避障决策、模式选择、编码器测速、PI和电机连接起来。
// 建议按“XR_ultrasonic -> u_avoid -> 模式选择 -> clearance安全检查 ->
// 方向切换等待 -> 左右目标 -> u_pid_l/r -> XR_motor”的顺序阅读。
// 【端口说明】
// sys_clk为50MHz系统时钟，sys_rst_n为低有效复位。
// speed_l/r为手动等非自动模式给出的速度目标，不是实测速度或最终PWM。
// mode_cmd：0手动、1手势、2循迹、3红外避障、4及7三路超声波避障；其他模式不允许运动。
// motor_cmd是手动方向码；motor_drv是最终方向；motor_ena_l/r是左右PWM输出。
// ir_in是三路红外输入；hand_keys为手势控制码。具体是否接真实探头还要看约束与硬件。
// echo_in/trig_out是前探头；echo_left/trig_left、echo_right/trig_right是左右前探头。
// distance_cm保留旧名字，但单位实际是毫米！distance_left/right同样是毫米。
// sensor_valid按位0前、1左、2右；avoid_state是自动避障当前步骤，编码见XR_obstacle_avoid。
// enc_l_a/b、enc_r_a/b是左右轮正交编码器；meas_speed_l/r为PI换算的幅值刻度。
// pos_x/y为Q16毫米数，读数除65536得到毫米；pos_theta接口约定Q16圈。
// 里程计仍需实车标定；位置接口存在不等于自主导航已经可靠。
// led_cmd保留旧控制端口；led_boot/init_done供LED选择启动显示；led_out为板上LED。
// uplink_data为24位上传内容：手动是压缩速度遥测，其他模式是前方完整距离。
// 【统一停车】
// 所有模式均要求三路距离可信及当前动作余量满足，单接一个探头也不能手动启动。
// safe_dir=0会清零左右PI目标；电机PWM输入额外直接置零，避免等待下次测速窗口。
// 原地转向没有后方全覆盖，手动后退也没有后方距离保护，不能宣称全方向防撞。
// 【方向切换】
// 起动或方向变化先停止，等待默认50ms后再开放；这只是定时等待，不是检测车轮已停稳。
// 本文件与避障模块各有部分距离门槛，后续调参必须同步检查，不能只改一处。

module XR_function #(
    parameter integer P_RAMP_CLKS=500000, // 自动模式正常调速间隔10ms；紧急停车绕过限速
    parameter integer P_RAMP_UP=32, // 每次上调32内部刻度
    parameter integer P_RAMP_DOWN=64, // 每次下调64内部刻度
    parameter integer P_FEEDBACK_STARTUP_CLKS=15000000, // 目标非零后起动宽限300ms
    parameter integer P_FEEDBACK_TIMEOUT_CLKS=10000000, // 宽限后驱动持续且无净脉冲200ms
    parameter [10:0] P_FEEDBACK_MIN_PWM=11'd128, // 只在驱动力达到此刻度时判无反馈
    parameter integer P_DIRECTION_HOLD_CLKS=2500000 // 起动/换向时的零输出等待；默认2500000拍=50ms，参数须>=1。
)(
    input sys_clk, input sys_rst_n,
    input [10:0] speed_l, input [10:0] speed_r,
    output motor_ena_l, output motor_ena_r,
    input [3:0] mode_cmd, input [3:0] motor_cmd,
    output [3:0] motor_drv,
    input [3:0] led_cmd, input [3:0] led_boot, input init_done,
    output [3:0] led_out, output [23:0] uplink_data,
    output [23:0] distance_cm,
    input [2:0] ir_in, input echo_in, output trig_out,
    input echo_left, input echo_right, output trig_left, output trig_right,
    input [3:0] hand_keys,
    input enc_l_a, input enc_l_b, input enc_r_a, input enc_r_b,
    output signed [31:0] pos_x, output signed [31:0] pos_y,
    output [15:0] pos_theta,
    output [10:0] meas_speed_l, output [10:0] meas_speed_r,
    output [23:0] distance_left, output [23:0] distance_right,
    output [2:0] sensor_valid, output [3:0] avoid_state,
    // 遥测只读端口，不改变原运动裁决；fault_flags各位定义见下方赋值。
    output [10:0] target_speed_l,target_speed_r,
    output [8:0] sensor_status_report,output [15:0] fault_flags
);
// mode_led是模式选择器建议方向；mode_radar来自避障FSM，还不是最终motor_drv。
wire [3:0] mode_led, mode_line, mode_ir_avoid, mode_radar;
// avoid_speed是自动目标；motor_speed_l/r是安全检查之后真正送PI的目标。
wire [10:0] avoid_speed, avoid_speed_l, avoid_speed_r, motor_speed_l, motor_speed_r;
// pwm_speed_l/r是PI算出的驱动力刻度，与目标速度、实测速度三个概念不要混淆。
wire [10:0] pwm_speed_l, pwm_speed_r;
// 累计编码脉冲暂保留；ticks_l/r为上个窗口净脉冲，带正负方向。
wire [31:0] pos_l_cnt,pos_r_cnt;
wire signed [15:0] ticks_l,ticks_r;
// 左右解码器同钟同复位、窗口参数相同，默认节拍同步；分别给左右PI，里程计取左节拍。
wire win_end_l,win_end_r;
// 编码器首次同步初始化期间禁止所有模式运动；不把尚未就绪误当成零轮速。
wire enc_ready_l,enc_ready_r;
wire [31:0] enc_invalid_l,enc_invalid_r;
wire enc_step_l,enc_step_r;
// 反馈故障只有系统复位可解除；通信心跳、切模式、传感器恢复都不能绕过。
wire feedback_fault_l,feedback_fault_r;
wire feedback_fault=feedback_fault_l || feedback_fault_r;
wire [23:0] radar_data;
// 新结果脉冲不能单独证明测量成功；sensor_valid同时考虑测量状态及数据年龄。
wire [2:0] sample_update;
wire [8:0] sensor_status;
wire [3:0] attempts;
wire avoid_blocked,avoid_fault;
// 旧模式7兼容映射到三路策略，已经没有舵机摇头；模式8只上传而不运动。
wire auto_mode=(mode_cmd==4 || mode_cmd==7);
wire known_mode=(mode_cmd==0 || mode_cmd==1 || mode_cmd==2 || mode_cmd==3 || auto_mode);
// 【红外输入处理】计算循迹和红外避障方向，不负责超声波测距或最终安全裁决。
XR_IR XR_IR_inst (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),.IR(ir_in),
    .motor_Follow_Line(mode_line),.motor_Avoiding(mode_ir_avoid)
);
// 【持续感知】不受自动模式开关控制，手动期间也轮询，为后续切入自动准备数据。
XR_ultrasonic XR_ultrasonic_inst (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),.USE(echo_in),.UST(trig_out),
    .echo_left(echo_left),.echo_right(echo_right),
    .trig_left(trig_left),.trig_right(trig_right),
    .Distance(distance_cm),.distance_left(distance_left),.distance_right(distance_right),
    .send_data(radar_data),.valid_mask(sensor_valid),.sample_update(sample_update),
    .status_codes(sensor_status),.age_front(),.age_left(),.age_right()
);
// 【自动决策】仅自动模式运行；退出自动会话复位其状态。目标与方向仍要过全局安全检查。
XR_obstacle_avoid u_avoid (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),.enable(auto_mode),
    .front_mm(distance_cm),.left_mm(distance_left),.right_mm(distance_right),
    .valid_mask(sensor_valid),.sample_update(sample_update),
    .motor_cmd(mode_radar),.target_speed(avoid_speed),
    .target_speed_l(avoid_speed_l),.target_speed_r(avoid_speed_r),
    .state_code(avoid_state),.attempts(attempts),.blocked(avoid_blocked),.fault(avoid_fault)
);
// 【模式选择】先挑建议方向；保留的跟随预留输入接0，避免悬空。
XR_motor_led_process XR_motor_led_process_inst (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),.ctrl_mode(mode_cmd),
    .motor_ctrl(motor_cmd),.hand_data(hand_keys),.motor_Follow_Track(4'b0),
    .motor_Follow_Line(mode_line),.motor_Avoiding(mode_ir_avoid),
    .motor_AvoidByRadar(mode_radar),.motor_led(mode_led)
);

// 只接受已定义的四种运动码；0000和其他非法码均不获得运动授权。
wire allowed_code=(mode_led==4'b1010 || mode_led==4'b0101 ||
                   mode_led==4'b0110 || mode_led==4'b1001);
// 【距离裁决】三路都有效、左右>=120mm是共同条件；前进还需前方>=200mm；
wire clearance=enc_ready_l && enc_ready_r && (&sensor_valid) && distance_left>=120 && distance_right>=120 &&
// 左转还需左>=250且前>=80，右转对称。后退分支没有后方检测，只通过共同条件。
               ((mode_led==4'b1010)?distance_cm>=200:
                ((mode_led==4'b0110)?(distance_left>=250 && distance_cm>=80):
                 ((mode_led==4'b1001)?(distance_right>=250 && distance_cm>=80):1'b1)));
// 不认识的模式、非法方向或距离条件不满足，统统把建议方向变成停止请求。
wire [3:0] requested_dir=(known_mode && allowed_code && clearance && !feedback_fault)?mode_led:4'b0;

// 【只读状态】故障位是当前条件，不是凭空推断出的硬件损坏。
// bit0~2前/左/右无效(含过期)，3/4编码器未初始化，5避障受阻，6避障故障，
// bit11有合法运动请求但距离安全门槛不满足；bit12起动/换向等待。
// bit7~10留给顶层通信诊断；bit13/14为左/右驱动期间无净脉冲故障(锁存)，不区分断线或堵转。
assign target_speed_l=motor_speed_l;
assign target_speed_r=motor_speed_r;
assign sensor_status_report=sensor_status;
assign fault_flags={1'b0,feedback_fault_r,feedback_fault_l,(requested_dir!=0 && safe_dir==0),
 (known_mode && allowed_code && enc_ready_l && enc_ready_r && (&sensor_valid) && !clearance),
 4'b0,avoid_fault,avoid_blocked,!enc_ready_r,!enc_ready_l,~sensor_valid};

// drive_dir为已经通过等待的方向；last_request保存等待中的请求，direction_timer计其稳定时长。
reg [3:0] drive_dir,last_request;
reg [31:0] direction_timer;
// 【换向等待】先处理停止，再处理新方向，最后才允许等待计满后启用。
always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n) begin drive_dir<=0; last_request<=0; direction_timer<=0; end
// 停止请求优先清方向和计时；故障解除后的起动也必须重新等待。
    else if(requested_dir==0) begin drive_dir<=0; last_request<=0; direction_timer<=0; end
// 新方向一来先撤销旧方向并重新计时；等待中又改方向也从头开始。
    else if(requested_dir!=last_request) begin
        drive_dir<=0; last_request<=requested_dir; direction_timer<=0;
    end else if(drive_dir!=requested_dir) begin
        if(direction_timer>=P_DIRECTION_HOLD_CLKS-1) drive_dir<=requested_dir;
        else direction_timer<=direction_timer+1;
    end
end
// 请求一变化，此组合比较即可撤销旧方向授权，不必等drive_dir下拍更新。
wire [3:0] safe_dir=(drive_dir==requested_dir)?drive_dir:4'b0;
// 零方向必然对应零速度目标，不能出现“方向已停车但PI还一直追非零速度”。
// 第二版自动模式速度斜坡。手动目标保持原接口行为；方向变化仍先停车50ms。
// 同为1010前进时只改变左右目标，不触发换向等待，所以弧线不会先停再走。
reg [31:0] ramp_timer;
reg [10:0] ramp_l,ramp_r;
function [10:0] ramp_step;
    input [10:0] current_value,desired;
    begin
        if(desired>current_value)
            ramp_step=(desired-current_value>P_RAMP_UP)?current_value+P_RAMP_UP:desired;
        else
            ramp_step=(current_value-desired>P_RAMP_DOWN)?current_value-P_RAMP_DOWN:desired;
    end
endfunction
always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n) begin ramp_timer<=0;ramp_l<=0;ramp_r<=0;end
    else if(!auto_mode || safe_dir==0 || mode_radar==0) begin
        ramp_timer<=0;ramp_l<=0;ramp_r<=0;
    end else if(ramp_timer>=P_RAMP_CLKS-1) begin
        ramp_timer<=0;ramp_l<=ramp_step(ramp_l,avoid_speed_l);ramp_r<=ramp_step(ramp_r,avoid_speed_r);
    end else ramp_timer<=ramp_timer+1'b1;
end
// 安全包络优先于斜坡：障碍变近立即压低速度上限，不能等慢慢减速。
// 弧线还按每轮目标限幅，确保内轮不会因旧巡航斜坡值而继续过快。
wire [10:0] auto_cap=(safe_dir==4'b1010)?
    ((distance_cm>=600)?11'd612:((distance_cm>=450)?11'd408:11'd306)):11'd306;
wire [10:0] cap_l=(avoid_state==9 || avoid_state==10 || avoid_state==5)?avoid_speed_l:auto_cap;
wire [10:0] cap_r=(avoid_state==9 || avoid_state==10 || avoid_state==5)?avoid_speed_r:auto_cap;
wire [10:0] smooth_l=(ramp_l>cap_l)?cap_l:ramp_l;
wire [10:0] smooth_r=(ramp_r>cap_r)?cap_r:ramp_r;
// FSM本身停止、故障或换向等待时直接目标归零，同时最终PWM门控仍生效。
assign motor_speed_l=(safe_dir==0)?11'd0:(auto_mode?((mode_radar==0)?11'd0:smooth_l):speed_l);
assign motor_speed_r=(safe_dir==0)?11'd0:(auto_mode?((mode_radar==0)?11'd0:smooth_r):speed_r);
// [10:3]等于丢弃最低3位，约为除8取整，只是压缩刻度；第一字节仅包含左目标。
assign uplink_data=(mode_cmd==0)?
    {motor_speed_l[10:3],meas_speed_l[10:3],meas_speed_r[10:3]}:radar_data;
// 【左轮反馈】A/B同步、滤波、正反转解码；每个测速窗口输出带符号净脉冲。
XR_quad_decoder u_quad_l
(
     .clk_sys       (sys_clk        )
    ,.rst_n         (sys_rst_n      )
    ,.enc_a         (enc_l_a        )
    ,.enc_b         (enc_l_b        )
    ,.pos_cnt       (pos_l_cnt      )
    ,.speed_ticks   (ticks_l        )
    ,.window_end    (win_end_l      )
    ,.initialized   (enc_ready_l    )
    ,.invalid_count (enc_invalid_l  )
    ,.step_valid    (enc_step_l     )
);

// 【右轮反馈】独立解码右轮，不能把左轮速度复制到右轮当作实测。
XR_quad_decoder u_quad_r
(
     .clk_sys       (sys_clk        )
    ,.rst_n         (sys_rst_n      )
    ,.enc_a         (enc_r_a        )
    ,.enc_b         (enc_r_b        )
    ,.pos_cnt       (pos_r_cnt      )
    ,.speed_ticks   (ticks_r        )
    ,.window_end    (win_end_r      )
    ,.initialized   (enc_ready_r    )
    ,.invalid_count (enc_invalid_r  )
    ,.step_valid    (enc_step_r     )
);

// 【反馈看门狗】看实际送PI的目标与PI驱动力，而非上位机希望的速度。
// 因探头无效、停止或换向等待而没有驱动时，不计作堵转。
// 左右独立判因，但feedback_fault共同撤销requested_dir，使两轮同时停车并清PI。
XR_motor_feedback_guard #(
 .P_STARTUP_CLKS(P_FEEDBACK_STARTUP_CLKS),.P_NO_PROGRESS_CLKS(P_FEEDBACK_TIMEOUT_CLKS),
 .P_MIN_PWM(P_FEEDBACK_MIN_PWM)
) u_feedback_l(.clk_sys(sys_clk),.rst_n(sys_rst_n),.target(motor_speed_l),
 .pwm_speed(pwm_speed_l),.window_end(win_end_l),.ticks(ticks_l),.fault(feedback_fault_l));
XR_motor_feedback_guard #(
 .P_STARTUP_CLKS(P_FEEDBACK_STARTUP_CLKS),.P_NO_PROGRESS_CLKS(P_FEEDBACK_TIMEOUT_CLKS),
 .P_MIN_PWM(P_FEEDBACK_MIN_PWM)
) u_feedback_r(.clk_sys(sys_clk),.rst_n(sys_rst_n),.target(motor_speed_r),
 .pwm_speed(pwm_speed_r),.window_end(win_end_r),.ticks(ticks_r),.fault(feedback_fault_r));

// 【左轮PI】比较目标与脉冲换算速度，输出PWM刻度；目标为0时每拍清积分。
XR_speed_pid u_pid_l
(
     .clk_sys       (sys_clk        )
    ,.rst_n         (sys_rst_n      )
    ,.target        (motor_speed_l  )
    ,.ticks         (ticks_l        )
    ,.window_end    (win_end_l      )
    ,.pwm_speed     (pwm_speed_l    )
    ,.meas_speed    (meas_speed_l   )
);

// 【右轮PI】独立调节；左右地面负载不同，达到相近速度可能需要不同PWM。
XR_speed_pid u_pid_r
(
     .clk_sys       (sys_clk        )
    ,.rst_n         (sys_rst_n      )
    ,.target        (motor_speed_r  )
    ,.ticks         (ticks_r        )
    ,.window_end    (win_end_r      )
    ,.pwm_speed     (pwm_speed_r    )
    ,.meas_speed    (meas_speed_r   )
);

// 【航迹估计】从两轮净脉冲推算位置；不是障碍检测，也不是目标点规划。
XR_odometry u_odom
(
     .clk_sys       (sys_clk        )
    ,.rst_n         (sys_rst_n      )
    ,.ticks_l       (ticks_l        )
    ,.ticks_r       (ticks_r        )
    ,.window_end    (win_end_l      )
    ,.pos_x         (pos_x          )
    ,.pos_y         (pos_y          )
    ,.pos_theta     (pos_theta      )
);

// 【电机执行】目标一旦清零就把PWM输入强制零；正常时才传PI输出。方向取最终safe_dir。
XR_motor XR_motor_inst (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),
    .speed_a((motor_speed_l==0)?11'd0:pwm_speed_l),
    .speed_b((motor_speed_r==0)?11'd0:pwm_speed_r),
    .ena(motor_ena_l),.enb(motor_ena_r),.motor_led(safe_dir),.motor(motor_drv)
);
// 【状态显示】跟随最终允许的方向，避免显示建议前进但实际已经被安全检查停车。
XR_led XR_led_inst (
    .clk_sys(sys_clk),.rst_n(sys_rst_n),.ctrl_led(led_cmd),
    .init_led(led_boot),.init_flag(init_done),.motor_led(safe_dir),.led(led_out)
);
endmodule
