`timescale 1ns / 1ps
//=============================================================
//school：SUAT
//writer：jc
//Date：2026-10-06 20:49
//Module Name：XR_function
//Description：功能层顶层汇总模块。将红外循迹避障、超声波测距
//             避障、控制模式选择、电机驱动、舵机驱动与 LED 显示
//             六个子模块按数据流例化互联：传感输入（ir_in / 超声波）
//             先算出各模式电机码，再由模式选择器按 mode_cmd 挑
//             出最终电机与 LED 数据，送执行器件。本模块仅做例化
//             连线，无独立逻辑。旧版上传标志 send_req 接口在原
//             版本中即被注释废弃，此处不再保留。
//Revision：1.3.0  功能优化：雷达/摇头自动模式（mode_cmd=0100/0111）
//             的电机速度改由超声波避障模块 avoid_speed 供给（分级
//             减速），其余模式仍取串口速度 speed_l/speed_r；新增
//             avoid_speed / motor_speed_l / motor_speed_r 连线与
//             模式码常量
//Revision：1.2.0  内部连线改名、wire 合并声明、例化按数据流
//             重排、端口连接行重排、注释重写；端口与连接关系
//             均不变
//=============================================================
module XR_function
(
     input              sys_clk     //系统时钟，50MHz
    ,input              sys_rst_n       //异步复位，低有效
    ,input  [10:0]      speed_l     //A 轮目标速度
    ,input  [10:0]      speed_r     //B 轮目标速度
    ,output             motor_ena_l         //A 轮 PWM 输出
    ,output             motor_ena_r         //B 轮 PWM 输出
    ,input  [63:0]      servo_cmd  //8 路舵机目标角度，每 8 位一路
    ,output [7:0]       servo_pwm       //8 路舵机 PWM 输出
    ,input  [1:0]       i2c_op      //角度来源选择：bit[1]=1 取 servo_saved
    ,input  [63:0]      servo_saved    //i2c 读回的 8 路角度
    ,input  [3:0]       mode_cmd   //控制模式选择码
    ,input  [3:0]       motor_cmd  //手动模式电机指令（串口直给）
    ,output [3:0]       motor_drv       //电机控制输出（mode_led 延迟一拍）
    ,input  [3:0]       led_cmd    //旧版 LED 输入源（XR_led 内已弃用，端口保留）
    ,input  [3:0]       led_boot    //初始化阶段显示的状态灯
    ,input              init_done   //=0 初始化阶段显示 led_boot，=1 显示 mode_led
    ,output [3:0]       led_out         //LED 灯输出
    ,output [23:0]      uplink_data   //上传数据（超声波/数据包模式）
    ,output [7:0]       servo_angle_7//7 号舵机角度折算值（0~179 度）
    ,output [23:0]      distance_cm    //超声波测距值（mm），超量程 24'hEEEEEE
    //---- 传感器接口 ----
    ,input  [2:0]       ir_in          //红外三路：0 中、1 左、2 右
    ,input              echo_in         //超声波 echo 回波输入
    ,output             trig_out         //超声波 TRIG 触发输出
    ,input  [3:0]       hand_keys   //手势控制数据
);

//----- 内部连线（局部信号）-----
wire [3:0] mode_led;            //模式选择器选出的电机及 LED 显示数据
wire [3:0] mode_track;          //跟随模式数据（预留，未使用）
wire [3:0] mode_line;           //红外巡线电机码（XR_IR 输出）
wire [3:0] mode_ir_avoid;       //红外避障电机码（XR_IR 输出）
wire [3:0] mode_radar;          //超声波避障电机码（XR_ultrasonic 输出）
wire [3:0] mode_wave;           //超声波摇头避障电机码（XR_ultrasonic 输出）
wire [10:0] avoid_speed;        //超声波避障速度（分级减速，XR_ultrasonic 输出）
wire [10:0] motor_speed_l;      //最终左轮速度（雷达/摇头模式取避障速度）
wire [10:0] motor_speed_r;      //最终右轮速度（雷达/摇头模式取避障速度）

//----- 模式码常量（与 XR_communication 一致）-----
localparam P_MODE_RADAR	= 4'b0100;		//超声波避障
localparam P_MODE_WAVE	= 4'b0111;		//超声波摇头避障

//----- 速度来源选择 -----
// 雷达/摇头自动模式下速度由避障模块按距离分级给出，
// 其余模式（手动/手势/巡线/红外避障/雷达数据）仍取串口速度
assign motor_speed_l = ((mode_cmd == P_MODE_RADAR) || (mode_cmd == P_MODE_WAVE)) ? avoid_speed : speed_l;
assign motor_speed_r = ((mode_cmd == P_MODE_RADAR) || (mode_cmd == P_MODE_WAVE)) ? avoid_speed : speed_r;

//----- 传感输入处理 -----
// 红外循迹/避障：ir_in[0] 无反射停车、有反射前进；ir_in[2:1] 按压线
// 情况输出巡线电机码。结果经 mode_line / mode_ir_avoid 送入
// 模式选择器。
XR_IR XR_IR_inst
(
     .clk_sys            (sys_clk        )
    ,.rst_n              (sys_rst_n          )
    ,.IR                 (ir_in             )
    ,.motor_Follow_Line  (mode_line      )
    ,.motor_Avoiding     (mode_ir_avoid  )
);

// 超声波测距/避障：产生 TRIG、按 echo 宽度测距，结果经
// mode_radar / mode_wave 送入模式选择器
XR_ultrasonic XR_ultrasonic_inst
(
     .clk_sys               (sys_clk       )
    ,.rst_n                 (sys_rst_n         )
    ,.USE                   (echo_in           )
    ,.UST                   (trig_out           )
    ,.ctrl_mode             (mode_cmd     )
    ,.servo7_angle          (servo_angle_7  )
    ,.Distance              (distance_cm      )
    ,.send_data             (uplink_data     )
    ,.motor_AvoidByRadar    (mode_radar    )
    ,.motor_Wave_Avoidance  (mode_wave     )
    ,.avoid_speed           (avoid_speed   )
);

//----- 模式选择 -----
// 按 mode_cmd 从六路模式数据中挑出电机及 LED 显示数据 mode_led
// （手动/手势/巡线/红外避障/超声波避障/摇头避障，未列模式保持）
XR_motor_led_process XR_motor_led_process_inst
(
     .clk_sys               (sys_clk        )
    ,.rst_n                 (sys_rst_n          )
    ,.ctrl_mode             (mode_cmd      )
    ,.motor_ctrl            (motor_cmd     )
    ,.hand_data             (hand_keys      )
    ,.motor_Follow_Track    (mode_track     )
    ,.motor_Follow_Line     (mode_line      )
    ,.motor_Avoiding        (mode_ir_avoid  )
    ,.motor_AvoidByRadar    (mode_radar     )
    ,.motor_Wave_Avoidance  (mode_wave      )
    ,.motor_led             (mode_led       )
);

//----- 执行器件 -----
// 双路直流电机 PWM 驱动：ena/enb 脉宽 = (speed+1)x20ns
// 速度取 motor_speed_l/r：雷达/摇头模式为避障分级速度
XR_motor XR_motor_inst
(
     .clk_sys    (sys_clk    )
    ,.rst_n      (sys_rst_n      )
    ,.speed_a    (motor_speed_l    )
    ,.speed_b    (motor_speed_r    )
    ,.ena        (motor_ena_l        )
    ,.enb        (motor_ena_r        )
    ,.motor_led  (mode_led   )
    ,.motor      (motor_drv      )
);

// 8 路舵机 PWM 驱动：第 ch 路脉宽 = (25_008+555x角度-ch)x20ns
XR_servo XR_servo_inst
(
     .clk_sys       (sys_clk      )
    ,.rst_n         (sys_rst_n        )
    ,.servo_temp    (servo_cmd   )
    ,.servo         (servo_pwm        )
    ,.i2c_rw        (i2c_op       )
    ,.servo_rd      (servo_saved     )
    ,.servo7_angle  (servo_angle_7 )
);

//----- 显示 -----
// LED 显示选择：init_done=0 显示 led_boot，=1 显示 mode_led
XR_led XR_led_inst
(
     .clk_sys    (sys_clk    )
    ,.rst_n      (sys_rst_n      )
    ,.ctrl_led   (led_cmd   )
    ,.init_led   (led_boot   )
    ,.init_flag  (init_done  )
    ,.motor_led  (mode_led   )
    ,.led        (led_out        )
);

endmodule
