`timescale 1ns / 1ps
//=============================================================
//school：SUAT
//writer：jc
//Date：2026-09-27 18:02
//Module Name：XR_function
//Description：功能层顶层汇总模块。将红外循迹避障、超声波测距
//             避障、控制模式选择、电机驱动、舵机驱动与 LED 显示
//             六个子模块按数据流例化互联：传感输入（IR / 超声波）
//             先算出各模式电机码，再由模式选择器按 ctrl_mode 挑
//             出最终电机与 LED 数据，送执行器件。本模块仅做例化
//             连线，无独立逻辑。旧版上传标志 send_flag 接口在原
//             版本中即被注释废弃，此处不再保留。
//Revision：1.2.0  内部连线改名、wire 合并声明、例化按数据流
//             重排、端口连接行重排、注释重写；端口与连接关系
//             均不变
//=============================================================
module XR_function
(
     input              clk_sys     //系统时钟，50MHz
    ,input              rst_n       //异步复位，低有效
    ,input  [10:0]      speed_a     //A 轮目标速度
    ,input  [10:0]      speed_b     //B 轮目标速度
    ,output             ena         //A 轮 PWM 输出
    ,output             enb         //B 轮 PWM 输出
    ,input  [63:0]      servo_temp  //8 路舵机目标角度，每 8 位一路
    ,output [7:0]       servo       //8 路舵机 PWM 输出
    ,input  [1:0]       i2c_rw      //角度来源选择：bit[1]=1 取 servo_rd
    ,input  [63:0]      servo_rd    //i2c 读回的 8 路角度
    ,input  [3:0]       ctrl_mode   //控制模式选择码
    ,input  [3:0]       motor_ctrl  //手动模式电机指令（串口直给）
    ,output [3:0]       motor       //电机控制输出（mode_led 延迟一拍）
    ,input  [3:0]       ctrl_led    //旧版 LED 输入源（XR_led 内已弃用，端口保留）
    ,input  [3:0]       init_led    //初始化阶段显示的状态灯
    ,input              init_flag   //=0 初始化阶段显示 init_led，=1 显示 mode_led
    ,output [3:0]       led         //LED 灯输出
    ,output [23:0]      send_data   //上传数据（超声波/数据包模式）
    ,output [7:0]       servo7_angle//7 号舵机角度折算值（0~179 度）
    ,output [23:0]      Distance    //超声波测距值（mm），超量程 24'hEEEEEE
    //---- 传感器接口 ----
    ,input  [2:0]       IR          //红外三路：0 中、1 左、2 右
    ,input              USE         //超声波 echo 回波输入
    ,output             UST         //超声波 TRIG 触发输出
    ,input  [3:0]       hand_data   //手势控制数据
);

//----- 内部连线（局部信号）-----
wire [3:0] mode_led;            //模式选择器选出的电机及 LED 显示数据
wire [3:0] mode_track;          //跟随模式数据（预留，未使用）
wire [3:0] mode_line;           //红外巡线电机码（XR_IR 输出）
wire [3:0] mode_ir_avoid;       //红外避障电机码（XR_IR 输出）
wire [3:0] mode_radar;          //超声波避障电机码（XR_ultrasonic 输出）
wire [3:0] mode_wave;           //超声波摇头避障电机码（XR_ultrasonic 输出）

//----- 传感输入处理 -----
// 红外循迹/避障：IR[0] 无反射停车、有反射前进；IR[2:1] 按压线
// 情况输出巡线电机码。结果经 mode_line / mode_ir_avoid 送入
// 模式选择器。
XR_IR XR_IR_inst
(
     .clk_sys            (clk_sys        )
    ,.rst_n              (rst_n          )
    ,.IR                 (IR             )
    ,.motor_Follow_Line  (mode_line      )
    ,.motor_Avoiding     (mode_ir_avoid  )
);

// 超声波测距/避障：产生 TRIG、按 echo 宽度测距，结果经
// mode_radar / mode_wave 送入模式选择器
XR_ultrasonic XR_ultrasonic_inst
(
     .clk_sys               (clk_sys       )
    ,.rst_n                 (rst_n         )
    ,.USE                   (USE           )
    ,.UST                   (UST           )
    ,.ctrl_mode             (ctrl_mode     )
    ,.servo7_angle          (servo7_angle  )
    ,.Distance              (Distance      )
    ,.send_data             (send_data     )
    ,.motor_AvoidByRadar    (mode_radar    )
    ,.motor_Wave_Avoidance  (mode_wave     )
);

//----- 模式选择 -----
// 按 ctrl_mode 从六路模式数据中挑出电机及 LED 显示数据 mode_led
// （手动/手势/巡线/红外避障/超声波避障/摇头避障，未列模式保持）
XR_motor_led_process XR_motor_led_process_inst
(
     .clk_sys               (clk_sys        )
    ,.rst_n                 (rst_n          )
    ,.ctrl_mode             (ctrl_mode      )
    ,.motor_ctrl            (motor_ctrl     )
    ,.hand_data             (hand_data      )
    ,.motor_Follow_Track    (mode_track     )
    ,.motor_Follow_Line     (mode_line      )
    ,.motor_Avoiding        (mode_ir_avoid  )
    ,.motor_AvoidByRadar    (mode_radar     )
    ,.motor_Wave_Avoidance  (mode_wave      )
    ,.motor_led             (mode_led       )
);

//----- 执行器件 -----
// 双路直流电机 PWM 驱动：ena/enb 脉宽 = (speed+1)x20ns
XR_motor XR_motor_inst
(
     .clk_sys    (clk_sys    )
    ,.rst_n      (rst_n      )
    ,.speed_a    (speed_a    )
    ,.speed_b    (speed_b    )
    ,.ena        (ena        )
    ,.enb        (enb        )
    ,.motor_led  (mode_led   )
    ,.motor      (motor      )
);

// 8 路舵机 PWM 驱动：第 ch 路脉宽 = (25_008+555x角度-ch)x20ns
XR_servo XR_servo_inst
(
     .clk_sys       (clk_sys      )
    ,.rst_n         (rst_n        )
    ,.servo_temp    (servo_temp   )
    ,.servo         (servo        )
    ,.i2c_rw        (i2c_rw       )
    ,.servo_rd      (servo_rd     )
    ,.servo7_angle  (servo7_angle )
);

//----- 显示 -----
// LED 显示选择：init_flag=0 显示 init_led，=1 显示 mode_led
XR_led XR_led_inst
(
     .clk_sys    (clk_sys    )
    ,.rst_n      (rst_n      )
    ,.ctrl_led   (ctrl_led   )
    ,.init_led   (init_led   )
    ,.init_flag  (init_flag  )
    ,.motor_led  (mode_led   )
    ,.led        (led        )
);

endmodule
