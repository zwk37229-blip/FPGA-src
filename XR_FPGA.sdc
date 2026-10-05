//=============================================================
// XR_FPGA 时序约束 (Gowin SDC)
// sys_clk: 50MHz 有源晶振 (F13, 单端, 设计中无 PLL, 直接分频使用)
//=============================================================
create_clock -name sys_clk -period 20.000 -waveform {0 10.000} [get_ports {sys_clk}]

//---- 分频时钟: uart_clk_16x (XR_uart_clkdiv 计数器分频, 50MHz/326 ≈ 153.4kHz) ----
//---- Gowin 网表中生成时钟挂网络名(get_nets), 不用层次引脚名(get_pins) ----
create_generated_clock -name uart_clk_16x -source [get_ports {sys_clk}] -master_clock sys_clk -divide_by 326 [get_nets {uart_clk_16x}]

//---- 分频时钟: tick_clk (init 模块内部分频, 50MHz/4096 ≈ 12207Hz, 内部计时/流水灯逻辑用作时钟) ----
create_generated_clock -name tick_clk -source [get_ports {sys_clk}] -master_clock sys_clk -divide_by 4096 [get_nets {u_init/tick_clk}]

//---- 三个时钟域互相异步: 消除跨域伪违例 (IIC→UART、init 的 led_boot/init_done 跨域输出等) ----
set_clock_groups -asynchronous -group {sys_clk} -group {uart_clk_16x} -group {tick_clk}
