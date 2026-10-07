# Single-clock timing constraints, 2026-10-07. Gowin SUG940.
# All active sequential logic uses sys_clk; UART tick is a clock enable.
create_clock -name sys_clk -period 20.000 -waveform {0 10.000} [get_ports {sys_clk}]

# External asynchronous inputs: raw data fans out only to synchronizer first stages.
# This excludes external arrival timing, NOT synchronizer stage1 -> stage2 timing.
# sys_rst_n is an asynchronous reset; internal deassertion is synchronized.
set_false_path -from [get_ports {sys_rst_n uart_a_rxd echo_in echo_left echo_right enc_l_a enc_l_b enc_r_a enc_r_b ir_in[*]}]

# These pins drive asynchronous consumers (no forwarded/sampling clock interface).
# No invented board setup/hold budget. Internal register paths remain timed at 50MHz.
set_false_path -to [get_ports {uart_a_txd motor_drv[*] motor_ena_l motor_ena_r led_out[*] head_led smg_seg[*] smg_sel[*] trig_out trig_left trig_right}]

# No generated UART/init clock, no asynchronous clock groups, no blanket reg-to-reg exceptions.
# After Gowin P&R: check every collection matches, report_clocks contains only sys_clk,
# inspect unconstrained paths, synchronizer placement, setup/hold and reset recovery/removal.
# This file does not prove the physical design meets timing.
