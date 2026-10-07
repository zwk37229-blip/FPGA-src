`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 16:56
// Module Name: XR_uart
// Revision: 4.0.0

// 【单时钟单串口】仍为A口、9600/8N1；tick只是使能，不是新的时钟。
// RX输出已通过CRC的完整消息；TX在完整消息边界选择回复或状态，绝不穿插字节。
// 状态默认间隔100ms到期后在包边界采样，繁忙时会延后，发送期间字段冻结。
// 回复优先；若状态已到期，最多先发一条回复，
// 下一条必须让状态先发，避免持续命令使状态饿死。回复通过ready反压，不静默丢弃。
// 旧FF三字节上传接口已删除；status_data为28字节，最低8位是第0字节。
module XR_uart #(
 parameter integer P_TICK_CLKS=326,
 parameter integer P_FRAME_TIMEOUT_CLKS=1000000,
 parameter integer P_UPLOAD_CLKS=5000000
)(input sys_clk,input sys_rst_n,input uart_a_rxd,output uart_a_txd,
 input [223:0] status_data,
 output [23:0] frame_data,output frame_valid,input frame_ready,
 output [7:0] frame_type,frame_length,frame_seq,
 input [31:0] ack_data,input [7:0] ack_seq,input ack_valid,output ack_ready,
 output [31:0] crc_error_count,format_error_count,timeout_count,overflow_count
);
reg [31:0] tick_count;
wire tick=(tick_count==P_TICK_CLKS-1);
always @(posedge sys_clk or negedge sys_rst_n)
 if(!sys_rst_n)tick_count<=0;else if(tick)tick_count<=0;else tick_count<=tick_count+1'b1;
wire [7:0] byte_a;wire valid_a,error_a,have_a;
XR_uart_rx_core u_rx_a(.clk(sys_clk),.rst_n(sys_rst_n),.tick(tick),.rx(uart_a_rxd),
 .data(byte_a),.valid(valid_a),.error(error_a),.busy());
assign frame_valid=sys_rst_n && have_a;
XR_uart_frame_queue #(.P_TIMEOUT_CLKS(P_FRAME_TIMEOUT_CLKS)) u_frames_a(
 .clk(sys_clk),.rst_n(sys_rst_n),.data(byte_a),.valid(valid_a),.error(error_a),
 .pop(frame_valid && frame_ready),.available(have_a),.frame(frame_data),
 .frame_type(frame_type),.frame_length(frame_length),.frame_seq(frame_seq),
 .timeout_count(timeout_count),.overflow_count(overflow_count),
 .crc_error_count(crc_error_count),.format_error_count(format_error_count));

// CRC16/CCITT-FALSE：初值FFFF、多项式1021、不反射、不异或输出。
// 每个字节从最高位开始参与运算；函数不保存状态，调用者保存返回值。
function [15:0] crc_byte;
 input [15:0] c;input [7:0] b;integer j;reg [15:0] v;
 begin v=c^{b,8'h00};for(j=0;j<8;j=j+1)
  v=v[15]?(v<<1)^16'h1021:(v<<1);
  crc_byte=v;
 end
endfunction

// CRC随正文每次发送握手累计一个字节，避免整包组合CRC产生长时序路径。
// 最后一个正文进入TX后至少还有一个字节时间，更新的CRC供后续两个校验字节使用。
reg [31:0] upload_count;reg uploading,last_was_ack;
reg [7:0] tx_index,tx_length,status_seq;
reg [255:0] snapshot;reg [15:0] tx_crc;
wire ready_a;
wire due=upload_count>=P_UPLOAD_CLKS-1;
assign ack_ready=sys_rst_n && !uploading && ready_a && (!due || !last_was_ack);
wire [255:0] status_body={status_data,status_seq,8'd28,8'h20,8'h01};
wire [255:0] ack_body={192'b0,ack_data,ack_seq,8'd4,8'h80,8'h01};
wire send_byte=uploading && ready_a;
wire [7:0] tx_byte=(tx_index==0)?8'haa:((tx_index==1)?8'h55:
 (tx_index<tx_length+6)?snapshot[(tx_index-2)*8+:8]:
 ((tx_index==tx_length+6)?tx_crc[7:0]:tx_crc[15:8]));
XR_uart_tx_core u_tx_a(.clk(sys_clk),.rst_n(sys_rst_n),.tick(tick),
 .data(tx_byte),.valid(send_byte),.ready(ready_a),.tx(uart_a_txd),.busy());
always @(posedge sys_clk or negedge sys_rst_n)begin
 if(!sys_rst_n)begin
  upload_count<=0;uploading<=0;last_was_ack<=0;tx_index<=0;
  tx_length<=0;status_seq<=0;snapshot<=0;tx_crc<=0;
 end else begin
  if(!due)upload_count<=upload_count+1'b1;
  if(ack_valid && ack_ready)begin
   snapshot<=ack_body;tx_crc<=16'hffff;
   tx_length<=4;tx_index<=0;uploading<=1;last_was_ack<=1;
  end else if(!uploading && ready_a && due)begin
   snapshot<=status_body;tx_crc<=16'hffff;
   tx_length<=28;tx_index<=0;uploading<=1;upload_count<=0;
   status_seq<=status_seq+1'b1;last_was_ack<=0;
  end else if(send_byte)begin
   if(tx_index>=2 && tx_index<tx_length+6)tx_crc<=crc_byte(tx_crc,tx_byte);
   if(tx_index==tx_length+7)uploading<=0;else tx_index<=tx_index+1'b1;
  end
 end
end
endmodule
