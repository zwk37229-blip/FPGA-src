`timescale 1ns/1ps
// school: SUAT
// writer: jc
// Date: 2026-10-07 16:56
// Module Name: XR_uart_frame_queue
// Revision: 2.0.0

// 【职责】只接收经过UART物理层检查的字节。AA 55是同步头，后面依次为
// 版本、类型、负载长度、序号、负载、CRC低字节、CRC高字节。
// CRC覆盖版本到负载末尾；负载中的AA/55/FF都是普通数据，不再禁用FF。
// 最大接收负载32字节；命令解释器只接受3字节命令，但其他长度也先校验再回复拒绝。
// 队列保存命令的前3字节及类型/长度/序号。超长、版本错误、残帧、坏CRC不入队。
// 深度4，满时丢新帧并累计overflow_count；pop和新帧同拍时可复用刚释放的位置。
module XR_uart_frame_queue #(parameter integer P_TIMEOUT_CLKS=1000000)(
 input clk,input rst_n,input [7:0] data,input valid,input error,input pop,
 output available,output [23:0] frame,output [7:0] frame_type,frame_length,frame_seq,
 output reg [31:0] timeout_count,overflow_count,crc_error_count,format_error_count
);
reg [3:0] idx;
reg [31:0] age;
reg [7:0] kind,length,seq,payload_index,crc_low;
reg [23:0] payload;
reg [15:0] crc;
reg [47:0] fifo[0:3];reg [1:0] rd,wr;reg [2:0] count;
assign available=(count!=0);
assign {frame_type,frame_length,frame_seq,frame}=fifo[rd];
wire take=pop && available;
wire complete=valid && !error && idx==8 && {data,crc_low}==crc;
wire put=complete && (count<4 || take);

// CRC16/CCITT-FALSE：初值FFFF、多项式1021、不反射、不异或输出。
// 每个字节从最高位开始参与运算；函数不保存状态，调用者保存返回值。
function [15:0] crc_byte;
 input [15:0] c;input [7:0] b;integer j;reg [15:0] v;
 begin v=c^{b,8'h00};for(j=0;j<8;j=j+1)
  v=v[15]?(v<<1)^16'h1021:(v<<1);
  crc_byte=v;
 end
endfunction

always @(posedge clk or negedge rst_n)begin
 if(!rst_n)begin
  idx<=0;age<=0;kind<=0;length<=0;seq<=0;payload_index<=0;payload<=0;
  crc<=16'hffff;crc_low<=0;rd<=0;wr<=0;count<=0;
  timeout_count<=0;overflow_count<=0;crc_error_count<=0;format_error_count<=0;
 end else begin
  // 读写指针只在实际传输时推进；队列空时输出数据无业务意义，必须看available。
  if(take)rd<=rd+1'b1;
  if(put)begin fifo[wr]<={kind,length,seq,payload};wr<=wr+1'b1;end
  case({put,take})2'b10:count<=count+1'b1;2'b01:count<=count-1'b1;default:begin end endcase
  if(complete && !put)overflow_count<=overflow_count+1'b1;
  if(error)begin idx<=0;age<=0;format_error_count<=format_error_count+1'b1;end
  else if(valid)begin
   age<=0;
   case(idx)
    0:if(data==8'haa)idx<=1;
    1:if(data==8'h55)begin idx<=2;crc<=16'hffff;payload<=0;end
      else idx<=(data==8'haa)?1:0;
    2:if(data==1)begin crc<=crc_byte(crc,data);idx<=3;end
      else begin idx<=0;format_error_count<=format_error_count+1'b1;end
    3:begin kind<=data;crc<=crc_byte(crc,data);idx<=4;end
    4:if(data<=32)begin length<=data;crc<=crc_byte(crc,data);idx<=5;end
      else begin idx<=0;format_error_count<=format_error_count+1'b1;end
    5:begin seq<=data;crc<=crc_byte(crc,data);payload_index<=0;idx<=(length==0)?7:6;end
    6:begin
     crc<=crc_byte(crc,data);
     case(payload_index)0:payload[23:16]<=data;1:payload[15:8]<=data;2:payload[7:0]<=data;default:begin end endcase
     if(payload_index==length-1)idx<=7;else payload_index<=payload_index+1'b1;
    end
    7:begin crc_low<=data;idx<=8;end
    8:begin idx<=0;if({data,crc_low}!=crc)crc_error_count<=crc_error_count+1'b1;end
    default:idx<=0;
   endcase
  end else if(idx!=0)begin
   if(age>=P_TIMEOUT_CLKS-1)begin idx<=0;age<=0;timeout_count<=timeout_count+1'b1;end
   else age<=age+1'b1;
  end
 end
end
endmodule
