`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-23 21:05
//Module Name: XR_smg_encode_module
//Description: 数码管段码译码模块，将 4 位数字转换为共阳数码管段码
//Revision：1.1.0
//Revision change ： 初次优化，删除重复注释并补充 default 灭显
//                   v1.1.0----删除重复注释，补充 default 灭显
//-------------------------------
module XR_smg_encode_module
(
	 input CLK,
	 input RSTn,
	 input [3:0]Number_Data,
	 output [7:0]SMG_Data
);

	 /***************************************/

	 // 共阳数码管段码，位序为 {dp,a,b,c,d,e,f,g}，0 表示点亮
	 parameter _0 = 8'b1000_0001, _1 = 8'b1100_1111, _2 = 8'b1001_0010,
	           _3 = 8'b1000_0110, _4 = 8'b1100_1100, _5 = 8'b1010_0100,
				  _6 = 8'b1010_0000, _7 = 8'b1000_1111, _8 = 8'b1000_0000,
				  _9 = 8'b1000_0100;

	 /***************************************/

	 reg [7:0]rSeg;

	 always @ ( posedge CLK or negedge RSTn )
	     if( !RSTn )
		      begin
				    rSeg <= 8'hFF;   // 复位：数码管全灭
				end
        else
		       case( Number_Data )

					  4'd0 : rSeg <= _0;
					  4'd1 : rSeg <= _1;
					  4'd2 : rSeg <= _2;
					  4'd3 : rSeg <= _3;
					  4'd4 : rSeg <= _4;
					  4'd5 : rSeg <= _5;
					  4'd6 : rSeg <= _6;
					  4'd7 : rSeg <= _7;
					  4'd8 : rSeg <= _8;
					  4'd9 : rSeg <= _9;
					  default : rSeg <= 8'hFF;   // 非 0~9：全灭

				 endcase

	 /***************************************/

	 assign SMG_Data = rSeg;

	 /***************************************/

endmodule
