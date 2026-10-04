`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-24 02:34
//Module Name: XR_iic_ctrl
//Description: 8 路舵机角度的 I2C 读写控制，把 servo_temp 写入 EEPROM 0x01~0x08 或读回 servo_rd
//Revision：1.1.3
//Revision change ： v1.1.1----周期结束后 i 回 0
//                   （原为 1，导致第二次起从 0x02 开始、第 1 路被跳过）；servo_rd 补复位；case 补 default
//                   v1.1.2----新增 localparam EEP_ADDR0，16 处 Addr_Sig 字面量改为 EEP_ADDR0 + i
//                   v1.1.3----按实现实情修正注释：8 处写地址由 addr 00~07 改为 0x01~0x08；
//                   4 处 servo_temp/servo_rd 位段修正（舵机7/8 原写成 [47:40]）；
//                   16 处“完成i状态变为1”改为“等事务完成后 i 自增进入下一路”
//-------------------------------
module XR_iic_ctrl(
	    input 							clk_sys
		,input 							rst_n
		,output	reg	[1:0] 		Start_Sig            	//read or write command
		,output	reg	[7:0] 		Addr_Sig              	//eeprom words address
		,output	reg	[7:0] 		WrData                	//eeprom write data
		,input 		 	[7:0] 		RdData               //eeprom read data
		,input 							Done_Sig                   //eeprom read/write finish
		,input			[1:0]			i2c_rw
		,input			[63:0]		servo_temp
		,output	reg	[63:0]		servo_rd
		//,output	reg					servo_rflag				//读取完成标志位
		

    );


/******************************************************
  register
******************************************************/ 
//8 路舵机角度在 EEPROM 中的起始地址：第 k 路(i=k-1)存放在 EEP_ADDR0 + (k-1)
localparam [7:0] EEP_ADDR0 = 8'h01;

reg 		[3:0] 		i;
reg						write_flag;
reg						read_flag;





/******************************************************
   EEPROM write and read 
******************************************************/	  
always @ ( posedge clk_sys or negedge rst_n )	
	 if( !rst_n ) begin
			i 							<= 			4'd0;
			Addr_Sig 				<= 			8'd0;
			WrData 					<= 			8'd0;
			Start_Sig 				<= 			2'b00;
			servo_rd				<=				64'd0;			//复位时清零，避免读不到时为 x
			//servo_rflag				<=				1'b0;
			write_flag				<=				1'b1;
			read_flag				<=				1'b1;
			
	 end
	 else begin
	 
	 if (i2c_rw[0]==0)write_flag<=1'b1;
	 if (i2c_rw[1]==0)read_flag <=1'b1;
	 
/**************************************************************************
		写取舵机角度
***************************************************************************/	
	 if(i2c_rw[0]& write_flag )//写角度
	 begin
		case( i )
		0:
			if( Done_Sig ) 
			begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[7:0]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i; 
			end              //第1路：servo_temp[7:0] 写到 EEPROM 0x01 (EEP_ADDR0 + 0)
					 
		  1:
			if( Done_Sig ) 
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[15:8]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第2路：servo_temp[15:8] 写到 EEPROM 0x02 (EEP_ADDR0 + 1)
		  2:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[23:16]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第3路：servo_temp[23:16] 写到 EEPROM 0x03 (EEP_ADDR0 + 2)
		  3:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[31:24]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第4路：servo_temp[31:24] 写到 EEPROM 0x04 (EEP_ADDR0 + 3)
		  4:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[39:32]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第5路：servo_temp[39:32] 写到 EEPROM 0x05 (EEP_ADDR0 + 4)
		  5:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[47:40]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第6路：servo_temp[47:40] 写到 EEPROM 0x06 (EEP_ADDR0 + 5)
		  6:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[55:48]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第7路：servo_temp[55:48] 写到 EEPROM 0x07 (EEP_ADDR0 + 6)
		  7:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			4'd0;			//周期结束回到第 1 路（原为 1，会导致第二次起跳过 0x01）
				write_flag			<=				1'b0;	
			end                    //等 IIC 写事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b01; 
				WrData 				<= 			servo_temp[63:56]; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第8路：servo_temp[63:56] 写到 EEPROM 0x08 (EEP_ADDR0 + 7)
			default: i <= 4'd0;			//兜底：i 越界时回到第 1 路，避免隐式保持
			endcase	
		end
/**************************************************************************
		读取舵机角度
***************************************************************************/		
		if(i2c_rw[1] & read_flag)//读取角度
		begin
		case( i )
		0:
			if( Done_Sig ) 
			begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
				servo_rd[7:0]		<=				RdData;	
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i; 
			end              //第1路：从 EEPROM 0x01 (EEP_ADDR0 + 0) 读回 -> servo_rd[7:0]
					 
		  1:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
				servo_rd[15:8]		<=				RdData;	
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第2路：从 EEPROM 0x02 (EEP_ADDR0 + 1) 读回 -> servo_rd[15:8]
		  2:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
				servo_rd[23:16]	<=				RdData;	
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10;  
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第3路：从 EEPROM 0x03 (EEP_ADDR0 + 2) 读回 -> servo_rd[23:16]
		  3:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
				servo_rd[31:24]	<=				RdData;		
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10;  
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第4路：从 EEPROM 0x04 (EEP_ADDR0 + 3) 读回 -> servo_rd[31:24]
		  4:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1;
				servo_rd[39:32]	<=				RdData;				
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第5路：从 EEPROM 0x05 (EEP_ADDR0 + 4) 读回 -> servo_rd[39:32]
		  5:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1; 
				servo_rd[47:40]	<=				RdData;
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第6路：从 EEPROM 0x06 (EEP_ADDR0 + 5) 读回 -> servo_rd[47:40]
		  6:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				i 						<= 			i + 1'd1;
				servo_rd[55:48]	<=				RdData;
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第7路：从 EEPROM 0x07 (EEP_ADDR0 + 6) 读回 -> servo_rd[55:48]
		  7:
			if( Done_Sig )
		  	begin 
				Start_Sig 			<= 			2'b00; 
				servo_rd[63:56]	<=				RdData;
				//servo_rflag			<=				1'b1;
				i 						<= 			4'd0;			//周期结束回到第 1 路（原为 1，会导致第二次起跳过 0x01）
				read_flag			<=				1'b0;
			end                    //等 IIC 读事务完成(Done_Sig)，然后 i 自增进入下一路
			else 
			begin 
				Start_Sig 			<= 			2'b10; 
				Addr_Sig 			<= 			EEP_ADDR0 + i;
			end              //第8路：从 EEPROM 0x08 (EEP_ADDR0 + 7) 读回 -> servo_rd[63:56]
			default: i <= 4'd0;			//兜底：i 越界时回到第 1 路，避免隐式保持
			endcase	
		end
	end	  	
endmodule
