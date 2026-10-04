`timescale 1ns / 1ps
//-------------------------------
//school：SUAT
//writer：zwk
//Date：2026-09-24 02:10
//Module Name: XR_iic_com
//Description: I2C 主机物理层：产生 SCL/SDA 时序，完成起始/器件地址/字地址/数据/ACK/停止
//Revision：1.1.5
//Revision change ： v1.1.1----F100K 改名 DIV_250K（实际就是 250kHz）；
//                   修正“0读1写”写反的注释；器件地址参数化 DEV_ADDR7；SDA 加两级同步器；
//                   加 ACK 重试上限 RETRY_MAX；缩减空行（86 行 -> 30 行）
//                   v1.1.2----每个 case 补“干什么 + SCL/SDA 怎么处理”的状态说明注释（24 处）；
//                   一位相位内的时间点与相位长度 localparam 化
//                   v1.1.3----时间常数按相位类型分别命名（BIT_/START_/STOP_/RST_/PH_，同值多别名，使用点自解释）；
//                   state 27 显式补 rSDA <= 1'b1（原来靠残留值凑巧发对 NACK）；
//                   修正“重复起始”状态注释（实测会多发一次 STOP）、补充读通道状态机说明
//                   v1.1.4----重复起始相位把 SDA 抬高的时刻由 C1=50 提前到 C1=25（SCL 仍为低时建立，
//                   留 500ns 建立时间），消除 SCL/SDA 同拍跳变被从机误判成 STOP 的竞态
//                   v1.1.5----补回 v1.1.3 条目中被误删的括注“（实测会多发一次 STOP）”；
//                   本次只修正变更记录本身，代码未改
//-------------------------------
 module XR_iic_com
(
	   input 							clk_sys
		,input 							rst_n
		,input 			[1:0] 		Start_Sig            	//read or write command
		,input 			[7:0] 		Addr_Sig              	//eeprom words address
		,input 			[7:0] 		WrData                	//eeprom write data
		,output		 	[7:0] 		RdData               //eeprom read data
		,output 							Done_Sig                   //eeprom read/write finish
		,output 							scl
		,inout 							sda
);

/******************************************************
   parameter 
******************************************************/  
parameter [6:0] DEV_ADDR7 = 7'b1010000;   //器件地址(不含R/W)：0x50 => 控制字节 0xA0/0xA1
parameter [7:0] RETRY_MAX = 8'd250;            //同一字节的最大重试次数，超过则放弃并回报完成
parameter DIV_250K = 9'd200;                //250Khz的时钟分频系数              
//一位 SCL 相位内的时间点（单位：clk_sys 周期；50MHz 下 1 拍 = 20ns）
//本模块把"相位"当统一时间轴复用，同一个 C1 值在不同状态里含义不同，
//因此按相位类型分别命名（同值多别名），保证每个名字在其使用处都是准确的。
//---- 数据位相位：写 7~14、读 9~16、等应答 15/17、收数据 19~26、无应答 27（长度 DIV_250K）----
localparam [8:0] BIT_SMP      = 9'd100;          //采样点：SCL 高电平中点（读 SDA / 读应答）
localparam [8:0] BIT_SCL_FALL = 9'd150;          //SCL 拉低（一位的后半段）
localparam [8:0] BIT_END      = DIV_250K - 1;    //数据位相位结束（199 拍）
//---- 起始相位：写/读的 0 号状态（长度 250）----
localparam [8:0] START_SDA_FALL = 9'd100;        //SCL 高电平中点把 SDA 拉低 -> 产生 START
localparam [8:0] START_SCL_LO   = 9'd200;        //SCL 拉低，起始相位收尾
//---- 停止相位：写 4、读 6（长度 250）----
localparam [8:0] STOP_SDA_RISE  = 9'd150;        //SCL 为高时把 SDA 抬高 -> 产生 STOP
//---- 重复起始相位：读 3（长度 300）----
localparam [8:0] RST_SDA_HI   = 9'd25;           //SCL 仍为低时先把 SDA 抬回高，早于 SCL 抬高 25 拍(500ns)>tSU:DAT
localparam [8:0] RST_SDA_FALL = 9'd150;          //SCL 为高时把 SDA 拉低 -> 产生 START
localparam [8:0] RST_SCL_LO   = 9'd250;          //SCL 拉低，重复起始相位收尾
localparam [8:0] RST_END      = 9'd300 - 1;      //重复起始相位结束（299 拍）
//---- 各相位通用 ----
localparam [8:0] PH_BEGIN     = 9'd0;            //相位起点：建立本相位 SCL/SDA 的初始电平
localparam [8:0] SCL_HI       = 9'd50;           //SCL 抬高（所有相位含义一致）
localparam [8:0] PH_END_250   = 9'd250 - 1;      //长度为 250 的相位结束（起始/停止）
/******************************************************
  register 
******************************************************/  	 
reg 		[4:0]			i;
reg 		[4:0]			Go;
reg 		[8:0]			C1;
reg 						rSCL;
reg 						rSDA;
reg 						isAck;
reg 						isDone;
reg 						isOut;
reg 		[7:0]			rData;	
reg 		[7:0]			retry_cnt;              //ACK 重试计数（从机写周期内会 NACK）
reg 						sda_d0;                 //SDA 同步器第一级
reg 						sda_d1;                 //SDA 同步器第二级（采样用，防亚稳态）

//SDA 输入两级同步：sda 是异步输入，直接采样有亚稳态风险
always @ ( posedge clk_sys or negedge rst_n )
	 if( !rst_n ) begin
			sda_d0 		<= 			1'b1;
			sda_d1 		<= 			1'b1;
	 end
	 else begin
			sda_d0 		<= 			sda;
			sda_d1 		<= 			sda_d0;
	 end

/******************************************************
  assign 
******************************************************/  
assign Done_Sig 		= 			isDone;
assign RdData 			= 			rData;
assign scl	 			= 			rSCL;
assign sda 				= 			isOut ? rSDA : 1'bz;        //SDA数据输出选择
/***************************************************************************************************** 
            I2C读写处理程序
iic协议：	SCL高电平期间，所有SDA低跳变视为起始信号，高跳变视为结束信号
			SCL低电平时，SDA数据可随意变化
单次读写：		start	(1位,SCL高电平时，SDA低跳变)
				+	芯片地址（7位MSB-LSB）+读/写（0写1读）+ACK(从机应答)
				+	数据地址（8位MSB-LSB)+ACK(从机应答)
				+	DATA（8位MSB-LSB)+ACK(从机应答)
				+STOP	(1位,SCL高电平时，SDA高跳变)
写程序状态机	0：主机发送起始信号
				1：写芯片地址+写信号 到rData，并跳转到7，按位写完后等待15的ACK后在16确定是否跳转到2
				2：写寄存器地址 到rData，并跳转到7，按位写完后等待15的ACK后在16确定是否跳转到3
				3：写data 到rData，并跳转到7，按位写完后等待15的ACK后在16确定是否跳转到4
				4：主机发送停止信号，跳转到5
				5、6：5 拉高 isDone 一个周期、6 清零 isDone 并把 i 归零。
				7、8、9、10、11、12、13、14：MSB---LSB写rData数据，跳转到15
				15、16：等待ACK信号并确认是退出还是跳转到指定状态。
读程序状态机	0：主机发送起始信号
				1：写芯片地址+写信号(0xA0) 到rData，跳到9
				2：写寄存器地址(字地址) 到rData，跳到9
				3：重复起始(Repeated START)
				4：写芯片地址+读信号(0xA1) 到rData，跳到9
				5：准备接收，rData清零，跳到19
				6：主机发送停止信号，跳转到7
				7、8：isDone 脉冲；i 归零
				9~16：MSB---LSB 发送 rData（器件地址/字地址/器件地址）
				17、18：等待并判断ACK
				19~26：MSB---LSB 接收数据到 rData
				27：主机发 NACK 结束接收
******************************************************************************************************/ 
always @ ( posedge clk_sys or negedge rst_n )
	 if( !rst_n )  
	 begin
			i 				<= 			5'd0;
			Go 			<= 			5'd0;
			C1 			<= 			9'd0;
			rData 		<= 			8'd0;
			retry_cnt 	<= 			8'd0;
			rSCL 			<= 			1'b1;
			rSDA 			<= 			1'b1;
			isAck 		<= 			1'b1;
			isDone 		<= 			1'b0;
			isOut 		<= 			1'b1;
	 end
	 else if( Start_Sig[0] )                     //I2C 数据写
	     case( i )				    
		    0: //发送IIC开始信号
		    // 【起始】SCL 保持高电平期间把 SDA 由高拉低，产生 START；相位长 250 拍。SDA：本状态有赋值
			 begin
					isOut 			<= 			1;                         //SDA端口输出
					if( C1 == PH_BEGIN ) 			
						rSCL 			<= 			1'b1;
					else if( C1 == START_SCL_LO ) 
						rSCL			<= 			1'b0;       //SCL由高变低
					if( C1 == PH_BEGIN )			
						rSDA	 		<= 			1'b1; 
					else if( C1 == START_SDA_FALL ) 
						rSDA 			<= 			1'b0;        //SDA先由高变低 
					if( C1 == PH_END_250) 
					begin 
						C1 			<= 			9'd0; 
						i 				<= 			i + 1'd1; 
					end
					else 
						C1 			<= 			C1 + 1'b1;
			 end
					  
			 1: // Write Device Addr
			 // 【装载】把器件地址(写 0xA0)装入 rData，跳到 7 逐位发送；只停留 1 拍，SCL 为低，SDA 保持
			 begin 	
						rData 		<= 			{DEV_ADDR7, 1'b0};
						i 				<= 			5'd7; 
						Go			 	<= 			i + 1'b1; 
			 end         
				 
			 2: // Wirte Word Addr
			 // 【装载】把字地址 Addr_Sig 装入 rData，跳到 7；只停留 1 拍，SCL 为低，SDA 保持
			 begin 
						rData 		<= 			Addr_Sig; 
						i 				<= 			5'd7; 
						Go 			<= 			i + 1'b1; 
			 end
					
			 3: // Write Data
			 // 【装载】把写数据 WrData 装入 rData，跳到 7；只停留 1 拍，SCL 为低，SDA 保持
			 begin 	rData 		<= 			WrData; 
						i 				<= 			5'd7; 
						Go 			<= 			i + 1'b1; 
			 end
	 
			 4: //发送IIC停止信号
			 // 【停止】SCL 高电平期间把 SDA 由低拉高，产生 STOP；SDA：本状态有赋值
			 begin
						isOut 		<= 			1'b1;
			    if( C1 == PH_BEGIN ) 
						rSCL 			<= 			1'b0;
			    else if( C1 == SCL_HI ) 
						rSCL 			<= 			1'b1;     //SCL先由低变高       
				 if( C1 == PH_BEGIN ) 
						rSDA 			<= 			1'b0;
				 else if( C1 == STOP_SDA_RISE ) 
						rSDA 			<= 			1'b1;     //SDA由低变高  
				 if( C1 == PH_END_250 ) 
				 begin 
						C1 			<= 			9'd0; 
						i 				<= 			i + 1'd1; 
				 end
				 else C1 			<= 			C1 + 1'b1; 
			 end
					 
			 5:
			 // 【完成】isDone 拉高 1 拍，通知 XR_iic_ctrl 本次事务结束；总线已 STOP，SDA 保持高
			 begin 	
						isDone 		<= 			1'b1; 
						i		 		<= 			i + 1'd1; 
			 end       //写I2C 结束
					 
			 6: 
			 // 【收尾】isDone 拉低、i 回 0，等待下一次 Start_Sig；SDA 保持 STOP 后的高电平
			 begin 	
						isDone 		<= 			1'b0; 
						i 				<= 			5'd0; 
			 end
				 
			 7,8,9,10,11,12,13,14:                         //发送Device Addr/Word Addr/Write Data
			 // 【发数据位】下标 7~14 依次对应 rData 的 bit7~bit0，MSB 先发；每位 SCL 低-高-低，SDA 每位都赋值
			 begin
						isOut 		<= 			1'b1;
						rSDA 			<= 			rData[14-i];                      //高位先发送
				  if( C1 == PH_BEGIN ) 
						rSCL 			<= 			1'b0;
			     else if( C1 == SCL_HI ) 
						rSCL 			<= 			1'b1;         //SCL高电平100个时钟周期,低电平100个时钟周期
				  else if( C1 == BIT_SCL_FALL ) 
						rSCL 			<= 			1'b0; 
				  if( C1 == BIT_END ) 
				  begin 
						C1 			<= 			9'd0; 
						i 				<= 			i + 1'd1; 
				  end     //产生250Khz的IIC时钟
				  else C1 			<= 			C1 + 1'b1;
			 end
					 
			 15:                                          // waiting for acknowledge
			 // 【等应答】isOut=0 释放 SDA 交给从机；在 SCL 高电平中点采样 sda_d1 存入 isAck。SDA 不赋值但已释放
			 begin
						isOut 		<= 			1'b0;                            //SDA端口改为输入
			     if( C1 == BIT_SMP ) 
						isAck 		<= 			sda_d1;             //读取IIC 从设备的应答信号
				  if( C1 == PH_BEGIN ) 
						rSCL			<= 			1'b0;
				  else if( C1 == SCL_HI ) 
						rSCL 			<= 			1'b1;         //SCL高电平100个时钟周期,低电平100个时钟周期
				  else if( C1 == BIT_SCL_FALL ) 
						rSCL 			<= 			1'b0;
				  if( C1 == BIT_END ) 
				  begin 
						C1 			<= 			9'd0; 
						i 				<= 			i + 1'd1; 
				  end    //产生250Khz的IIC时钟
				  else C1 			<= 			C1 + 1'b1; 
			 end
					 
			 16:
			 // 【判应答】isAck==0(ACK) 跳到 Go 指向的下一状态；NACK 则重试(RETRY_MAX 内)或放弃。SDA 不赋值（isOut 仍为 0，总线仍释放）
				 if( isAck != 0 ) begin
						if( retry_cnt >= RETRY_MAX ) begin
								retry_cnt 	<= 			8'd0;
								i 				<= 			5'd4;      //超出重试上限：先发 STOP 释放总线再回报完成（原直接跳 5，放弃时总线上没有 STOP 收尾）
						end
						else begin
								retry_cnt 	<= 			retry_cnt + 1'b1;
								i 				<= 			5'd0;      //从机忙/无应答：从起始重新走一遍（ACK 轮询）
						end
				 end
				 else begin
						retry_cnt 		<= 			8'd0;
						i 				<= 			Go;
				 end
					
  		    endcase
	
	  else if( Start_Sig[1] )                     //I2C 数据读
		    case( i )
				
			 0: // Start
			 // 【起始】同写通道 0 号状态；产生 START。SDA：本状态有赋值
			 begin
			      isOut 			<= 			1;                      //sda端口输出
			      if( C1 == PH_BEGIN ) 
						rSCL 			<= 			1'b1;
			 	   else if( C1 == START_SCL_LO ) 
						rSCL 			<= 			1'b0;      //SCL由高变低
					if( C1 == PH_BEGIN ) 
						rSDA 			<= 			1'b1; 
					else if( C1 == START_SDA_FALL ) 
						rSDA 			<= 			1'b0;     //SDA先由高变低 
					if( C1 == PH_END_250 ) 
					begin 
						C1 			<= 			9'd0; 
						i 				<= 			i + 1'd1; 
					end
					 else C1 		<= 			C1 + 1'b1;
			 end
					  
			 1: // Write Device Addr(设备地址)
			 // 【装载】第一阶段：装入器件地址(写 0xA0)，跳到 9；1 拍，SCL 为低，SDA 保持
			 begin 
						rData 		<= 			{DEV_ADDR7, 1'b0}; 
						i 				<= 			5'd9; 
						Go 			<= 			i + 1'b1; 
			 end
					 
			 2: // Wirte Word Addr(EEPROM的写地址)
			 // 【装载】装入 EEPROM 字地址 Addr_Sig，跳到 9；1 拍，SCL 为低，SDA 保持
			 begin 	rData 			<= 			Addr_Sig; 
						i 					<= 			5'd9; 
						Go 				<= 			i + 1'b1; 
			 end
					
			 3: // Start again
			 // 【重复起始】产生 Repeated START：C1=RST_SDA_HI(25) 时 SCL 仍为低，先把 SDA 抬回高；
			 // SCL 在 C1=SCL_HI(50) 抬高时 SDA 已稳定 500ns；C1=RST_SDA_FALL(150) 再把 SDA 拉低
			 //（此时 SCL 为高）-> 正好是 START。全程 SDA 的跳变都落在 SCL 为低的窗口内，
			 // 不会再出现“SCL 与 SDA 同拍跳变”被从机误判成 STOP 的竞态。
			 begin
						isOut 			<= 			1'b1;
			     if( C1 == PH_BEGIN ) 
						rSCL 				<= 			1'b0;
				  else if( C1 == SCL_HI ) 
						rSCL 				<= 			1'b1; 
				  else if( C1 == RST_SCL_LO ) 
						rSCL 				<= 			1'b0;
			     if( C1 == PH_BEGIN ) 
						rSDA 				<= 			1'b0; 
				  else if( C1 == RST_SDA_HI ) 
						rSDA 				<= 			1'b1;
				  else if( C1 == RST_SDA_FALL ) 
						rSDA 				<= 			1'b0;  
				  if( C1 == RST_END ) 
				  begin 
						C1 				<=	 			9'd0; 
						i 					<= 			i + 1'd1; 
				  end
				  else C1 				<= 			C1 + 1'b1;
			 end
					 
			 4: // Write Device Addr ( Read )
			 // 【装载】装入器件地址(读 0xA1)，跳到 9；1 拍，SCL 为低，SDA 保持
			 begin 
						rData 			<= 			{DEV_ADDR7, 1'b1}; 
						i 					<= 			5'd9; 
						Go 				<= 			i + 1'b1; 
			 end
					
			 5: // Read Data
			 // 【装载】准备接收：rData 清零并跳到 19；1 拍，SCL 为低，SDA 保持
			 begin 	
						rData 			<= 			8'd0; 
						i 					<= 			5'd19; 
						Go 				<= 			i + 1'b1; 
			 end
				 
			 6: //发送IIC停止信号
			 // 【停止】SCL 高电平期间 SDA 由低拉高，产生 STOP；SDA：本状态有赋值
			 begin
						isOut		 		<= 			1'b1;
			     if( C1 == PH_BEGIN ) 
						rSCL 				<= 			1'b0;
				  else if( C1 == SCL_HI ) 
						rSCL 				<= 			1'b1; 
				  if( C1 == PH_BEGIN ) 
						rSDA 				<= 			1'b0;
				  else if( C1 == STOP_SDA_RISE ) 
						rSDA 				<= 			1'b1;
				  if( C1 == PH_END_250 ) 
				  begin 
						C1 				<= 			9'd0; 
						i 					<= 			i + 1'd1; 
				  end
				  else C1 				<= 			C1 + 1'b1; 
			 end
					 
			 7:                                                       //写I2C 结束
			 // 【完成】isDone 拉高 1 拍；总线已 STOP，SDA 保持高
			 begin 	isDone 			<= 			1'b1; 
						i 					<= 			i + 1'd1; 
			 end
					 
			 8: 
			 // 【收尾】isDone 拉低、i 回 0；SDA 保持高
			 begin 	
						isDone 			<= 			1'b0; 
						i 					<= 			5'd0; 
			 end
				 
			 9,10,11,12,13,14,15,16:                                  //发送Device Addr(write)/Word Addr/Device Addr(read)
			 // 【发地址】下标 9~16 依次发出 器件地址(写)/字地址/器件地址(读)，MSB 先发；SDA 每位都赋值
			 begin
						isOut 			<= 			1'b1;					      
						rSDA 				<= 			rData[16-i];                                //高位先发送
				   if( C1 == PH_BEGIN ) 
						rSCL 				<= 			1'b0;
					else if( C1 == SCL_HI ) 
						rSCL			 	<= 			1'b1;                   //SCL高电平100个时钟周期,低电平100个时钟周期
					else if( C1 == BIT_SCL_FALL ) 
						rSCL 				<= 			1'b0; 
					if( C1 == BIT_END ) 
					begin 
						C1 				<= 			9'd0; 
						i 					<= 			i + 1'd1; 
					end   //产生250Khz的IIC时钟
					else C1 				<= 			C1 + 1'b1;
			 end
			       
			 17: // waiting for acknowledge
			 // 【等应答】isOut=0 释放 SDA，在 SCL 高电平中点采样应答到 isAck。SDA 不赋值但已释放
			 begin
						isOut 			<= 			1'b0;                                       //SDA端口改为输入
			 	   if( C1 == BIT_SMP ) 
						isAck 			<= 			sda_d1;                        //读取IIC 的应答信号
					if( C1 == PH_BEGIN ) 
						rSCL	 			<= 			1'b0;
					else if( C1 == SCL_HI ) 
						rSCL 				<= 			1'b1;                 //SCL高电平100个时钟周期,低电平100个时钟周期
					else if( C1 == BIT_SCL_FALL ) 
						rSCL 				<= 			1'b0;
					if( C1 == BIT_END ) 
					begin 
						C1 				<= 			9'd0; 
						i 					<= 			i + 1'd1; 
					end     //产生250Khz的IIC时钟
					else C1 				<= 			C1 + 1'b1; 
			 end
					 
			 18:
			 // 【判应答】同写通道的 16 号状态；SDA 不赋值（isOut 仍为 0，总线仍由从机掌控）
				      if( isAck != 0 ) begin
						if( retry_cnt >= RETRY_MAX ) begin
								retry_cnt 	<= 			8'd0;
								i 				<= 			5'd6;      //超出重试上限：先发 STOP 释放总线再回报完成（原直接跳 7，放弃时总线上没有 STOP 收尾）
						end
						else begin
								retry_cnt 	<= 			retry_cnt + 1'b1;
								i 				<= 			5'd0;
						end
				      end
				      else begin
						retry_cnt 		<= 			8'd0;
						i 				<= 			Go;
				      end
					 
			 19,20,21,22,23,24,25,26: // Read data
			 // 【收数据位】下标 19~26 收 8 位数据，MSB 先入 rData；isOut=0 由从机驱动 SDA，rSDA 不参与
			 begin
						isOut 			<= 			1'b0;
			     if( C1 == BIT_SMP ) 
						rData[26-i] 	<= 			sda_d1;                              //高位先接收
				  if( C1 == PH_BEGIN ) 
						rSCL 				<= 			1'b0;
				  else if( C1 == SCL_HI ) 
						rSCL 				<= 			1'b1;                  //SCL高电平100个时钟周期,低电平100个时钟周期
				  else if( C1 == BIT_SCL_FALL ) 
						rSCL 				<= 			1'b0; 
				  if( C1 == BIT_END ) 
				  begin 
						C1 				<= 			9'd0; 
						i 					<= 			i + 1'd1; 
				  end     //产生250Khz的IIC时钟
				  else C1 				<= 			C1 + 1'b1;
			 end	  
					 
			 27: // no acknowledge
			 // 【无应答】读结束，主机发 NACK：isOut=1 且显式把 rSDA 置 1（SDA 保持高）
			 begin
						isOut 			<= 			1'b1;
						rSDA 				<= 			1'b1;			//NACK：读结束保持 SDA 高
				  if( C1 == PH_BEGIN ) 
						rSCL 				<= 			1'b0;
				  else if( C1 == SCL_HI ) 
						rSCL 				<= 			1'b1;                  //SCL高电平100个时钟周期,低电平100个时钟周期
				  else if( C1 == BIT_SCL_FALL ) 
						rSCL 				<= 			1'b0;
				  if( C1 == BIT_END ) 
				  begin 
						C1 				<= 			9'd0; 
						i 					<= 			Go; 
				  end    //产生250Khz的IIC时钟
				  else C1 				<= 			C1 + 1'b1; 
			end
				
			endcase		
		
endmodule