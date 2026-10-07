"""小车协议V1：标准库编解码；串口监视/发送需另装pyserial。

运行示例：python tools/robot_uart.py --port COM5
手动持续前进：... --port COM5 --manual 1（每100ms发送一次；Ctrl+C尝试发送停止）
只生成报文：... --encode 00 01 00 --seq 7
解码粘贴的十六进制：... --decode "aa 55 ..."
"""
from __future__ import annotations
import argparse
import binascii
import json
import struct
import time

SYNC=b'\xaa\x55'
MODE={0:'手动',1:'手势预留',2:'循迹',3:'红外避障',4:'三路超声波避障',7:'三路避障兼容模式',8:'仅测距'}
AVOID={0:'等待探头',1:'前进',2:'停车选路',3:'左转',4:'右转',5:'恢复',6:'受阻停车',7:'故障停车',8:'减速',9:'左弧线',10:'右弧线'}
FAULT={0:'前距无效或过期',1:'左距无效或过期',2:'右距无效或过期',3:'左编码器未初始化',4:'右编码器未初始化',5:'避障受阻',6:'避障故障',7:'手动失联停车',8:'曾出现CRC错误',9:'曾出现接收队列溢出',10:'曾出现格式错误或残帧超时',11:'距离安全条件不满足',12:'起动或换向等待'}
RESULT={0:'已接受（仍受安全门控）',1:'未知命令',2:'参数错误并拒绝',3:'不支持消息类型',4:'命令负载长度错误'}

def encode(kind:int,payload:bytes,seq:int=0)->bytes:
    if len(payload)>32:raise ValueError('负载最多32字节')
    body=bytes((1,kind,len(payload),seq))+payload
    return SYNC+body+struct.pack('<H',binascii.crc_hqx(body,0xffff))

class Decoder:
    """流式解析：可分段输入、多包连发、任意负载；CRC坏包逐字节重新找头。

    timeout用于串口残帧。调用feed(b'')也会清除超过20ms无新字节的半包。
    电脑端应每次有可读字节就读取，不要等到几十毫秒后才批量读取。
    """
    def __init__(self,timeout:float=.020):
        self.buffer=bytearray();self.last=None;self.timeout=timeout;self.bad_crc=0

    def feed(self,data:bytes,now:float|None=None)->list[dict]:
        now=time.monotonic() if now is None else now
        if self.last is not None and now-self.last>self.timeout:self.buffer.clear()
        if data:self.last=now;self.buffer.extend(data)
        packets=[]
        while True:
            i=self.buffer.find(SYNC)
            if i<0:
                self.buffer[:]=b'\xaa' if self.buffer.endswith(b'\xaa') else b''
                break
            if i:del self.buffer[:i]
            if len(self.buffer)<6:break
            if self.buffer[2]!=1 or self.buffer[4]>32:
                del self.buffer[0];continue
            n=8+self.buffer[4]
            if len(self.buffer)<n:break
            raw=bytes(self.buffer[:n])
            if binascii.crc_hqx(raw[2:-2],0xffff)!=int.from_bytes(raw[-2:],'little'):
                self.bad_crc+=1;del self.buffer[0];continue
            packets.append({'type':raw[3],'seq':raw[5],'payload':raw[6:-2]})
            del self.buffer[:n]
        return packets

def describe(packet:dict)->dict:
    kind,seq,p=packet['type'],packet['seq'],packet['payload']
    if kind==0x80 and len(p)==4:
        cmd,result,mode,motor=p
        return {'消息':'指令回复','序号':seq,'命令':cmd,'结果':RESULT.get(result,result),'模式':MODE.get(mode,mode),'命令方向':motor}
    if kind==0x20 and len(p)==28:
        mode,avoid,fault,front,left,right,ml,mr,tl,tr,motor,valid,status,last,flags,uptime=struct.unpack('<BB8HBBHBBI',p)
        def distance(v):return None if v==0xffff else v
        return {'消息':'状态','序号':seq,'运行毫秒':uptime,'模式':MODE.get(mode,mode),'避障':AVOID.get(avoid,avoid),
                '故障位':fault,'原因':[v for bit,v in FAULT.items() if fault&(1<<bit)],
                '距离毫米':{'前':distance(front),'左':distance(left),'右':distance(right)},
                '实测内部刻度':[ml,mr],'目标内部刻度':[tl,tr],'最终方向':motor,'有效探头掩码':valid,
                '探头测量状态':[status&7,(status>>3)&7,(status>>6)&7],
                '最后接受命令序号':last,'标志':flags}
    return {'消息类型':kind,'序号':seq,'负载':p.hex(' ')}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--encode',nargs=3,metavar=('CMD','D1','D2'))
    ap.add_argument('--seq',type=int,default=0)
    ap.add_argument('--decode');ap.add_argument('--port');ap.add_argument('--manual',type=int,choices=range(11))
    args=ap.parse_args()
    if args.encode:
        print(encode(0x10,bytes(int(v,16) for v in args.encode),args.seq).hex(' '));return
    if args.decode:
        for p in Decoder().feed(bytes.fromhex(args.decode)):print(json.dumps(describe(p),ensure_ascii=False))
        return
    if not args.port:ap.error('指定--port，或使用--encode/--decode')
    try:import serial
    except ImportError:ap.error('串口模式需安装pyserial：python -m pip install pyserial')
    seq=args.seq;next_send=0;parser=Decoder()
    with serial.Serial(args.port,9600,timeout=.005) as port:
        # 板上复位后RX需要至少10位高电平才接收，留出启动空闲。
        time.sleep(.05)
        try:
            while True:
                now=time.monotonic()
                if args.manual is not None and now>=next_send:
                    port.write(encode(0x10,bytes((0,args.manual,0)),seq));seq=(seq+1)&255;next_send=now+.1
                data=port.read(max(1,port.in_waiting))
                for p in parser.feed(data):print(json.dumps(describe(p),ensure_ascii=False),flush=True)
        except KeyboardInterrupt:
            if args.manual is not None:
                port.write(encode(0x10,b'\0\0\0',seq));port.flush()
                # 停止报文不能保证送达；500ms板端看门狗仍是断线停车的保障。

if __name__=='__main__':main()
