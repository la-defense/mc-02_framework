#!/usr/bin/env python3
"""有限次数发送全零mode=0帧并统计空闲状态回包；默认仅打印中立帧，不打开串口。"""
import argparse
import json
import struct
import time

def crc16(data):
    """SP CRC16，初值FFFF、反射多项式8408，无末尾异或。"""
    result=0xffff
    for byte in data:
        result^=byte
        for _ in range(8):
            result=(result>>1)^(0x8408 if result&1 else 0)
    return result

def neutral_frame():
    """固定mode=0、六字段全零，不提供改变模式或数值的参数。"""
    payload=struct.pack('<2sB6f',b'SP',0,0,0,0,0,0,0)
    return payload+struct.pack('<H',crc16(payload))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',help='显式指定已烧录隔离诊断版的串口；省略时只显示字节')
    parser.add_argument('--count',type=int,default=10,help='发送帧数，1到50')
    args=parser.parse_args()
    if not 1<=args.count<=50:parser.error('count必须在1到50之间')
    frame=neutral_frame()
    if not args.port:
        print(json.dumps({'mode':0,'bytes':len(frame),'hex':frame.hex(),'serial_opened':False}));return 0
    import serial # 只有显式打开串口时才需要pyserial，离线测试不依赖该包。
    buffer=bytearray();valid=0;bad=0
    with serial.Serial(args.port,921600,timeout=.02,write_timeout=.2) as link:
        for _ in range(args.count):
            if link.write(frame)!=len(frame):raise RuntimeError('串口未写完一帧，已停止')
            end=time.monotonic()+.05
            while time.monotonic()<end:
                buffer.extend(link.read(1024))
                while len(buffer)>=43:
                    if buffer[:2]!=b'SP':del buffer[0];continue
                    if crc16(buffer[:41])!=struct.unpack_from('<H',buffer,41)[0]:
                        bad+=1;del buffer[0];continue
                    if buffer[2]!=0:raise RuntimeError('回包非空闲mode=0，已停止发送')
                    valid+=1;del buffer[:43]
                if len(buffer)>4096:raise RuntimeError('接收缓冲超出限制，已停止')
    print(json.dumps({'sent':args.count,'mode':0,'valid_status':valid,'crc_errors':bad}))
    return 0 if valid else 2

if __name__=='__main__':raise SystemExit(main())
