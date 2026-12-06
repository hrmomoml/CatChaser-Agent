"""PC serial reader: python -m catplay_bridge.client --port COM4."""
import argparse,socket,time
import serial
from .core import Detector,parse_frame
from .network import receive,send

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',default='COM4');p.add_argument('--host',default='192.168.127.10');p.add_argument('--wifi-host');p.add_argument('--tcp-port',type=int,default=8766);p.add_argument('--threshold',type=float,default=180)
    p.add_argument("--profile",choices=("default","touchlead"),default="default")
    p.add_argument("--double-window",type=float,default=.45)
    args=p.parse_args();detector=Detector(args.threshold,args.profile,args.double_window)
    try:conn=socket.create_connection((args.host,args.tcp_port),timeout=2)
    except OSError as error:
        if not args.wifi_host:raise
        print(f'Wired connect failed: {error}; explicitly configured Wi-Fi: {args.wifi_host}',flush=True)
        conn=socket.create_connection((args.wifi_host,args.tcp_port),timeout=2)
    conn.settimeout(10) # A preempting server may wait up to 8s for old action exit.
    with conn,conn.makefile('rb') as replies,serial.Serial(args.port,115200,timeout=.2) as device:
        time.sleep(1.5);device.reset_input_buffer();device.readline();last=time.perf_counter();seq=0;buffer=b''
        while True:
            buffer+=device.read(max(1,device.in_waiting))
            if len(buffer)>65536:raise ValueError('Serial buffer overflow')
            if time.perf_counter()-last>1:raise TimeoutError('Serial data lost; session aborted')
            while b'\n' in buffer:
                line,buffer=buffer.split(b'\n',1);now=max(time.perf_counter(),last+1e-6)
                event=detector.update(parse_frame(line),now);last=now;seq+=1
                send(conn,{'seq':seq,'action':None if event is None else event['action']})
                reply=receive(replies)
                if reply.get('ack')!=seq:raise RuntimeError(f'Bad acknowledgement: {reply}')
                if event:print({'gesture':event,'server':reply},flush=True)
            if len(buffer)>8192:raise ValueError('Serial buffer overflow')
if __name__=='__main__':main()
