"""PC UDP sender with verified startup route, ACKs, strict serial and raw CSV."""
import argparse,csv,json,socket,time,uuid
import serial
from .core import Detector,parse_frame
from .web_ui import WebUI

class Link:
    def __init__(self,host,port,wifi=None):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.settimeout(2)
        self.sock.connect((host,port))
        try:self.request('ping')
        except OSError as error:
            if not wifi:self.sock.close();raise
            print(f'Wired probe failed: {error}; probing configured Wi-Fi {wifi}',flush=True)
            self.sock.connect((wifi,port));self.request('ping')
    def request(self,cmd,**fields):
        cid=uuid.uuid4().hex;payload={'cmd':cmd,'cmd_id':cid,**fields}
        self.sock.settimeout(10 if cmd in ('run','stop') else 2)
        self.sock.send(json.dumps(payload,allow_nan=False).encode())
        reply=json.loads(self.sock.recv(4097))
        if reply.get('status')=='error':raise RuntimeError(reply)
        if reply.get('cmd_id')!=cid:raise RuntimeError(f'Unexpected ACK: {reply}')
        return reply
    def close(self):self.sock.close()

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',default='COM4');p.add_argument('--host',default='192.168.127.10');p.add_argument('--wifi-host');p.add_argument('--udp-port',type=int,default=5005);p.add_argument('--profile',choices=('default','touchlead'),default='default');p.add_argument('--threshold',type=float,default=180);p.add_argument('--raw-log',required=True)
    p.add_argument("--double-window",type=float,default=.45)
    p.add_argument("--web-port",type=int,default=8765);p.add_argument("--no-web",action="store_true")
    a=p.parse_args();d=Detector(a.threshold,a.profile,a.double_window);link=Link(a.host,a.udp_port,a.wifi_host)
    web=None if a.no_web else WebUI(a.web_port)
    robot={"phase":"waiting","action":None,"preemptions":0,"completed":0};next_status=0.;config_revision=0
    def run_action(action,sensor=None):
        reply=link.request("run",action=action,sensor=sensor);robot.update(reply["info"]);return reply["status"]
    try:
        with open(a.raw_log,'x',newline='',encoding='utf-8') as log,serial.Serial(a.port,115200,timeout=.2) as device:
            writer=csv.writer(log);writer.writerow(['monotonic','raw60','event']);time.sleep(1.5);device.reset_input_buffer();device.readline();last=time.perf_counter();buffer=b''
            while True:
                if web:web.pump(d,run_action,lambda:robot)
                buffer+=device.read(max(1,device.in_waiting));now=time.perf_counter()
                if len(buffer)>65536:raise ValueError('Serial buffer overflow')
                if now-last>1:raise TimeoutError('Serial data lost')
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1);now=max(time.perf_counter(),last+1e-6);event=d.update(parse_frame(line),now);last=now
                    writer.writerow([now,line.decode('ascii'),json.dumps(event)]);log.flush()
                    for notice in d.notices:print(notice,flush=True)
                    if event:
                        print({'trigger':event},flush=True)
                        reply=link.request('run',**event);print(reply,flush=True);robot.update(reply['info'])
                        if web:web.observe(event['sensor'],event['action'],reply['status'])
                if time.perf_counter()>=next_status:
                    reply=link.request('status',telemetry={'amps':getattr(d,'amps',[0]*20),'active':d.active,'threshold':d.threshold,'double_window':d.double_window,'config_revision':config_revision})
                    robot.update(reply['info'])
                    if robot.get('config_revision',0)>config_revision:
                        config_revision=robot['config_revision'];d.threshold=robot['config']['threshold'];d.double_window=robot['config']['double_window'];d.pending=None
                    next_status=time.perf_counter()+.2
                if len(buffer)>8192:raise ValueError('Serial buffer overflow')
    finally:
        try:print(link.request('stop'),flush=True)
        finally:link.close()
if __name__=='__main__':main()
