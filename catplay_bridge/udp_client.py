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
        timeout=.25 if cmd=='status' else (10 if cmd in ('run','stop') else 2)
        self.sock.settimeout(timeout)
        self.sock.send(json.dumps(payload,allow_nan=False).encode())
        deadline=time.monotonic()+timeout
        for attempt in range(4):
            if attempt:
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError(f'{cmd} ACK deadline exceeded')
                self.sock.settimeout(remaining)
            reply=json.loads(self.sock.recv(4097))
            if reply.get('status')=='error':raise RuntimeError(reply)
            if reply.get('cmd_id')==cid:return reply
        raise RuntimeError(f'Unexpected ACK: {reply}')
    def close(self):self.sock.close()

def poll_status(link,detector,robot,config_revision):
    telemetry={
        'amps':list(getattr(detector,'amps',[0]*20)),
        'active':detector.active,
        'profile':detector.profile,
        'threshold':detector.threshold,
        'double_window':detector.double_window,
        'config_revision':config_revision,
        'last_touch':detector.last_touch,
    }
    try:reply=link.request('status',telemetry=telemetry)
    except TimeoutError as err:
        print({'status_timeout':str(err)},flush=True)
    else:
        info=reply['info']
        robot.update(info)
        if info.get('config_revision',0)>config_revision:
            config_revision=info['config_revision']
            detector.threshold=info['config']['threshold']
            detector.double_window=info['config']['double_window']
            detector.pending=None
    return config_revision

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',default='COM13');p.add_argument('--host',default='10.183.111.146');p.add_argument('--wifi-host');p.add_argument('--udp-port',type=int,default=5005);p.add_argument('--profile',choices=('default','touchlead'),default='touchlead');p.add_argument('--threshold',type=float,default=220);p.add_argument('--raw-log',default=None)
    p.add_argument("--double-window",type=float,default=.45)
    p.add_argument("--web-port",type=int,default=8765);p.add_argument("--no-web",action="store_true")
    a=p.parse_args();d=Detector(a.threshold,a.profile,a.double_window);link=Link(a.host,a.udp_port,a.wifi_host)
    web=None if a.no_web else WebUI(a.web_port)
    robot={"phase":"waiting","action":None,"preemptions":0,"completed":0};next_status=0.;config_revision=0
    def run_action(action,sensor=None):
        reply=link.request("run",action=action,sensor=sensor);robot.update(reply["info"]);return reply["status"]
    try:
        raw_log=a.raw_log or f"catplay_bridge/.local/live_demo_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        with open(raw_log,'x',newline='',encoding='utf-8') as log,serial.Serial(a.port,115200,timeout=.2) as device:
            writer=csv.writer(log);writer.writerow(['monotonic','raw60','event']);time.sleep(1.5);device.reset_input_buffer();device.readline();last=time.perf_counter();buffer=b''
            while True:
                if web:web.pump(d,run_action,lambda:robot)
                buffer+=device.read(max(1,device.in_waiting));now=time.perf_counter()
                if len(buffer)>65536:raise ValueError('Serial buffer overflow')
                if now-last>3:
                    print({'serial_error':'No valid 60-float frame for >3s','port':a.port},flush=True)
                    raise TimeoutError(f'Serial data lost on {a.port}')
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1);now=max(time.perf_counter(),last+1e-6);event=d.update(parse_frame(line),now);last=now
                    writer.writerow([now,line.decode('ascii'),json.dumps(event)]);log.flush()
                    for notice in d.notices:print(notice,flush=True)
                    if event:
                        print({'trigger':event},flush=True)
                        reply=link.request('run',**event);print(reply,flush=True);robot.update(reply['info'])
                        if web:web.observe(event['sensor'],event['action'],reply['status'],d.profile)
                if time.perf_counter()>=next_status:
                    config_revision=poll_status(link,d,robot,config_revision)
                    next_status=time.perf_counter()+.2
                if len(buffer)>8192:raise ValueError('Serial buffer overflow')
    finally:
        try:print(link.request('stop'),flush=True)
        finally:link.close()
if __name__=='__main__':main()
