"""Serialized UDP compatibility endpoint. Errors are reported, never fake success."""
import argparse,json,os,select,signal,socket,subprocess,sys,time
from pathlib import Path
from .choreographer import RosRunner,add_arguments
from .core import ACTIONS

class Runner:
    def __init__(self,root,mode,preempt=False):
        self.completed=0;self.preemptions=0;self.preempt=preempt
        self.root=Path(root).resolve();self.mode=mode;self.process=None;self.action=None
        for action in ACTIONS:
            if not (self.root/f'{action}.py').is_file():raise FileNotFoundError(self.root/f'{action}.py')
    def status(self):
        if self.process is not None and self.process.poll() is not None:
            code=self.process.returncode;self.process=None;self.action=None
            if code==0:self.completed+=1
            if code!=0:raise RuntimeError(f'Action exited {code}; inspect foreground logs')
        return {'completed':self.completed,'preemptions':self.preemptions,'action':self.action,'phase':'playing' if self.process is not None else 'idle','running':self.process is not None,'current':None if self.process is None else {'action':self.action,'pid':self.process.pid},'mode':self.mode}
    def run(self,action):
        if type(action)!=int or action not in ACTIONS:raise ValueError('Invalid action')
        interrupted=self.status()['running']
        if interrupted:
            if not self.preempt:return 'busy'
            self.stop();self.preemptions+=1
        self.process=subprocess.Popen([sys.executable,str(self.root/f'{action}.py'),'--'+self.mode],cwd=self.root,start_new_session=True)
        self.action=action
        status='preempted' if interrupted else 'started'
        print({'action':action,'status':status},flush=True)
        return status
    def stop(self):
        if not self.status()['running']:return 'idle'
        proc=self.process
        os.killpg(proc.pid,signal.SIGINT)
        try:code=proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGKILL);proc.wait();self.process=None;self.action=None
            raise RuntimeError('Forced kill; interrupt release NOT confirmed')
        self.process=None;self.action=None
        if code not in (0,1,-signal.SIGINT,130):raise RuntimeError(f'Stop exited {code}; release NOT confirmed')
        return 'stopped'

class Dispatcher:
    def __init__(self,runner):self.runner=runner;self.seen={}
    def dispatch(self,msg):
        if not isinstance(msg,dict):raise ValueError('JSON object required')
        command=msg.get('cmd',msg.get('type'));cid=msg.get('cmd_id','')
        if not isinstance(cid,str) or len(cid)>128:raise ValueError('Invalid cmd_id')
        if command not in ('run','stop','status','ping'):raise ValueError('Unknown command')
        if command in ('run','stop') and not cid:raise ValueError('Mutating command requires cmd_id')
        fingerprint=json.dumps(msg,sort_keys=True,allow_nan=False)
        now=time.monotonic();self.seen={k:v for k,v in self.seen.items() if now-v[0]<300}
        if cid in self.seen:
            _,old,reply=self.seen[cid]
            if old!=fingerprint:raise ValueError('cmd_id reused with different payload')
            return reply
        if len(self.seen)>=4096:raise RuntimeError('Command cache full; retry after TTL')
        if hasattr(self.runner,'ingest'):self.runner.ingest(msg)
        action=msg.get('action')
        if command=='run':
            if isinstance(action,str) and action in {f'{n}.py' for n in ACTIONS}:action=int(action[:-3])
            if type(action)!=int or action not in ACTIONS:raise ValueError('Invalid action')
            if 'sensor' in msg and (type(msg['sensor'])!=int or msg['sensor'] not in range(1,21)):raise ValueError('Invalid sensor')
            status=self.runner.run(action)
            if hasattr(self.runner,'record'):self.runner.record({**msg,'action':action},status)
        elif command=='stop':status=self.runner.stop()
        else:status='pong' if command=='ping' else 'ok'
        reply={'type':'ack','cmd_id':cid,'status':status,'action':action,'output':msg.get('output'),'info':self.runner.status()}
        if cid:self.seen[cid]=(now,fingerprint,reply)
        return reply

def serve_one(sock,dispatcher):
    raw,peer=sock.recvfrom(4097)
    try:
        if len(raw)>4096:raise ValueError('Oversized datagram')
        reply=dispatcher.dispatch(json.loads(raw))
    except (ValueError,TypeError,RuntimeError,OSError) as error:
        reply={'type':'ack','status':'error','error':str(error)}
        print(reply,flush=True)
        sock.sendto(json.dumps(reply).encode(),peer)
        raise
    sock.sendto(json.dumps(reply,allow_nan=False).encode(),peer)

def main():
    p=argparse.ArgumentParser();p.add_argument('--bind',default='192.168.127.10');p.add_argument('--port',type=int,default=5005);p.add_argument('--actions-dir',required=True,type=Path)
    add_arguments(p)
    p.add_argument("--preempt",action="store_true")
    mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--enable-hardware',action='store_true');mode.add_argument('--mock',action='store_true');a=p.parse_args()
    if os.name!='posix':p.error('Linux required for ROS and process-group stop')
    runner=Runner(a.actions_dir,'enable-hardware' if a.enable_hardware else 'mock',preempt=a.preempt)
    with RosRunner(runner,a) as runner:
        dispatcher=Dispatcher(runner)
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            sock.bind((a.bind,a.port));sock.settimeout(.5)
            print(f'UDP {sock.getsockname()}; no queue; foreground action logs',flush=True)
            try:
                while True:
                    runner.status()
                    readable,_,_=select.select([sock],[],[],.5)
                    if readable:serve_one(sock,dispatcher)
            finally:runner.stop()
if __name__=='__main__':main()
