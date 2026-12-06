"""Serial gestures drive real fixed-base MuJoCo; no ROS or motor connection."""
import argparse,json,math,select,socket,time
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
import yaml
from .core import ACTIONS,Detector,parse_frame
from .udp_server import Dispatcher,serve_one
from .web_ui import WebUI
from .simulate import runner_functions,commands

class LiveLoop:
    def __init__(self,root,model,profile='default',double_window=.45,threshold=180,require_serial=True,preempt=True,max_stall=.5):
        self.returning=False;self.web=None;self.preempt=preempt;self.preemptions=0
        self.require_serial=require_serial
        self.root=Path(root).resolve();model=Path(model).resolve()
        self.functions=runner_functions(self.root)
        cfg=yaml.safe_load((self.root/'profile.yaml').read_text(encoding='utf-8'))
        tree=ET.parse(model);base=tree.find(".//body[@name='base_link']")
        if base is None or base.find("joint[@type='free']") is None:raise ValueError('Expected floating base_link in source model')
        base.remove(base.find("joint[@type='free']"));base.set('pos','0 0 1.2')
        tree.find('compiler').set('meshdir',str(model.parent.parent/'meshes'))
        self.m=mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'));self.d=mujoco.MjData(self.m)
        self.steps=round(.02/self.m.opt.timestep)
        if self.steps<1 or not math.isclose(self.steps*self.m.opt.timestep,.02,abs_tol=1e-9):raise ValueError('Physics timestep must divide 20ms')
        ids=np.array([mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_JOINT,n) for n in cfg['joint_names']])
        self.acts=np.array([mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_ACTUATOR,n) for n in cfg['joint_names']])
        if (ids<0).any() or (self.acts<0).any():raise ValueError('Missing configured joint or actuator')
        self.qi=self.m.jnt_qposadr[ids];self.vi=self.m.jnt_dofadr[ids]
        self.default=np.asarray(cfg['default_position'],dtype=float)
        if self.default.shape!=(23,) or not np.isfinite(self.default).all():raise ValueError('Expected 23 finite defaults')
        self.d.qpos[self.qi]=self.default;mujoco.mj_forward(self.m,self.d)
        self.detector=Detector(threshold,profile,double_window);self.buffer=b'';self.last_frame=None;self.last_tick=None;self.max_stall=max_stall
        self.commanded=self.default[13:].copy()
        self.trajectory=None;self.index=0;self.started=[];self.completed=0;self.rejected=0;self.frames=0
    def feed(self,chunk,clock=time.perf_counter):
        self.buffer+=chunk
        if len(self.buffer)>65536:raise ValueError('Serial buffer overflow')
        events=[]
        while b'\n' in self.buffer:
            line,self.buffer=self.buffer.split(b'\n',1);now=clock()
            if self.last_frame is not None and now<=self.last_frame and clock is time.perf_counter:now=self.last_frame+1e-6
            event=self.detector.update(parse_frame(line),now);self.last_frame=now;self.frames+=1
            events.extend(self.detector.notices)
            if event:
                result=self.play(event['action']);events.append({**event,'status':result})
                if self.web:self.web.observe(event['sensor'],event['action'],result,self.detector.profile)
        if len(self.buffer)>8192:raise ValueError('Serial buffer overflow')
        return events
    def telemetry(self):
        return {"action":self.started[-1] if self.started and self.trajectory is not None else None,"phase":("returning" if self.returning else "playing") if self.trajectory is not None else "idle","preemptions":self.preemptions,"completed":self.completed}
    def play(self,action,sensor=None):
        if type(action)!=int or action not in ACTIONS:raise ValueError('Invalid action')
        busy=self.trajectory is not None
        if busy and not self.preempt:self.rejected+=1;return 'busy_rejected'
        targets,_=commands(self.functions,self.root,action)
        current=self.commanded.copy();transition=[current.copy()]
        while np.max(np.abs(current-targets[0]))>1e-7:
            current=self.functions['step'](current,targets[0],.02,.5);transition.append(current.copy())
        self.trajectory=np.concatenate((np.asarray(transition),targets[1:]))
        if np.max(np.abs(np.diff(self.trajectory,axis=0)))/.02>.500001:raise ValueError('Preemption exceeds velocity limit')
        self.returning=False;self.index=0;self.started.append(action)
        if busy:self.preemptions+=1
        status='preempted' if busy else 'started'
        print({'action':action,'status':status,'transition_seconds':len(transition)*.02},flush=True)
        return status
    def tick(self,now):
        if not math.isfinite(now) or (self.last_tick is not None and now<=self.last_tick):raise ValueError('Nonmonotonic simulation clock')
        if self.max_stall is not None and self.last_tick is not None and now-self.last_tick>self.max_stall:raise TimeoutError('Simulation scheduling stalled >0.5s')
        if self.require_serial and (self.last_frame is None or now-self.last_frame>1):raise TimeoutError('No valid serial frame within 1s')
        self.last_tick=now;goal=self.default.copy()
        if self.trajectory is not None:goal[13:]=self.trajectory[self.index]
        self.commanded=goal[13:].copy()
        for _ in range(self.steps):
            torque=120*(goal-self.d.qpos[self.qi])-8*self.d.qvel[self.vi]+self.d.qfrc_bias[self.vi]
            self.d.ctrl[self.acts]=np.clip(torque,self.m.actuator_ctrlrange[self.acts,0],self.m.actuator_ctrlrange[self.acts,1])
            mujoco.mj_step(self.m,self.d)
        if not np.isfinite(self.d.qpos).all() or not np.isfinite(self.d.qvel).all():raise RuntimeError('Nonfinite physics state')
        if any(w.number for w in self.d.warning):raise RuntimeError('MuJoCo numerical warning')
        if np.max(np.abs(self.d.qpos[self.qi]-goal))>.2:raise RuntimeError('Tracking error exceeds 0.2 rad')
        if self.trajectory is not None:
            self.index+=1
            if self.index==len(self.trajectory):self.trajectory=None;self.completed+=1

def headless_stream_test(root,model):
    loop=LiveLoop(root,model,preempt=False);positions=[]
    # 60-channel wire frames, split across reads. Default single, rejected busy
    # single, then double after action2 returns. Physical steps throughout.
    for i in range(4000):
        now=i*.02;v=[0.]*60
        if 5<=i<15 or 105<=i<115 or 1105<=i<1110 or 1117<=i<1122:v[0]=600
        raw=(','.join(map(str,v))+'\n').encode()
        loop.feed(raw[:17],lambda:now)
        loop.feed(raw[17:],lambda:now)
        loop.tick(now);positions.append(loop.d.qpos[loop.qi].copy())
    if loop.started[0]!=2 or len(loop.started)!=2 or loop.started[1] not in (5,6,9):raise AssertionError(loop.started)
    if loop.completed!=2 or loop.rejected!=1:raise AssertionError((loop.completed,loop.rejected))
    error=float(np.max(np.abs(loop.d.qpos[loop.qi]-loop.default)))
    motion=float(np.max(np.ptp(positions,axis=0)))
    if error>=.05 or motion<=.01:raise AssertionError((error,motion))
    # Verify real stream error paths after physics integration.
    failures=[]
    for operation in (lambda:loop.feed(b'1,2\n',lambda:81),lambda:loop.tick(80.6),lambda:loop.tick(79)):
        try:operation()
        except (ValueError,TimeoutError) as error_obj:failures.append(str(error_obj))
        else:raise AssertionError('Invalid stream/clock was accepted')
    try:
        for i in range(1,60):loop.tick(79.98+i*.02)
    except TimeoutError as error_obj:
        if 'serial' not in str(error_obj):raise
        failures.append(str(error_obj))
    else:raise AssertionError('Serial silence was accepted')
    return {'mode':'synthetic serial chunks, real mj_step, fixed base','frames':loop.frames,'sim_seconds':loop.d.time,'started':loop.started,'completed':loop.completed,'busy_rejected':loop.rejected,'motion_rad':motion,'return_error_rad':error,'error_checks':failures}

class SimulationRunner:
    """Adapter for the same UDP Dispatcher used by the robot endpoint."""
    def __init__(self,loop):self.loop=loop;self.stopping=False;self.action=None
    def status(self):
        running=self.loop.trajectory is not None
        return {'config_revision':getattr(self.loop.detector,'ui_revision',0),'config':{'threshold':self.loop.detector.threshold,'double_window':self.loop.detector.double_window},'running':running,'current':{'action':self.action} if running else None,
                **self.loop.telemetry(),'mode':'mujoco','phase':('returning' if self.stopping else 'playing') if running else 'idle'}
    def ingest(self,msg):
        if 'telemetry' in msg:
            data=msg['telemetry'];amps=data['amps'];active=data['active']
            if len(amps)!=20 or not all(type(v) in (int,float) and math.isfinite(v) and v>=0 for v in amps):raise ValueError('Invalid amplitudes')
            if active is not None and (type(active)!=int or active not in range(20)):raise ValueError('Invalid active sensor')
            if 'profile' in data:
                if data['profile'] not in ('default','touchlead'):raise ValueError('Invalid profile')
                self.loop.detector.profile=data['profile']
            lt=data.get('last_touch')
            if lt is not None:
                if not isinstance(lt,dict) or type(lt.get('seq'))!=int or lt['seq']<1 or type(lt.get('sensor'))!=int or lt['sensor'] not in range(1,21) or type(lt.get('amplitude')) not in (int,float) or not math.isfinite(lt['amplitude']) or lt['amplitude']<0:
                    raise ValueError('Invalid last_touch telemetry')
                self.loop.detector.last_touch=dict(lt);self.loop.detector.touch_seq=max(self.loop.detector.touch_seq,lt['seq'])
            self.loop.detector.amps=list(amps);self.loop.detector.active=active
            if data.get('config_revision',0)<getattr(self.loop.detector,'ui_revision',0):return
            self.loop.detector.threshold=float(data['threshold']);self.loop.detector.double_window=float(data['double_window'])
            Detector(self.loop.detector.threshold,self.loop.detector.profile,double_window=self.loop.detector.double_window)
    def record(self,msg,result):
        if self.loop.web and 'sensor' in msg:self.loop.web.observe(msg['sensor'],msg['action'],result,self.loop.detector.profile)
    def run(self,action):
        if type(action)!=int or action not in ACTIONS:raise ValueError('Invalid action')
        status=self.loop.play(action)
        if status!='busy_rejected':self.action=action;self.stopping=False
        return 'busy' if status=='busy_rejected' else status
    def stop(self):
        if self.loop.trajectory is None:return 'idle'
        if self.stopping:return 'stopping'
        # Start from the last commanded target; preserve 0.5 rad/s limit.
        current=self.loop.commanded.copy()
        goal=self.loop.default[13:];trajectory=[current.copy()]
        while np.max(np.abs(current-goal))>1e-7:
            current=self.loop.functions['step'](current,goal,.02,.5);trajectory.append(current.copy())
        self.loop.trajectory=np.asarray(trajectory);self.loop.index=0;self.stopping=True;self.loop.returning=True
        return 'stopping'

def udp_viewer(loop,bind,port,web=None):
    import mujoco.viewer
    dispatcher=Dispatcher(SimulationRunner(loop))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((bind,port));sock.setblocking(False)
        with mujoco.viewer.launch_passive(loop.m,loop.d) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:]=[0,0,1.2];viewer.cam.distance=3
            deadline=time.perf_counter()
            print(f'MuJoCo UDP {sock.getsockname()}; no serial or hardware output',flush=True)
            while viewer.is_running():
                if web:web.pump(loop.detector,loop.play,loop.telemetry)
                readable,_,_=select.select([sock],[],[],0)
                if readable:serve_one(sock,dispatcher)
                now=time.perf_counter()
                if now-deadline>.5:deadline=now
                if now>=deadline:
                    with viewer.lock():loop.tick(now)
                    viewer.sync();deadline+=.02
                time.sleep(.001)

def main():
    p=argparse.ArgumentParser()
    inputs=p.add_mutually_exclusive_group();inputs.add_argument('--port');inputs.add_argument('--udp-port',type=int)
    p.add_argument('--udp-bind',default=None)
    p.add_argument('--actions-dir',type=Path,default=Path('catplay_bridge/.local/actions'));p.add_argument('--model',type=Path,default=Path('catplay_bridge/.local/rpo_description/mjcf/rpo.xml'));p.add_argument('--profile',choices=('default','touchlead'),default='default');p.add_argument('--double-window',type=float,default=.45);p.add_argument('--threshold',type=float,default=180);p.add_argument('--headless-stream-test',action='store_true');p.add_argument('--output',type=Path)
    p.add_argument("--reject-busy",action="store_true",help="Disable default smooth preemption")
    p.add_argument("--web-port",type=int,default=8765);p.add_argument("--no-web",action="store_true")
    a=p.parse_args()
    if a.udp_bind is not None and a.udp_port is None:p.error('--udp-bind requires --udp-port')
    if a.udp_port is not None and not 1<=a.udp_port<=65535:p.error('Invalid UDP port')
    if a.headless_stream_test:
        if a.port or a.udp_port:p.error('Headless synthetic stream cannot use live input')
        report=headless_stream_test(a.actions_dir,a.model);print(json.dumps(report,indent=2))
        if a.output:a.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
        return
    loop=LiveLoop(a.actions_dir,a.model,a.profile,a.double_window,a.threshold,require_serial=a.udp_port is None,preempt=not a.reject_busy,max_stall=5.0)
    web=None if a.no_web else WebUI(a.web_port)
    loop.web=web
    if a.udp_port is not None:
        udp_viewer(loop,a.udp_bind or '0.0.0.0',a.udp_port,web)
        return
    import serial
    import mujoco.viewer
    with serial.Serial(a.port or 'COM4',115200,timeout=0) as device:
        time.sleep(1.5);device.reset_input_buffer();device.timeout=.5;device.readline();device.timeout=0
        with mujoco.viewer.launch_passive(loop.m,loop.d) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:]=[0,0,1.2];viewer.cam.distance=3
            deadline=time.perf_counter();start=deadline
            print(f'Live {device.port} 115200 profile={a.profile}; close viewer or Ctrl+C to stop',flush=True)
            while viewer.is_running():
                if web:web.pump(loop.detector,loop.play,loop.telemetry)
                for event in loop.feed(device.read(device.in_waiting)):print(event,flush=True)
                now=time.perf_counter()
                if loop.last_frame is None:
                    if now-start>1:raise TimeoutError('No initial valid serial frame')
                else:
                    if loop.last_tick is None:deadline=now
                    if now>=deadline:
                        if now-deadline>.5:deadline=now
                        with viewer.lock():loop.tick(now)
                        viewer.sync();deadline+=.02
                time.sleep(.001)
if __name__=='__main__':main()
