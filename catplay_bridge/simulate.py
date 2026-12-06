"""Real MuJoCo fixed-base tracking of archive runner transformations, without ROS mocking."""
import argparse,ast,hashlib,json,math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml
import mujoco
from .core import Detector

def runner_functions(root):
    source=root/'runner.py';tree=ast.parse(source.read_text(encoding='utf-8'))
    # Execute original pure trajectory functions only. Never replace ROS or fcntl modules.
    tree.body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name!='main']
    scope={'np':np,'yaml':yaml,'ROOT':root,'math':math}
    exec(compile(tree,str(source),'exec'),scope)
    return scope

def commands(f,root,number):
    cfg=yaml.safe_load((root/'profile.yaml').read_text());start=np.array(cfg['default_position'][13:])
    times,ref,bounds=f['load'](number);amp,freq=f['action_settings'](number,1.,2.)
    times=f['action_timeline'](times,ref,number,freq)
    targets=start+amp*(ref-start) if number==2 else f['scaled_targets'](ref,start,amp)
    if number in (2,7,8):targets,factor=f['fit_targets_to_limits'](targets,start,bounds)
    if number==2:targets=f['right_angle_elbows'](targets,times)
    raised,targets=f['raise_targets'](number,start,targets)
    f['validate'](raised,bounds);f['validate'](targets,bounds)
    result=[start.copy()];current=start.copy()
    def go(goal):
        nonlocal current
        while np.max(np.abs(current-goal))>1e-7:
            current=f['step'](current,goal,.02,.5);result.append(current.copy())
    if number in (3,4):go(raised)
    go(targets[0]);elapsed=0.
    while elapsed<times[-1]:
        candidate=np.array([np.interp(min(times[-1],elapsed+.02),times,targets[:,j]) for j in range(10)])
        distance=np.max(np.abs(candidate-current));ratio=min(1.,.5*.02/max(distance,1e-12))
        elapsed=min(times[-1],elapsed+.02*ratio)
        goal=np.array([np.interp(elapsed,times,targets[:,j]) for j in range(10)])
        current=f['step'](current,goal,.02,.5);result.append(current.copy())
    go(targets[-1]);go(start)
    result=np.array(result);f['validate'](result,bounds)
    assert np.max(np.abs(np.diff(result,axis=0)))/.02<=.500001
    assert np.max(np.abs(result[-1]-start))<1e-6
    assert np.max(np.ptp(result,axis=0))>.01
    return result,cfg

def main():
    p=argparse.ArgumentParser();p.add_argument('--actions-dir',required=True,type=Path);p.add_argument('--model',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    root=a.actions_dir.resolve();model=a.model.resolve();f=runner_functions(root)
    tree=ET.parse(model);base=tree.find(".//body[@name='base_link']")
    base.remove(base.find("joint[@type='free']"));base.set('pos','0 0 1.2')
    tree.find('compiler').set('meshdir',str(model.parent.parent/'meshes'))
    m=mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    reports=[]
    # Obtain all five basic choices through real detector transitions.
    triggered=set()
    for sensor in range(1,21):
        detector=Detector();zero=[0.]*60;high=zero.copy();high[(sensor-1)*3]=600
        detector.update(zero,0);detector.update(high,.1);detector.update(zero,.6);triggered.add(detector.update(zero,1.31)['action'])
    assert triggered=={2,3,4,7,8}
    # Exercise real double-press transitions until all random choices occur (bounded).
    for _ in range(100):
        detector=Detector();zero=[0.]*60;high=zero.copy();high[0]=600
        detector.update(zero,0);detector.update(high,.1);detector.update(zero,.2);detector.update(high,.4);triggered.add(detector.update(zero,.5)['action'])
        if len(triggered)==8:break
    assert triggered=={2,3,4,5,6,7,8,9}
    touch_triggered=set()
    for sensor in range(1,21):
        detector=Detector(profile='touchlead');zero=[0.]*60;high=zero.copy();high[(sensor-1)*3]=600
        detector.update(zero,0)
        for values,stamp in ((high,.1),(high,2.1),(high,3.),(zero,3.1)):
            event=detector.update(values,stamp)
            if event:touch_triggered.add(event['action'])
    assert touch_triggered==triggered
    for number in sorted(triggered):
        targets,cfg=commands(f,root,number);d=mujoco.MjData(m)
        ids=np.array([mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n) for n in cfg['joint_names']]);assert (ids>=0).all()
        qi=m.jnt_qposadr[ids];vi=m.jnt_dofadr[ids]
        acts=np.array([mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,n) for n in cfg['joint_names']]);assert (acts>=0).all()
        d.qpos[qi]=cfg['default_position'];mujoco.mj_forward(m,d)
        errors=[];positions=[]
        for command in targets:
            goal=np.array(cfg['default_position']);goal[13:]=command
            for _ in range(round(.02/m.opt.timestep)):
                torque=120*(goal-d.qpos[qi])-8*d.qvel[vi]+d.qfrc_bias[vi]
                d.ctrl[acts]=np.clip(torque,m.actuator_ctrlrange[acts,0],m.actuator_ctrlrange[acts,1])
                mujoco.mj_step(m,d)
            assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
            errors.append(np.max(np.abs(d.qpos[qi[13:]]-command)));positions.append(d.qpos[qi[13:]].copy())
        error=float(max(errors));motion=float(np.max(np.ptp(positions,axis=0)))
        assert error<.2,(number,error)
        assert motion>.005,(number,motion)
        assert sum(w.number for w in d.warning)==0
        reports.append({'action':number,'commands':len(targets),'sim_seconds':float(d.time),'max_tracking_error_rad':error,'motion_rad':motion})
        print(reports[-1],flush=True)
    report={'model':str(model),'runner_sha256':hashlib.sha256((root/'runner.py').read_bytes()).hexdigest(),'mode':'fixed-base RPO, gravity, torque PD; no ROS/CAN or balance validation','mujoco':mujoco.__version__,'profiles':{'default':sorted(triggered),'touchlead':sorted(touch_triggered)},'actions':reports}
    a.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
if __name__=='__main__':main()
