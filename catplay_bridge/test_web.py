import contextlib,io,json,socket,unittest,urllib.error,urllib.request
from pathlib import Path
from catplay_bridge.live_mujoco import LiveLoop,SimulationRunner
from catplay_bridge.udp_server import Dispatcher,serve_one
from catplay_bridge.web_ui import WebUI
from catplay_bridge.core import Detector
class WebTests(unittest.TestCase):
 def test_status_logging_keeps_errors(self):
  web=WebUI(0);url='http://127.0.0.1:'+str(web.server.server_port);log=io.StringIO()
  try:
   with contextlib.redirect_stderr(log):
    urllib.request.urlopen(url+'/status').read()
    urllib.request.urlopen(url+'/events').read()
    with self.assertRaises(urllib.error.HTTPError):urllib.request.urlopen(url+'/status-not-found')
   self.assertNotIn(' 200 ',log.getvalue());self.assertIn('404',log.getvalue())
  finally:web.close()
 def test_transient_touch_and_hold_pads(self):
  r=Path(__file__).parent/'.local';loop=LiveLoop(r/'actions',r/'rpo_description/mjcf/rpo.xml',profile='touchlead',require_serial=False)
  web=WebUI(0);loop.web=web;url='http://127.0.0.1:'+str(web.server.server_port)
  try:
   web.pump(loop.detector,loop.play,loop.telemetry)
   z=[0.]*60;h=z.copy();h[24]=900
   for values,t in ((z,0),(h,.1),(z,.16)):loop.feed((','.join(map(str,values))+'\n').encode(),lambda:t)
   web.pump(loop.detector,loop.play,loop.telemetry)
   state=json.load(urllib.request.urlopen(url+'/status'))
   self.assertIsNone(state['active']);self.assertEqual(state['last_touch']['sensor'],9)
   self.assertEqual(state['last_sensor'],9);self.assertEqual(state['zones']['C'],1)
   seq=state['last_touch']['seq']
   for sensor in (17,18,19,20):
    req=urllib.request.Request(url+'/api/test_touch',json.dumps({'sensor':sensor}).encode(),{'Content-Type':'application/json'})
    self.assertEqual(urllib.request.urlopen(req).status,202)
    web.pump(loop.detector,loop.play,loop.telemetry)
    state=json.load(urllib.request.urlopen(url+'/status'))
    self.assertEqual(state['last_touch']['sensor'],sensor);self.assertGreater(state['last_touch']['seq'],seq);seq=state['last_touch']['seq']
    self.assertEqual(set(state['zones']),set('ABCDE'))
   self.assertIn('None',state['log'][0]);self.assertEqual(loop.started[-3:],[5,6,9])
   self.assertIn(b'retry: 180',urllib.request.urlopen(url+'/events').read())
   # UDP ingestion retains a released remote short tap and its touchlead mapping.
   SimulationRunner(loop).ingest({'telemetry':{'amps':[0]*20,'active':None,'profile':'touchlead','threshold':180,'double_window':.45,'last_touch':{'seq':7,'sensor':20,'amplitude':950,'at':7.}}})
   web.pump(loop.detector,loop.play,loop.telemetry)
   self.assertEqual(web.state['last_touch']['sensor'],20);self.assertGreater(web.state['last_touch']['seq'],seq)
   seq=web.state['last_touch']['seq']
   loop.detector.last_touch={'seq':7,'sensor':18,'amplitude':600,'at':.1}
   web.pump(loop.detector,loop.play,loop.telemetry)
   self.assertEqual(web.state['last_touch']['sensor'],18);self.assertGreater(web.state['last_touch']['seq'],seq)
  finally:web.close()
 def test_endpoints_real_loop(self):
  r=Path(__file__).parent/'.local';loop=LiveLoop(r/'actions',r/'rpo_description/mjcf/rpo.xml',require_serial=False);web=WebUI(0);loop.web=web;url='http://127.0.0.1:'+str(web.server.server_port)
  try:
   self.assertIn(b'<svg',urllib.request.urlopen(url).read())
   self.assertEqual(urllib.request.urlopen(url+'/three.min.js').status,200)
   self.assertEqual(urllib.request.urlopen(url+'/tex_roughness.png').status,200)
   self.assertEqual(urllib.request.urlopen(url+'/parts/meta.json').status,200)
   with self.assertRaises(urllib.error.HTTPError):urllib.request.urlopen(url+'/parts/../core.py')
   for path,data in [('/api/config',{'threshold':200,'double_window':.4}),('/api/test_touch',{'sensor':1})]:
    req=urllib.request.Request(url+path,json.dumps(data).encode(),{'Content-Type':'application/json'})
    self.assertEqual(urllib.request.urlopen(req).status,202)
   web.pump(loop.detector,loop.play,loop.telemetry)
   self.assertEqual(loop.detector.threshold,200);self.assertEqual(loop.started,[2])
   # Actual serial recognizer -> count in Zone B, preempt prior action.
   z=[0.]*60;h=z.copy();h[6]=600
   for values,t in [(z,0),(h,.1),(z,.2),(z,.61)]:loop.feed((','.join(map(str,values))+'\n').encode(),lambda:t)
   self.assertEqual(loop.preemptions,1)
   # Real UDP telemetry and trigger, same ID twice must count only once.
   dispatcher=Dispatcher(SimulationRunner(loop))
   with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as client:
    server.bind(('127.0.0.1',0));server.settimeout(2);client.settimeout(2)
    def request(msg):
     client.sendto(json.dumps(msg).encode(),server.getsockname());serve_one(server,dispatcher);return json.loads(client.recv(4096))
    msg={'cmd':'run','cmd_id':'touch','sensor':13,'action':4}
    request(msg);request(msg)
    response=request({'cmd':'status','telemetry':{'amps':[123]*20,'active':12,'threshold':200,'double_window':.4,'config_revision':1}})
    self.assertEqual(response['info']['preemptions'],2)
   web.pump(loop.detector,loop.play,loop.telemetry)
   state=json.load(urllib.request.urlopen(url+'/status'))
   self.assertEqual(state['count'],3);self.assertEqual(state['zones'],dict(A=1,B=1,C=1,D=0,E=0))
   self.assertEqual(state['amps'],[123]*20);self.assertEqual(state['active'],13);self.assertEqual(state['action'],4)
   for i in range(2000):loop.tick(i*.02)
   web.pump(loop.detector,loop.play,loop.telemetry)
   payload=urllib.request.urlopen(url+'/events').read().decode().split('data: ',1)[1]
   final=json.loads(payload);self.assertEqual(final['phase'],'idle');self.assertIsNone(final['action']);self.assertEqual(final['completed'],1)
  finally:web.close()
