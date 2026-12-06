import json,socket,unittest,urllib.error,urllib.request
from pathlib import Path
from catplay_bridge.live_mujoco import LiveLoop,SimulationRunner
from catplay_bridge.udp_server import Dispatcher,serve_one
from catplay_bridge.web_ui import WebUI
class WebTests(unittest.TestCase):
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
