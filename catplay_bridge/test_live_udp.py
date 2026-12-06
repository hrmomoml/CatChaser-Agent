import json,socket,unittest
from pathlib import Path
import numpy as np
from catplay_bridge.live_mujoco import LiveLoop,SimulationRunner
from catplay_bridge.udp_server import Dispatcher,serve_one
class LiveUDPTests(unittest.TestCase):
 def test_udp_physics_stop_and_dedupe(self):
  root=Path(__file__).parent/'.local';loop=LiveLoop(root/'actions',root/'rpo_description/mjcf/rpo.xml',require_serial=False,preempt=False)
  runner=SimulationRunner(loop);dispatcher=Dispatcher(runner)
  with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as client:
   server.bind(('127.0.0.1',0));server.settimeout(2);client.settimeout(2)
   def request(msg):
    client.sendto(json.dumps(msg).encode(),server.getsockname());serve_one(server,dispatcher);return json.loads(client.recv(4096))
   self.assertEqual(request({'cmd':'ping','cmd_id':'p'})['status'],'pong')
   msg={'cmd':'run','cmd_id':'a','action':2};reply=request(msg)
   self.assertEqual(reply['status'],'started');self.assertEqual(request(msg),reply);self.assertEqual(loop.started,[2])
   self.assertEqual(request({'cmd':'run','cmd_id':'b','action':3})['status'],'busy')
   for i in range(300):loop.tick(i*.02)
   self.assertGreater(np.max(np.abs(loop.d.qpos[loop.qi]-loop.default)),.01)
   stop=request({'cmd':'stop','cmd_id':'s'});self.assertEqual(stop['status'],'stopping')
   self.assertEqual(request({'cmd':'stop','cmd_id':'s'}),stop)
   for i in range(300,1300):loop.tick(i*.02)
   self.assertFalse(request({'cmd':'status','cmd_id':'q'})['info']['running'])
   self.assertLess(np.max(np.abs(loop.d.qpos[loop.qi]-loop.default)),.05)
   self.assertEqual(request({'cmd':'stop','cmd_id':'s2'})['status'],'idle')
   client.sendto(b'{bad',server.getsockname())
   with self.assertRaises(ValueError):serve_one(server,dispatcher)
   self.assertEqual(json.loads(client.recv(4096))['status'],'error')
