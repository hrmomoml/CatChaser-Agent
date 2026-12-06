import json,socket,unittest
from pathlib import Path
import numpy as np
from catplay_bridge.live_mujoco import LiveLoop,SimulationRunner
from catplay_bridge.udp_server import Dispatcher,serve_one
class PreemptTests(unittest.TestCase):
 def test_real_udp_smooth_preemption(self):
  root=Path(__file__).parent/'.local';loop=LiveLoop(root/'actions',root/'rpo_description/mjcf/rpo.xml',require_serial=False)
  dispatcher=Dispatcher(SimulationRunner(loop))
  with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as client:
   server.bind(('127.0.0.1',0));server.settimeout(2);client.settimeout(2)
   def request(message):
    client.sendto(json.dumps(message).encode(),server.getsockname());serve_one(server,dispatcher);return json.loads(client.recv(4096))
   self.assertEqual(request({'cmd':'run','cmd_id':'first','action':7})['status'],'started')
   for i in range(300):loop.tick(i*.02)
   before=loop.commanded.copy();self.assertGreater(np.max(np.abs(before-loop.default[13:])),.01)
   second={'cmd':'run','cmd_id':'second','action':3}
   self.assertEqual(request(second)['status'],'preempted')
   self.assertTrue(np.array_equal(loop.trajectory[0],before))
   self.assertLessEqual(np.max(np.abs(np.diff(loop.trajectory,axis=0))),.01000001)
   request(second);self.assertEqual(loop.preemptions,1)
   for i in range(300,3000):loop.tick(i*.02)
   self.assertIsNone(loop.trajectory)
   self.assertLess(np.max(np.abs(loop.d.qpos[loop.qi]-loop.default)),.05)
   self.assertEqual(loop.started,[7,3])
   self.assertEqual(loop.completed,1)
