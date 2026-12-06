import json,socket,subprocess,sys,tempfile,threading,unittest
from pathlib import Path
from catplay_bridge.udp_server import Dispatcher,Runner,serve_one
class UDPTests(unittest.TestCase):
 def test_real_udp_and_process(self):
  # Real local UDP and real child interpreter. This tests process orchestration,
  # not ROS: fixtures exit immediately and do not impersonate robot motion.
  with tempfile.TemporaryDirectory() as folder:
   root=Path(folder)
   for n in range(2,10):(root/f'{n}.py').write_text('import time\ntime.sleep(.2)\n')
   runner=Runner(root,'mock');d=Dispatcher(runner)
   with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as client:
    server.bind(('127.0.0.1',0));server.settimeout(2);client.settimeout(2)
    def request(msg):
     thread=threading.Thread(target=serve_one,args=(server,d));thread.start()
     client.sendto(json.dumps(msg).encode(),server.getsockname());reply=json.loads(client.recv(4096));thread.join();return reply
    self.assertEqual(request({'cmd':'ping','cmd_id':'p'})['status'],'pong')
    msg={'cmd':'run','action':'2.py','cmd_id':'a'}
    reply=request(msg);self.assertEqual(reply['status'],'started');pid=runner.process.pid
    self.assertEqual(request(msg),reply);self.assertEqual(pid,runner.process.pid)
    self.assertEqual(request({'cmd':'run','action':3,'cmd_id':'b'})['status'],'busy')
    runner.process.wait(timeout=3);self.assertFalse(runner.status()['running'])
    self.assertEqual(request({'cmd':'stop','cmd_id':'s'})['status'],'idle')
   with self.assertRaises(ValueError):d.dispatch({'cmd':'run','cmd_id':'a','action':3})
   with self.assertRaises(ValueError):d.dispatch({'cmd':'run','cmd_id':'x','action':'../2.py'})
 def test_real_child_failure(self):
  with tempfile.TemporaryDirectory() as folder:
   root=Path(folder)
   for n in range(2,10):(root/f'{n}.py').write_text('raise SystemExit(7)\n')
   r=Runner(root,'mock');r.run(2);r.process.wait(timeout=3)
   with self.assertRaisesRegex(RuntimeError,'7'):r.status()
