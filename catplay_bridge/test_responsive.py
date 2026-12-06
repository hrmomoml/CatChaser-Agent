import json,socket,threading,time,unittest
from catplay_bridge.core import Detector
from catplay_bridge import udp_client
class ResponsiveTests(unittest.TestCase):
 def test_status_deadline_with_stale_ack(self):
  with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server:
   server.bind(('127.0.0.1',0));server.settimeout(2)
   def respond():
    raw,peer=server.recvfrom(4096);ping=json.loads(raw)
    server.sendto(json.dumps({'cmd_id':ping['cmd_id'],'status':'pong'}).encode(),peer)
    server.recvfrom(4096);time.sleep(.16)
    server.sendto(json.dumps({'cmd_id':ping['cmd_id'],'status':'pong'}).encode(),peer)
   thread=threading.Thread(target=respond);thread.start()
   link=udp_client.Link(*server.getsockname())
   try:
    start=time.monotonic()
    with self.assertRaises(TimeoutError):link.request('status')
    self.assertLess(time.monotonic()-start,.36)
   finally:thread.join();link.close()
 def test_light_tap_and_stuck(self):
  d=Detector();z=[0.]*60;h=z.copy();h[0]=220
  self.assertEqual(d.threshold,180);self.assertEqual(d.double_window,.45)
  d.update(z,0);d.update(h,.1);d.update(z,.2)
  self.assertEqual(d.update(z,.66)['action'],2)
  d.update(h,.8);self.assertIsNone(d.update(h,2.81));self.assertIsNone(d.active)
  self.assertTrue(any(n['type']=='rebaseline' for n in d.notices))
  for t in (3,3.2,3.4):self.assertIsNone(d.update(h,t))
  again=h.copy();again[0]+=240;d.update(again,3.6);d.update(h,3.7)
  self.assertEqual(d.update(h,4.16)['action'],2)
 def test_touchlead_stale_and_handover(self):
  z=[0.]*60;h=z.copy();h[36]=1000
  d=Detector(profile='touchlead');d.update(z,0);d.update(h,.1)
  d.update(h,3.61);self.assertIsNone(d.active)
  self.assertEqual(d.notices[0]['type'],'rebaseline')
  new=h.copy();new[24]=1500
  self.assertIsNone(d.update(new,3.8));self.assertIsNone(d.active)
  self.assertEqual(d.update(new,4.)['sensor'],9)
  self.assertEqual(d.last_touch['sensor'],9);self.assertEqual(d.touch_seq,2)
  # A fired channel must yield after .35s, rebaselining only its three axes.
  d=Detector(profile='touchlead');d.update(z,0);d.update(h,.1)
  self.assertIsNone(d.update(new,.4))
  self.assertEqual(d.update(new,.46)['sensor'],9)
  self.assertEqual(d.baseline[36:39],h[36:39]);self.assertEqual(d.baseline[24:27],[0.]*3)
  self.assertEqual(d.last_touch['seq'],2)
 def test_touchlead_hold_and_twenty_handover(self):
  z=[0.]*60
  for sensor in (17,18,19,20):
   d=Detector(profile='touchlead');h=z.copy();h[(sensor-1)*3]=600
   d.update(z,0);d.update(h,.1);cross=h.copy();cross[0]=900
   if sensor<20:
    self.assertIsNone(d.update(cross,.5));self.assertEqual(d.active,sensor-1)
    self.assertEqual(d.update(h,2.1)['action'],{17:5,18:6,19:9}[sensor])
    self.assertEqual(d.update(cross,2.2)['sensor'],1)
   else:self.assertEqual(d.update(cross,.5)['sensor'],1)
 def test_real_udp_status_timeout_does_not_update_robot(self):
  with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server:
   server.bind(('127.0.0.1',0));server.settimeout(2)
   def reply_ping():
    raw,peer=server.recvfrom(4096);msg=json.loads(raw)
    server.sendto(json.dumps({'cmd_id':msg['cmd_id'],'status':'pong'}).encode(),peer)
   thread=threading.Thread(target=reply_ping);thread.start()
   link=udp_client.Link(*server.getsockname());thread.join()
   try:
    d=Detector();robot={'phase':'idle','action':None,'completed':3}
    start=time.monotonic()
    revision=udp_client.poll_status(link,d,robot,0)
    self.assertLess(time.monotonic()-start,.8);self.assertEqual(link.sock.gettimeout(),.25)
    self.assertEqual(robot,{'phase':'idle','action':None,'completed':3});self.assertEqual(revision,0)
    # A second loss still cannot reuse a prior local reply.
    self.assertEqual(udp_client.poll_status(link,d,robot,revision),0)
    self.assertEqual(robot['phase'],'idle')
   finally:link.close()
