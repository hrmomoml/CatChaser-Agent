import unittest
from catplay_bridge.core import Detector
class ProfileTests(unittest.TestCase):
 def test_touchlead(self):
  for sensor,action in {1:2,3:3,9:4,12:7,6:8,17:5,18:6,19:9,20:None}.items():
   d=Detector(profile='touchlead');z=[0.]*60;h=z.copy();h[(sensor-1)*3]=600
   d.update(z,0);e=d.update(h,.1)
   if sensor<17:self.assertEqual(e['action'],action)
   else:self.assertIsNone(e)
   e=d.update(h,2.1)
   if 17<=sensor<=19:self.assertEqual(e['action'],action)
   else:self.assertIsNone(e)
   self.assertIsNone(d.update(h,4));self.assertIsNone(d.update(z,4.1))
 def test_early_release(self):
  d=Detector(profile='touchlead');z=[0.]*60;h=z.copy();h[48]=600
  d.update(z,0);d.update(h,.1);self.assertIsNone(d.update(z,1));self.assertIsNone(d.update(z,3))
 def test_profile_rejected(self):
  with self.assertRaises(ValueError):Detector(profile='typo')
