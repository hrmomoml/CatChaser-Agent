import unittest
from catplay_bridge.core import Detector
class ResponsiveTests(unittest.TestCase):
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
