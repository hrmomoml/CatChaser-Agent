import unittest
from catplay_bridge.core import Detector, parse_frame, action_for

class CoreTests(unittest.TestCase):
    def test_parser(self):
        self.assertEqual(len(parse_frame(b','.join([b'0']*60)+b'\n')),60)
        for s in [b'1,2\n', b','.join([b'nan']*60)+b'\n', b'\xff\n']:
            with self.assertRaises(ValueError): parse_frame(s)
    def test_mapping(self):
        groups={2:[1,2,5,9],3:[3,4,8,12],4:[13,14,17,18],7:[15,16,19,20],8:[6,7,10,11]}
        for action,ids in groups.items():
            for sensor in ids:self.assertEqual(action_for(sensor,1),action)
        for duration in [3,4,5,6]:self.assertEqual(action_for(1,duration),2)
        with self.assertRaises(ValueError):action_for(0,1)
    def test_release_only(self):
        d=Detector(); base=[0.]*60; high=base.copy(); high[0]=600
        self.assertIsNone(d.update(base,0))
        self.assertIsNone(d.update(high,.1))
        for t in [.2,.3,.4]:self.assertIsNone(d.update(high,t))
        self.assertIsNone(d.update(base,.5));event=d.update(base,.96)
        self.assertEqual(event['sensor'],1); self.assertEqual(event['action'],2)
        self.assertIsNone(d.update(base,1.))
    def test_all_sensor_detection(self):
        for sensor in range(1,21):
            d=Detector(); b=[0.]*60; h=b.copy(); h[(sensor-1)*3]=600
            d.update(b,0);d.update(h,.1)
            self.assertIsNone(d.update(b,.6));event=d.update(b,1.31)
            self.assertEqual(event['sensor'],sensor)
            self.assertEqual(event['action'],action_for(sensor,.5))
    def test_too_long_and_clock(self):
        d=Detector();b=[0.]*60;h=b.copy();h[0]=600
        d.update(b,0);d.update(h,.1);d.update(h,6)
        self.assertIsNone(d.update(b,6.1))
        with self.assertRaises(ValueError):d.update(b,5)

if __name__=='__main__':unittest.main()
