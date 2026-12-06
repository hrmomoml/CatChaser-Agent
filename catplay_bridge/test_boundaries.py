import io,unittest
from catplay_bridge.core import Detector
from catplay_bridge.network import receive,validate
class BoundaryTests(unittest.TestCase):
    def test_wire_errors(self):
        for raw in [b'{}',b'x'*4097,b'[]\n']:
            with self.assertRaises(ValueError):receive(io.BytesIO(raw))
        with self.assertRaises(EOFError):receive(io.BytesIO(b''))
        with self.assertRaises(ValueError):validate({'seq':1,'action':2},1)
    def test_double_region_and_window(self):
        for gap,expected in [(.2,'double'),(.44,'double'),(.45,'double'),(.46,'single')]:
            d=Detector();z=[0.]*60;h=z.copy();h[0]=600;j=z.copy();j[3]=600
            d.update(z,0);d.update(h,.1);self.assertIsNone(d.update(z,.2))
            events=[]
            for values,t in [(j,.2+gap-.09),(z,.2+gap),(z,2)]:
                e=d.update(values,t)
                if e:events.append(e)
            if expected=='double':
                self.assertEqual(len(events),1);self.assertEqual(events[0]['gesture'],'double');self.assertIn(events[0]['action'],(5,6,9))
            else:self.assertEqual([e['action'] for e in events],[2,2])
    def test_different_region(self):
        d=Detector();z=[0.]*60;h=z.copy();h[0]=600;j=z.copy();j[6]=600
        d.update(z,0);d.update(h,.1);d.update(z,.2);d.update(j,.4)
        self.assertEqual(d.update(z,.5)['action'],2)
        self.assertEqual(d.update(z,1.21)['action'],3)
