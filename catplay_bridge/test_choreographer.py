import unittest
from catplay_bridge.choreographer import Choreographer
class ChoreographerTests(unittest.TestCase):
 def create(self,mode,**kw):
  self.commands=[]
  return Choreographer(mode,lambda speed:self.commands.append(('velocity',speed)),lambda action:self.commands.append(('arm',action)) or 'started',lambda:self.commands.append(('release',0)) or 'stopped',**kw)
 def test_joy_guard_and_rb(self):
  c=self.create('hybrid');self.assertEqual(c.run(2,0),'joy_rejected')
  c.joy([.6,0,0,0,0],[0]*6,0);self.assertEqual(c.run(2,.1),'joy_rejected')
  c.joy([0]*5,[0]*6,.2);self.assertEqual(c.run(2,.3),'started')
  c.joy([0]*5,[0,0,0,0,0,1],.4)
  self.assertEqual(self.commands[-2:],[('velocity',0.),('release',0)])
  self.assertEqual(c.run(3,.45),'joy_rejected');self.assertEqual(c.phase,'idle')
 def test_stale_joy(self):
  c=self.create('hybrid');c.joy([0]*5,[0]*6,0);c.run(2,.1);c.tick(.6,True)
  self.assertEqual(c.phase,'idle');self.assertEqual(self.commands[-2][1],0)
 def test_auto_sequence(self):
  for speed in (.08,-.08):
   c=self.create('auto',speed=speed);self.assertEqual(c.run(7,0),'walking')
   c.tick(1,False);self.assertNotIn(('arm',7),self.commands)
   c.tick(2,False);self.assertEqual(c.phase,'settle');self.assertEqual(self.commands[-1],('velocity',0.))
   c.tick(2.9,False);self.assertNotIn(('arm',7),self.commands)
   c.tick(3,False);self.assertEqual(self.commands[-2:],[('velocity',0.),('arm',7)])
   c.stop();self.assertEqual(self.commands[-2:],[('velocity',0.),('release',0)])
 def test_failure_still_releases(self):
  c=self.create('auto')
  def fail(speed):raise OSError('publisher unavailable')
  c.publish=fail
  with self.assertRaises(OSError):c.stop()
  self.assertEqual(self.commands[-1],('release',0))
 def test_bounds_and_invalid_joy(self):
  with self.assertRaises(ValueError):self.create('auto',speed=1)
  c=self.create('hybrid')
  with self.assertRaises(ValueError):c.joy([0],[0],0)
