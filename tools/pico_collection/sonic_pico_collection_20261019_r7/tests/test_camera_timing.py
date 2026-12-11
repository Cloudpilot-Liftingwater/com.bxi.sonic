import copy,unittest
from camera_timing import load_profile,assess_snapshot
class TimingTests(unittest.TestCase):
 def setUp(self):
  self.p=load_profile();self.s={k:(None,100-age/1000,10-.001) for k,age in [('ego_view',53),('left_wrist',60),('right_wrist',60),('state',.2),('imu',.3)]}
 def check(self):return assess_snapshot(self.s,100,10,self.p)
 def test_fresh(self):self.assertTrue(self.check()['ok'])
 def test_old_frame_just_received(self):
  self.s['right_wrist']=(None,99.86,10);self.assertIn('old_camera_source:right_wrist',self.check()['reasons'])
 def test_future(self):
  self.s['ego_view']=(None,100.02,10);self.assertIn('camera_from_future:ego_view',self.check()['reasons'])
 def test_cross_camera(self):
  self.s['ego_view']=(None,99.995,10);self.s['right_wrist']=(None,99.91,10);self.assertIn('cross_camera_skew',self.check()['reasons'])
 def test_state(self):
  self.s['state']=(None,99.98,10);self.assertIn('state_anchor_skew:state',self.check()['reasons'])
 def test_invalid(self):
  self.s['right_wrist']=(None,float('nan'),10);self.assertFalse(self.check()['ok'])
 def test_no_timestamp_mutation(self):
  old=copy.deepcopy(self.s);self.check();self.assertEqual(old,self.s)
if __name__=='__main__':unittest.main()
