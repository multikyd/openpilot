import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

spec=importlib.util.spec_from_file_location('cushion_helper',Path(__file__).parents[1]/'lib/final_stop_cushion.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def lead(**kw):
  v=dict(present=True,radar=True,radarTrackId=40,modelProb=.99,dPath=0.,dRel=2.4,vRel=-.25,vLead=0.,aLeadK=0.)
  v.update(kw)
  return NS(**v)


class TestFinalStopCushion(unittest.TestCase):
  def setUp(self):
    self.h=m.FinalStopCushion();self.t=10.;self.lead=lead()
    self.x=dict(lead=self.lead,other=lead(present=False),speed=.25,standstill=False,
                command=-.7,previous=-.7,enabled=True,stopping=False,dt=.01)

  def tick(self,count=1,**kw):
    self.x.update(kw)
    for _ in range(count):
      self.t+=.05
      value=self.h.update(stamp=self.t,now=self.t,**self.x)
    return value

  def arm(self):self.tick(15)

  def test_slow_handoff_limits_rebuild_then_restores_normal_cushion(self):
    self.tick(25)
    # Recorded 00:50 handoff: brake was already sufficient at 0.26 m/s.
    self.lead.dRel = 2.65
    previous = -.278
    for speed, expected in ((.26, -.30), (.14, -.35), (.10, -.40)):
      self.lead.vRel = -speed
      for _ in range(9):
        result = self.tick(stopping=True, speed=speed, planned=-.5, acceleration=-.25,
                           command=previous-.008, previous=previous)
        self.assertLessEqual(result, previous)
        self.assertGreaterEqual(result, previous-.008)
        previous = result
      self.assertAlmostEqual(previous, expected)
    self.assertEqual(self.tick(standstill=True, speed=0., previous=-.4, command=-.408), -.408)

  def test_handoff_requires_fresh_stable_stopping_room_and_measured_braking(self):
    for change in (dict(standstill=True), dict(acceleration=-.05), dict(planned=-.6),
                   dict(planned=float('nan')), dict(command=-.37), dict(enabled=False),
                   dict(lead=lead(dRel=2.05)), dict(lead=lead(vRel=-.51)), dict(lead=lead(modelProb=.94)),
                   dict(other=lead(radarTrackId=100))):
      with self.subTest(change=change):
        self.setUp()
        self.tick(25)
        args = dict(stopping=True, previous=-.30, command=-.308, acceleration=-.3, planned=-.4)
        args.update(change)
        self.assertEqual(self.tick(**args), args['command'])

  def test_handoff_window_cannot_be_renewed(self):
    self.tick(25)
    self.assertEqual(self.tick(stopping=True, previous=-.30, command=-.308, acceleration=-.3, planned=-.4), -.30)
    self.assertEqual(self.tick(20), -.308)

  def test_loaded_handoff_eases_only_to_native_hold(self):
    self.arm()
    self.lead.dRel = 2.1
    previous = -2.088
    for _ in range(12):
      result = self.tick(stopping=True, speed=.2, previous=previous, command=previous,
                         acceleration=-1.6, planned=-1.86, hold_accel=-2.)
      self.assertLessEqual(result, min(-2., previous+.012001))
      previous = result
    self.assertAlmostEqual(result, -2.)

  def test_loaded_handoff_rejects_short_gap_and_stronger_plan(self):
    for change in (dict(standstill=True), dict(acceleration=-.5), dict(planned=-2.2),
                   dict(lead=lead(dRel=1.96)), dict(command=-2.2), dict(hold_accel=None)):
      self.setUp()
      self.arm()
      args = dict(stopping=True, speed=.2, previous=-2.088, command=-2.088,
                  acceleration=-1.6, planned=-1.86, hold_accel=-2.)
      args.update(change)
      self.assertEqual(self.tick(**args), args['command'])

  def test_only_final_moving_stopping_phase_gets_small_negative_release(self):
    self.arm()
    self.assertEqual(self.tick(),-.7)
    previous=-.7
    for _ in range(80):
      value=self.tick(stopping=True,previous=previous)
      self.assertLessEqual(value-previous,.0060001)
      self.assertLessEqual(value,-.4)
      previous=value
    self.assertAlmostEqual(value,-.4)

  def test_standstill_restores_native_hold_and_cannot_reapply_on_jitter(self):
    self.arm();self.assertGreater(self.tick(stopping=True),-.7)
    self.assertEqual(self.tick(speed=0.,standstill=True,command=-.8,previous=-.6),-.8)
    self.assertEqual(self.tick(speed=.1,standstill=False),-.8)

  def test_early_standstill_flag_does_not_end_cushion_while_wheels_still_move(self):
    self.arm()
    self.assertGreater(self.tick(stopping=True),-.7)
    value=self.tick(speed=.09,standstill=True,previous=-.5,command=-.508)
    self.assertGreater(value,-.508)
    self.assertFalse(self.h.finished)
    self.assertEqual(self.tick(speed=.01,standstill=True,command=-.6),-.6)
    self.assertTrue(self.h.finished)

  def test_close_gap_or_fast_closing_and_strong_request_keep_braking(self):
    for change in ('gap','closing','strong','speed'):
      self.setUp();self.arm()
      if change=='gap':self.lead.dRel=1.91
      elif change=='closing':self.lead.vRel=-.7
      elif change=='strong':self.x.update(command=-2.,previous=-2.)
      else:self.x['speed']=.5
      self.assertEqual(self.tick(stopping=True),self.x['command'])

  def test_stale_missing_changed_target_and_other_car_do_not_release(self):
    for change in ('stale','missing','identity','other','disabled'):
      self.setUp();self.arm()
      if change=='stale':
        self.assertEqual(self.h.update(stamp=self.t,now=self.t+.3,**dict(self.x,stopping=True)),-.7)
        continue
      if change=='missing':self.lead.present=False
      elif change=='identity':self.lead.radarTrackId=99
      elif change=='other':self.x['other']=lead(radarTrackId=99)
      else:self.x['enabled']=False
      self.assertEqual(self.tick(stopping=True),-.7)

  def test_duplicate_samples_cannot_build_confirmation(self):
    for _ in range(1000):
      value=self.h.update(stamp=10.,now=10.,**dict(self.x,stopping=True))
    self.assertEqual(value,-.7)

  def test_final_taper_does_not_change_lead_distance_or_stop_target(self):
    self.arm();distance=self.lead.dRel
    self.assertGreater(self.tick(stopping=True),-.7)
    self.assertEqual(self.lead.dRel,distance)


  def test_cf_bus_confidence_dip_finishes_stop_then_restores_hold(self):
    self.lead.dRel = 2.68
    self.arm()
    self.lead.modelProb = .88
    self.lead.vRel = -.25
    # The stop would not fit if the car were coasting during the delay.
    self.assertEqual(self.tick(stopping=True, speed=.20, acceleration=0.), -.7)
    self.assertAlmostEqual(self.tick(acceleration=-.7), -.694)
    self.assertEqual(self.tick(speed=.01, standstill=True, command=-.8), -.8)
    self.assertEqual(self.tick(speed=.1, standstill=False), -.8)

  def test_verified_pid_taper_requires_braking_and_projected_room(self):
    self.lead.dRel = 2.8
    self.lead.vRel = -.5
    self.tick(15, speed=.45, command=-1.2, previous=-1.2)
    self.lead.modelProb = .89
    result = self.tick(command=-1.1, previous=-1.1, acceleration=-1.25)
    self.assertAlmostEqual(result, -1.085)
    self.assertEqual(self.tick(command=-1.2), -1.2)
    self.assertEqual(self.tick(acceleration=-.3), -1.2)
    self.lead.dRel = 2.64
    self.assertEqual(self.tick(acceleration=-1.25), -1.2)

  def test_weak_track_cannot_arm_or_extend_itself(self):
    self.lead.dRel = 2.9
    self.lead.modelProb = .88
    self.assertEqual(self.tick(20, stopping=True), -.7)
    self.lead.modelProb = .99
    self.tick(15, stopping=False)
    self.lead.modelProb = .88
    self.assertGreater(self.tick(stopping=True), -.7)
    self.assertEqual(self.tick(16), -.7)
    self.assertEqual(self.h.confirm, 0.)

  def test_fading_track_requires_continuity_and_room(self):
    for change in ('id','range','side','motion','radar','confidence','other','late','driver','room','strong'):
      with self.subTest(change=change):
        self.setUp()
        self.lead.dRel = 2.9
        self.arm()
        self.lead.modelProb = .86
        if change == 'id': self.lead.radarTrackId += 1
        if change == 'range': self.lead.dRel += .28
        if change == 'side': self.lead.dPath = .6
        if change == 'motion': self.lead.vLead = .24
        if change == 'radar': self.lead.radar = False
        if change == 'confidence': self.lead.modelProb = .79
        if change == 'other': self.x['other'] = lead(dRel=2.25)
        if change == 'driver': self.x['enabled'] = False
        if change == 'strong': self.x['command'] = -1.4
        if change == 'room':
          self.lead.dRel = 2.55
          self.lead.modelProb = .99
          self.arm()
          self.lead.modelProb = .86
        if change == 'late':
          self.assertEqual(self.h.update(stamp=self.t,now=self.t+.12,stopping=True,**{
            k:v for k,v in self.x.items() if k != 'stopping'}), -.7)
        else:
          self.assertEqual(self.tick(stopping=True, acceleration=-.7), self.x['command'])

  def test_confidence_recovery_does_not_shorten_reserve(self):
    self.lead.dRel = 2.55
    self.arm()
    self.lead.modelProb = .88
    self.assertEqual(self.tick(stopping=True), -.7)
    self.lead.modelProb = .98
    self.assertEqual(self.tick(), -.7)

if __name__=='__main__':unittest.main()
