import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.drive_helpers import get_lag_adjusted_curvature
from openpilot.selfdrive.controls.lib.lane_path import align_lane_center
from openpilot.selfdrive.modeld.constants import ModelConstants


class TestLanePreview(unittest.TestCase):
  def test_nonlinear_preview_tracks_mpc_on_both_sides(self):
    # 05:33, 8.92 m/s. A large initial curvature decays well before
    # actuator response. A linear ramp extrapolation undershoots.
    times = np.asarray(ModelConstants.T_IDXS[:17])
    distances = np.interp(times, [0., times[8], times[9], times[-1]], [0., 5.376, 6.766, 20.])
    psis = np.interp(times, [0., times[8], times[9], times[-1]], [0., .006889, .008337, .02])
    curvatures = np.interp(times, [0., times[8], times[9], times[-1]], [.001760, .001055, .001043, .0005])
    for side in (-1., 1.):
      args = (None, 8.92, side*psis, side*curvatures, .68025, distances)
      self.assertAlmostEqual(get_lag_adjusted_curvature(*args), side*.000765, delta=.000002)
      self.assertAlmostEqual(get_lag_adjusted_curvature(*args, use_mpc_preview=True), side*.001051, delta=.000001)

  def test_preview_blend_is_bounded_and_retains_jerk_limit(self):
    times = np.asarray(ModelConstants.T_IDXS[:17])
    for speed in (5., 10., 16., 25.):
      distances = speed*times
      for k in (.0008, .004):
        args = (None, speed, .0005*distances, np.full(17, k), .6, distances)
        old = get_lag_adjusted_curvature(*args)
        new = get_lag_adjusted_curvature(*args, use_mpc_preview=True)
        self.assertLessEqual(abs(new-old)*speed**2, .040001)
        self.assertLessEqual(abs(new-k)*speed**2, .250001)
        if speed in (5., 25.) or k == .004:
          self.assertEqual(old, new)


class TestLaneAlignment(unittest.TestCase):
  def test_stopping_behind_lead(self):
    # At 180.38 s the predicted path ended at 19.375 m. Lane samples
    # beyond that point all shared the same 10 s timestamp.
    lane_t = np.array([0., 5.679, 9.559, 10., 10., 10.])
    lane_x = np.array([0., 15.188, 18.75, 22.688, 27., 192.])
    center = np.array([-.069, -.2315, -.338, -.498, -.721, -22.793])
    path_t = np.array([0., 5., 9.385, 10.])
    path_x = np.array([0., 14.8, 18.504, 19.375])
    for sign in (-1., 1.):
      result = align_lane_center(path_t, path_x, lane_t, lane_x, sign * center)
      np.testing.assert_allclose(result[:-1], np.interp(path_t[:-1], lane_t, sign * center))
      self.assertAlmostEqual(result[-1], sign * -.3634, places=4)

  def test_early_stop_and_invalid_distance_grid(self):
    t = np.array([0., 2., 5., 10.])
    x = np.array([0., 3., 4., 4.])
    lane_t = np.array([0., 2., 10., 10.])
    center = np.array([0., .3, .6, 12.])
    result = align_lane_center(t, x, lane_t, np.array([0., 3., 6., 192.]), center)
    np.testing.assert_allclose(result, [0., .3, .4, .4])
    for invalid in (np.nan, 3.):
      result = align_lane_center(t, x, lane_t, np.array([0., 3., invalid, 192.]), center)
      np.testing.assert_allclose(result, [0., .3, .3, .3])

  def test_unique_times_keep_existing_interpolation(self):
    t = np.array([0., 3., 8., 10.])
    lane_t = np.array([0., 4., 10.])
    center = np.array([.1, .5, 5.])
    result = align_lane_center(t, t, lane_t, np.array([0., 25., 60.]), center)
    np.testing.assert_array_equal(result, np.interp(t, lane_t, center))
