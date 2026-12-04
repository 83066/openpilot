import hashlib
import inspect

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2 import blendful
from openpilot.sunnypilot.modeld_v2.blendful_sp import BlendfulSP
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import RELEASE, drive, frame

# sha256 of upstream blendful.py at sync base 26b8501e7. BlendfulSP.update() / _target() replace upstream's, so a sync that
# changes the upstream file must port those changes into blendful_sp.py, then update this hash.
UPSTREAM_SHA256 = "652c52e164933a0fe585ef121e642f60e3e0a616554dcc9366b2231efefe5920"


def test_upstream_blendful_unchanged():
  assert hashlib.sha256(inspect.getsource(blendful).encode()).hexdigest() == UPSTREAM_SHA256, \
    "upstream blendful.py changed: reconcile BlendfulSP in blendful_sp.py, then update UPSTREAM_SHA256"


class TestBlendfulSP(OpenpilotTestCase):
  def setup_method(self):
    self.bf = BlendfulSP()

  def test_straight_road_obstacle_dodge_not_canceled_by_model_curvature(self):
    # Regression for 14:34:56: on a straight road, model avoids an obstacle with k=-0.00206 at v=14 m/s.
    # Blendful must not discount swerve by model_curvature or reset since_turning during the dodge.
    drive(self.bf, 4.0, v=14.0, k=0.0, center=0.0, plan=0.0)
    v, k_dodge = 14.0, -0.00206
    lookahead = 1.5 * v
    dodge_y = 0.5 * k_dodge * lookahead ** 2  # ~ -0.454 m
    out = []
    for _ in range(int(1.0 / DT_MDL)):
      f = frame(center=0.0, plan=dodge_y, k=0.0)
      out.append(self.bf.update(f, v, True, k_dodge))
    assert self.bf.going_around
    assert self.bf.trust == 0.0
    assert abs(out[-1]) < 1e-4

  def test_ch_obstacle_avoid_yields_centering_smoothly(self):
    drive(self.bf, 5.0, v=15.0, center=0.5)
    start = self.bf.curvature
    assert start > 0.0
    out = [self.bf.update(frame(center=0.5), 15.0, True, 0.0, obstacle_avoid=True) for _ in range(int(1.0 / DT_MDL))]
    assert self.bf.going_around and self.bf.trust == 0.0
    assert abs(out[-1]) < 1e-6
    rates = np.diff(np.array([start, *out]) * 15.0 ** 2) / DT_MDL
    assert np.all(rates >= -RELEASE - 1e-6)
