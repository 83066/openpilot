"""Outputs as a real model gives them: flat slices, put through the parser modeld_v2 uses."""
import numpy as np

from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser

# slice widths of the driving model shipped in selfdrive/modeld/models (metadata output_slices)
REAL_WIDTHS = {'lane_lines': 528, 'lane_lines_prob': 8, 'road_edges': 264, 'meta': 55, 'desire_pred': 32, 'pose': 12,
               'wide_from_device_euler': 6, 'road_transform': 12, 'plan': 990, 'lead': 144, 'lead_prob': 3, 'desire_state': 8,
               'action': 4, 'hidden_state': 512}
# what other generations have instead or as well
WITHOUT_ACTION = {k: v for k, v in REAL_WIDTHS.items() if k != 'action'}
LAYOUTS = {
  'action': REAL_WIDTHS,
  'plan only': WITHOUT_ACTION,
  'hypotheses': {**WITHOUT_ACTION, 'plan': 5 * (990 + 1), 'lead': 2 * (48 + 3)},
  'curvature': {**WITHOUT_ACTION, 'desired_curvature': 2, 'sim_pose': 12},
  'planplus': {**WITHOUT_ACTION, 'planplus': 990},
}


def model_outputs(layout: str = 'action', seed: int | None = None) -> dict[str, np.ndarray]:
  rng = np.random.default_rng(seed)
  raw = {k: (np.zeros((1, w)) if seed is None else rng.normal(size=(1, w))).astype(np.float32) for k, w in LAYOUTS[layout].items()}
  return Parser().parse_outputs(raw)
