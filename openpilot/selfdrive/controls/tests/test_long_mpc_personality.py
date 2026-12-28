import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_jerk_factor, get_T_FOLLOW


@pytest.mark.parametrize(
  ("personality", "t_follow", "jerk_factor"),
  (
    (log.LongitudinalPersonality.relaxed, 1.90, 1.25),
    (log.LongitudinalPersonality.standard, 1.55, 0.90),
    (log.LongitudinalPersonality.aggressive, 1.15, 0.45),
  ),
)
def test_longitudinal_mpc_personality_values(personality, t_follow, jerk_factor):
  assert get_T_FOLLOW(personality) == pytest.approx(t_follow)
  assert get_jerk_factor(personality) == pytest.approx(jerk_factor)
