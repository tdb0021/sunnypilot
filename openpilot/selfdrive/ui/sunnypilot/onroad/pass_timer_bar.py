"""Ram HD auto-pass confirmation timer bar helpers.

Kept separate from the raylib alert renderer so the drain math can be tested
without the onroad UI process.
"""


def pass_timer_fill_width(progress: float, bar_width: float) -> float:
  """Draining timer-bar fill width. progress is 1.0 at prompt start and 0.0 at timeout."""
  return max(0.0, bar_width) * max(0.0, min(1.0, float(progress)))
