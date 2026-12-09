"""Compose the existing opt-in shot objective and input schedule constraints."""
from .pattern_mpc import PatternMPCController
from .schedule_mpc import ScheduleMPCController


class PatternScheduleMPCController(PatternMPCController, ScheduleMPCController):
    """Cooperative super builds Tracking once, then blocks U and substitutes refs.

    No new objective, dynamics, bounds, solver or warm-start implementation.
    Pattern._solve_once continues through Schedule to Tracking's solver gate.
    """
    pass
