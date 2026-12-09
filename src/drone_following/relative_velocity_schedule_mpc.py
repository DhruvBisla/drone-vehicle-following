"""Compose the opt-in set-compatible velocity cost with scheduled input blocks."""
from .relative_velocity_mpc import RelativeVelocityMPCController
from .schedule_mpc import ScheduleMPCController


class RelativeVelocityScheduleMPCController(RelativeVelocityMPCController, ScheduleMPCController):
    """Cooperative super builds Tracking once, then blocks, then cost substitution."""
    pass
