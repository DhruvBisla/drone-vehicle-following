"""Opt-in application-relative input blocks; original controller stays unchanged."""
from .tracking_mpc import TrackingMPCController


class ScheduleMPCController(TrackingMPCController):
    def __init__(self, *args, input_block_steps=1, **kwargs):
        if isinstance(input_block_steps, bool) or not isinstance(input_block_steps, int) or input_block_steps<1:
            raise ValueError('input_block_steps must be a positive integer')
        super().__init__(*args, **kwargs)
        if input_block_steps>self.n:
            raise ValueError('input_block_steps cannot exceed the horizon')
        self.input_block_steps=input_block_steps
        self.input_blocks=[(start,min(start+input_block_steps,self.n)) for start in range(0,self.n,input_block_steps)]
        # Keep all original 100ms dynamics, physical bounds and stage costs.
        # Parent validate_solution evaluates the complete current opti.g,
        # including these new equalities, before accepting any candidate.
        for start,stop in self.input_blocks:
            for k in range(start+1,stop):
                self.opti.subject_to(self.U[:,k]==self.U[:,start])
