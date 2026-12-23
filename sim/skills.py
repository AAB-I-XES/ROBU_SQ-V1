"""Hop skill: a leg-extension jump sequence the learner can trigger (and the scripted demos use).

phase 0 idle -> 1 crouch -> 2 push (explosive extension) -> 3 flight (legs tucked) -> 4 landing (soft) -> idle
Heights are hip-to-axle distances [m] for the two legs; they are applied directly to the leg position targets.
"""
from dataclasses import dataclass

IDLE, CROUCH, PUSH, FLIGHT, LAND = range(5)


@dataclass
class HopParams:
    crouch_h: float = 0.28
    push_h: float = 0.44
    tuck_h: float = 0.30
    t_crouch: float = 0.18
    t_push_max: float = 0.15
    t_flight_max: float = 0.45
    t_land: float = 0.25
    cooldown: float = 0.4


class Hop:
    def __init__(self, p: HopParams | None = None):
        self.p, self.phase, self.t, self.cool = p or HopParams(), IDLE, 0.0, 0.0

    @property
    def active(self):
        return self.phase != IDLE

    def trigger(self):
        if self.phase == IDLE and self.cool <= 0.0:
            self.phase, self.t = CROUCH, 0.0
            return True
        return False

    def step(self, dt, grounded, h_nominal):
        """Advance the state machine. Returns the leg height to command (or None when idle)."""
        p = self.p
        self.t += dt
        self.cool = max(0.0, self.cool - dt)
        if self.phase == CROUCH:
            if self.t >= p.t_crouch:
                self.phase, self.t = PUSH, 0.0
            return p.crouch_h
        if self.phase == PUSH:
            if (not grounded and self.t > 0.02) or self.t >= p.t_push_max:
                self.phase, self.t = FLIGHT, 0.0
            return p.push_h
        if self.phase == FLIGHT:
            if (grounded and self.t > 0.08) or self.t >= p.t_flight_max:
                self.phase, self.t = LAND, 0.0
            return p.tuck_h
        if self.phase == LAND:
            if self.t >= p.t_land:
                self.phase, self.t, self.cool = IDLE, 0.0, p.cooldown
            return 0.5 * (p.tuck_h + h_nominal)
        return None
