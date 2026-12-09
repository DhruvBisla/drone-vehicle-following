"""Causal, timestamped V2V simulation with delay, loss and finite predictions.

This is an information-channel experiment, not a wireless-network simulator.
Both modes observe only current/past source states. ``state_cv`` broadcasts a
snapshot; the receiver compensates its age by constant-velocity extrapolation.
``shared_ctrv`` broadcasts a finite constant-turn-rate prediction made by the
vehicle from its current velocity and the last two source headings. It is a
model-based prediction, not a communicated route plan or future-truth oracle.

Time is synchronized and starts at zero. Step zero is an explicitly ideal,
immediate bootstrap packet; subsequent packets obey publication, delay and loss
settings. This avoids silently inventing pre-experiment measurements. A stale
finite prediction is linearly interpolated on receipt, then extrapolated with
its final velocity/heading after its timestamped horizon ends. No receiver can
inspect or regenerate the source vehicle's actual future motion.
"""

from collections import deque
from dataclasses import dataclass
from numbers import Integral

import numpy as np

from .state import CarState


WORLD_FRAME = "world_z_up"
_TIME_ATOL = 1e-9


def _integer(value, name, minimum=0):
    if isinstance(value, bool) or not isinstance(value, Integral) or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}.")
    return int(value)


def _snapshot(state):
    if not isinstance(state, CarState):
        raise ValueError("Vehicle states must be CarState instances.")
    return CarState(float(state.timestamp), state.position, state.velocity, float(state.yaw))


def _wrapped_difference(angle):
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


@dataclass(frozen=True)
class VehiclePacket:
    """An immutable source snapshot and optional timestamped finite trajectory.

    Arrays are copied into new read-only CarState values. An empty trajectory
    represents a current-state packet. The trajectory, when supplied, begins
    with the source state and has strictly increasing timestamps.
    """

    state: CarState
    trajectory: tuple[CarState, ...] = ()
    estimated_yaw_rate: float = 0.0
    frame_id: str = WORLD_FRAME

    def __post_init__(self):
        if self.frame_id != WORLD_FRAME:
            raise ValueError("Convert packets to the shared world frame first.")
        if not np.isfinite(self.estimated_yaw_rate):
            raise ValueError("Estimated yaw rate must be finite.")
        state = _snapshot(self.state)
        trajectory = tuple(_snapshot(s) for s in self.trajectory)
        if trajectory:
            first = trajectory[0]
            if (abs(first.timestamp - state.timestamp) > _TIME_ATOL
                    or not np.array_equal(first.position, state.position)
                    or not np.array_equal(first.velocity, state.velocity)
                    or abs(_wrapped_difference(first.yaw - state.yaw)) > 1e-12):
                raise ValueError("The trajectory must begin at the source state.")
            if any(b.timestamp <= a.timestamp for a, b in zip(trajectory, trajectory[1:])):
                raise ValueError("Trajectory timestamps must be strictly increasing.")
        object.__setattr__(self, "state", state)
        object.__setattr__(self, "trajectory", trajectory)
        object.__setattr__(self, "estimated_yaw_rate", float(self.estimated_yaw_rate))


def constant_turn_rate_prediction(state, yaw_rate, horizon, dt):
    """Integrate constant angular rate and horizontal speed analytically.

    For elapsed time tau, horizontal velocity is R(w*tau) v_xy(0). Integrating
    gives dx = sin(w*tau)/w * vx - (1-cos(w*tau))/w * vy, with the corresponding
    rotated expression for dy. The sinc form below has the exact CV limit at
    w=0 and avoids cancellation near zero. Vertical velocity is constant.

    If measured velocity aligns with heading, this is the usual planar CTRV
    model. Otherwise it preserves the measured constant sideslip angle. The
    heading-rate estimate assumes less than pi radians of change per sample.
    """
    horizon = _integer(horizon, "horizon")
    if not np.isfinite(dt) or dt <= 0 or not np.isfinite(yaw_rate):
        raise ValueError("Require finite dt > 0 and finite yaw rate.")
    source = _snapshot(state)
    result = [source]
    vx, vy, vz = source.velocity
    for j in range(1, horizon + 1):
        tau = j * dt
        angle = yaw_rate * tau
        sine_integral = tau * np.sinc(angle / np.pi)
        cosine_integral = .5 * yaw_rate * tau**2 * np.sinc(angle / (2 * np.pi))**2
        displacement = [sine_integral * vx - cosine_integral * vy,
                        cosine_integral * vx + sine_integral * vy, tau * vz]
        c, s = np.cos(angle), np.sin(angle)
        result.append(CarState(source.timestamp + tau,
                               source.position + displacement,
                               [c * vx - s * vy, s * vx + c * vy, vz],
                               source.yaw + angle))
    return tuple(result)


def sample_packet(packet, timestamps):
    """Evaluate only packet data at absolute controller timestamps.

    Returns predictions and the number of samples beyond a finite shared
    trajectory. The state-only CV mode reports zero for this latter count
    because it has no finite transmitted trajectory to exhaust.
    """
    if not isinstance(packet, VehiclePacket) or packet.frame_id != WORLD_FRAME:
        raise ValueError("Require a VehiclePacket in the shared world frame.")
    times = np.asarray(timestamps, dtype=float)
    if (times.ndim != 1 or len(times) == 0 or not np.all(np.isfinite(times))
            or np.any(np.diff(times) <= 0)):
        raise ValueError("Query timestamps must be finite and strictly increasing.")
    if times[0] < packet.state.timestamp - _TIME_ATOL:
        raise ValueError("Cannot use a packet before its source timestamp.")
    trajectory = packet.trajectory
    source_times = np.array([s.timestamp for s in trajectory])
    result, extrapolated = [], 0
    for timestamp in times:
        if not trajectory or timestamp >= source_times[-1] - _TIME_ATOL:
            anchor = trajectory[-1] if trajectory else packet.state
            tau = max(0.0, float(timestamp - anchor.timestamp))
            result.append(CarState(float(timestamp), anchor.position + tau * anchor.velocity,
                                   anchor.velocity, anchor.yaw))
            if trajectory and timestamp > source_times[-1] + _TIME_ATOL:
                extrapolated += 1
            continue
        right = int(np.searchsorted(source_times, timestamp, side="right"))
        if right == 0:
            left, right = 0, 1 if len(trajectory) > 1 else 0
        else:
            left = right - 1
        a, b = trajectory[left], trajectory[right]
        alpha = float((timestamp - a.timestamp) / (b.timestamp - a.timestamp))
        alpha = float(np.clip(alpha, 0., 1.))
        result.append(CarState(float(timestamp), (1 - alpha) * a.position + alpha * b.position,
                               (1 - alpha) * a.velocity + alpha * b.velocity,
                               a.yaw + alpha * _wrapped_difference(b.yaw - a.yaw)))
    return tuple(result), extrapolated


class V2VChannel:
    """One causal transmitter/channel/receiver with a reproducible loss stream.

    ``predict(k, current_state)`` must be called once per consecutive step,
    starting at k=0 with source timestamp zero. Calls at unsent steps update
    only the transmitter's previous measurement. The receiver sees delivered
    packets only; a current observation on a dropped/delayed packet cannot
    influence its prediction. Packet counts include the ideal bootstrap.
    """

    def __init__(self, mode, horizon, dt, delay_steps=0, publish_every_steps=1,
                 drop_probability=0., seed=0, prediction_steps=None):
        if mode not in {"state_cv", "shared_ctrv"}:
            raise ValueError("mode must be 'state_cv' or 'shared_ctrv'.")
        self.horizon = _integer(horizon, "horizon")
        self.delay_steps = _integer(delay_steps, "delay_steps")
        self.publish_every_steps = _integer(publish_every_steps, "publish_every_steps", 1)
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive.")
        if not np.isfinite(drop_probability) or not 0 <= drop_probability <= 1:
            raise ValueError("drop_probability must lie in [0, 1].")
        self.seed = _integer(seed, "seed")
        self.prediction_steps = _integer(
            self.horizon + self.delay_steps + self.publish_every_steps
            if prediction_steps is None else prediction_steps, "prediction_steps")
        self.mode, self.dt = mode, float(dt)
        self.drop_probability = float(drop_probability)
        self._rng = np.random.default_rng(self.seed)
        self._pending = deque()
        self._latest = None
        self._last_source = None
        self._last_step = -1
        self._received_at = None
        self._sent = self._dropped = self._received = 0

    def predict(self, step_index, current_state):
        step_index = _integer(step_index, "step_index")
        if step_index != self._last_step + 1:
            raise ValueError("Call predict at consecutive steps, starting at zero.")
        source = _snapshot(current_state)
        now = step_index * self.dt
        if not np.isclose(source.timestamp, now, rtol=0, atol=_TIME_ATOL):
            raise ValueError("Source timestamp must equal step_index * dt.")
        yaw_rate = 0. if self._last_source is None else (
            _wrapped_difference(source.yaw - self._last_source.yaw)
            / (source.timestamp - self._last_source.timestamp))

        published = step_index % self.publish_every_steps == 0
        dropped = False
        if published:
            self._sent += 1
            # Bootstrap bypasses both delay and loss; it consumes no random draw.
            dropped = step_index > 0 and self._rng.random() < self.drop_probability
            if dropped:
                self._dropped += 1
            else:
                trajectory = (constant_turn_rate_prediction(source, yaw_rate,
                              self.prediction_steps, self.dt)
                              if self.mode == "shared_ctrv" else ())
                packet = VehiclePacket(source, trajectory, yaw_rate)
                delivery_step = 0 if step_index == 0 else step_index + self.delay_steps
                self._pending.append((delivery_step, packet))

        delivered = 0
        while self._pending and self._pending[0][0] <= step_index:
            _, packet = self._pending.popleft()
            self._latest = packet
            self._received_at = now
            self._received += 1
            delivered += 1

        # Immediate bootstrap guarantees a current receiver packet from step 0.
        packet = self._latest
        timestamps = now + np.arange(self.horizon + 1) * self.dt
        prediction, extrapolated = sample_packet(packet, timestamps)
        self._last_source, self._last_step = source, step_index
        diagnostics = {
            "mode": self.mode,
            "source_timestamp_s": float(packet.state.timestamp),
            "received_at_s": float(self._received_at),
            "age_s": float(now - packet.state.timestamp),
            "delay_steps": self.delay_steps,
            "publish_every_steps": self.publish_every_steps,
            "drop_probability": self.drop_probability,
            "seed": self.seed,
            "published_this_step": bool(published),
            "dropped_this_step": bool(dropped),
            "delivered_this_step": delivered,
            "sent_count": self._sent,
            "dropped_count": self._dropped,
            "received_count": self._received,
            "pending_count": len(self._pending),
            "bootstrap": step_index == 0,
            "using_bootstrap_packet": packet.state.timestamp == 0.,
            "source_estimated_yaw_rate_rad_s": packet.estimated_yaw_rate,
            "prediction_steps": self.prediction_steps if packet.trajectory else 0,
            "packet_prediction_end_s": float(packet.trajectory[-1].timestamp) if packet.trajectory else None,
            "horizon_extrapolated_samples": extrapolated,
        }
        return prediction, diagnostics
