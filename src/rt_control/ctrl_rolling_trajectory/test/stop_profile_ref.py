"""Reference model for the Rolling local stop (jerk-limited, trapezoidal acceleration).

This file is the executable specification. The C++ port must reproduce every function here
within 1e-9 (times in s, positions in rad or m) on the vectors produced by `golden_vectors()`.

Profile of one axis, braking from (p0, v0, a0) to v = 0, a = 0:
  phase 1: jerk constant, acceleration a0 -> -P (in the braking frame), duration t1
  phase 2: acceleration constant -P, duration t2 >= 0
  phase 3: jerk +J, acceleration -P -> 0, duration t3 = P / J
All math is closed form with a fixed number of branches. No iteration.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class Profile:
    sigma: float  # braking frame sign: physical = sigma * frame
    jerk1: float  # signed jerk of phase 1 in the frame (-J or +J)
    peak: float  # P >= 0, the frame deceleration of phase 2
    t1: float
    t2: float
    t3: float
    jerk: float  # J

    @property
    def duration(self) -> float:
        return self.t1 + self.t2 + self.t3


def _frame(v0: float, a0: float, jerk: float) -> tuple[float, float, float]:
    # Velocity reached if acceleration is ramped to zero at full jerk decides the direction.
    v_ramp = v0 + a0 * abs(a0) / (2.0 * jerk)
    sigma = -1.0 if v_ramp < 0.0 else 1.0
    return sigma, sigma * v0, sigma * a0


def minimum_time(v0: float, a0: float, decel: float, jerk: float) -> Profile:
    """Shortest stop with |a| <= decel and |j| <= jerk. Requires |a0| <= decel."""
    sigma, v, a = _frame(v0, a0, jerk)
    cruise = v + a * a / (2.0 * jerk) - decel * decel / jerk
    if cruise >= 0.0:
        peak, t2 = decel, cruise / decel
    else:
        peak, t2 = math.sqrt(max(jerk * v + 0.5 * a * a, 0.0)), 0.0
    return Profile(sigma, -jerk, peak, (a + peak) / jerk, t2, peak / jerk, jerk)


def stretched(v0: float, a0: float, decel: float, jerk: float, duration: float) -> Profile | None:
    """Stop in exactly `duration` (>= minimum_time) with the same limits. None = no solution."""
    own = minimum_time(v0, a0, decel, jerk)
    if duration <= own.duration * (1.0 + 1e-12):
        return own  # the axis that sets the common time keeps its own profile
    sigma, v, a = _frame(v0, a0, jerk)
    if v == 0.0 and a == 0.0:
        return Profile(sigma, -jerk, 0.0, 0.0, duration, 0.0, jerk)
    # Case A: phase 1 decreases acceleration (P >= -a). Smaller root keeps t2 >= 0.
    b = jerk * duration - a
    c = jerk * v + 0.5 * a * a
    disc = b * b - 4.0 * c
    if disc < 0.0 and disc > -1e-12 * b * b:
        disc = 0.0  # double root rounded below zero
    if disc >= 0.0:
        peak = (b - math.sqrt(disc)) / 2.0
        t1 = (a + peak) / jerk
        t2 = duration - t1 - peak / jerk
        if peak >= -a - 1e-12 and t2 >= -1e-12 and peak <= decel * (1.0 + 1e-12):
            return Profile(sigma, -jerk, peak, max(t1, 0.0), max(t2, 0.0), peak / jerk, jerk)
    # Case B: currently braking harder than needed, phase 1 raises acceleration (P < -a).
    hold = duration + a / jerk
    if hold > 0.0:
        v_ramp = v - a * a / (2.0 * jerk)
        peak = v_ramp / hold
        t1 = -(a + peak) / jerk
        t2 = duration - t1 - peak / jerk
        if 0.0 <= peak < -a and t1 >= 0.0 and t2 >= -1e-12:
            return Profile(sigma, +jerk, peak, t1, max(t2, 0.0), peak / jerk, jerk)
    return None


def sample(
    profile: Profile, p0: float, v0: float, a0: float, t: float
) -> tuple[float, float, float]:
    """Physical (p, v, a) at time t after braking starts; holds the end state after the stop."""
    p, v, a = p0, profile.sigma * v0, profile.sigma * a0
    p_frame = 0.0
    remaining = max(t, 0.0)
    for duration, j in ((profile.t1, profile.jerk1), (profile.t2, 0.0), (profile.t3, profile.jerk)):
        dt = min(remaining, duration)
        p_frame += v * dt + a * dt * dt / 2.0 + j * dt**3 / 6.0
        v += a * dt + j * dt * dt / 2.0
        a += j * dt
        remaining -= dt
        if remaining <= 0.0:
            break
    if t >= profile.duration:
        v, a = 0.0, 0.0
    return p0 + profile.sigma * p_frame, profile.sigma * v, profile.sigma * a


def group_stop(points, limits, arm_axes, lift_axes):
    """Arms share one stop time, the lift stops alone. Returns per-axis profiles.

    points: list of (p, v, a); limits: list of (decel, jerk).
    """
    profiles = [None] * len(points)
    arm_min = [minimum_time(points[i][1], points[i][2], *limits[i]) for i in arm_axes]
    common = max(p.duration for p in arm_min)
    for i, own in zip(arm_axes, arm_min):
        profiles[i] = stretched(points[i][1], points[i][2], *limits[i], common) or own
    for i in lift_axes:
        profiles[i] = minimum_time(points[i][1], points[i][2], *limits[i])
    return profiles


def _check(profile, v0, a0, decel, jerk):
    """Integrate finely and assert end at rest within limits."""
    p, v, a = sample(profile, 0.0, v0, a0, profile.duration - 1e-12)
    assert abs(v) < 1e-7 and abs(a) < 1e-6, (v, a, profile)
    assert profile.peak <= decel * (1 + 1e-9)
    assert min(profile.t1, profile.t2, profile.t3) >= 0.0


def golden_vectors(seed=7, count=20000):
    rng = random.Random(seed)
    cases = []
    for _ in range(count):
        decel, jerk = rng.choice(
            [
                (6.511125307490046, 250.0),
                (8.698895524864938, 250.0),
                (15.62680545773123, 250.0),
                (0.8, 20.0),
            ]
        )
        limit_a = 0.4 if decel == 0.8 else decel  # planned acceleration bound per axis
        v0 = rng.uniform(-1.75, 1.75) if decel != 0.8 else rng.uniform(-0.1666, 0.1666)
        a0 = rng.uniform(-limit_a, limit_a)
        if rng.random() < 0.1:
            a0 = 0.0
        if rng.random() < 0.05:
            v0 = 0.0
        own = minimum_time(v0, a0, decel, jerk)
        _check(own, v0, a0, decel, jerk)
        extra = rng.choice([0.0, 1e-6, rng.uniform(0.0, 0.05), rng.uniform(0.0, 1.0)])
        st = stretched(v0, a0, decel, jerk, own.duration + extra)
        assert st is not None, (v0, a0, decel, jerk, own.duration, extra)
        _check(st, v0, a0, decel, jerk)
        cases.append(
            dict(
                v0=v0,
                a0=a0,
                decel=decel,
                jerk=jerk,
                t_min=own.duration,
                d_min=sample(own, 0.0, v0, a0, 1e9)[0],
                t_stretch=own.duration + extra,
                d_stretch=sample(st, 0.0, v0, a0, 1e9)[0],
            )
        )
    return cases


if __name__ == "__main__":
    lift = minimum_time(0.1646, 0.0, 0.8, 20.0)
    print(
        "lift 0.1646 m/s: T=%.4f s, distance=%.4f m"
        % (lift.duration, sample(lift, 0, 0.1646, 0, 9)[0])
    )
    arm = minimum_time(0.5, 0.0, 6.511125307490046, 250.0)
    print(
        "arm J1 0.5 rad/s: T=%.4f s, distance=%.4f rad"
        % (arm.duration, sample(arm, 0, 0.5, 0, 9)[0])
    )
    cases = golden_vectors()
    print("golden vectors ok:", len(cases))
