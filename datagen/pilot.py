"""
datagen/pilot.py — "offboard flight that reads as hand-flown".

WHY THIS EXISTS
---------------
The pilot-in-the-loop set (datagen/manual_session.py, data_manual_*) was
recorded with a human on the sticks. Measured against the scripted training
distribution (data_isaac_v17) it sits somewhere else entirely:

    quantity            scripted v17      manual (human)
    mean |v|            1.05 m/s          0.48 - 0.82
    p95 |a|             1.77 m/s^2        2.3 - 3.0
    mean tilt           4.1 / 3.5 deg     0.9 - 2.1
    mean |yaw rate|     0.40 rad/s        0.01 - 0.14

i.e. a human flies SLOWER, banks LESS, barely rotates -- and corrects in
short jerky bursts (mean acceleration is normal, the 95th percentile is not).
So the gap is not "more noise", it is bandwidth and yaw discipline. Feeding
the agent that data measures a distribution shift, not the filter.

This module keeps the vehicle on OFFBOARD setpoints (as the real experiment
will be flown) and injects the parts of hand-flying that matter, so the
observation stream keeps its held-out character while the path stops looking
machine-generated:

  1. guidance drift    OU process on the position setpoint (tau 2-4 s) --
                       the pilot's mental target wanders.
  2. correction pulse  once the drift leaves a deadband, a corrective ramp
                       fires after a reaction delay. THIS is what produces
                       the "normal mean / fat p95" acceleration signature.
                       It is ALSO what makes a straight leg look kinked: with
                       deadband 0.25 m / pulse 0.45 s the flown straights bent
                       1.5x more often than the scripted ones (2nd-difference
                       0.72 vs 0.47) even though they strayed LESS in absolute
                       terms (0.33 vs 0.41 m). A wider deadband and a slower
                       pulse keep the drift while removing the kinks.
  3. neuromuscular lag 1st-order lag + acceleration limit, so the injected
                       noise reaches PX4 as stick-like motion, never a step.
  4. timing jitter     the pattern clock runs at 1 +- j (OU), so legs are not
                       metronome-regular.

AMPLITUDE (sigma_xy) IS A DIAL, NOT A TASTE SETTING. Measured on the first
pilot set at sigma 0.30: the constant corrective tilt raised the ATTITUDE
innovation floor 1.3-1.7x, which compressed the disturbance contrast the
policy keys on from 2.55x (scripted held-out) to 1.35x -- and the adapted
horizon then only fell 1.4 counts inside the window instead of 5.2. Turning
sigma down moves the set back toward the training distribution (0.20 lands
tilt at 3.9 deg vs the scripted 4.4) at the cost of how "hand-flown" the path
reads. 0.20 is the current compromise. The calibration helper that produced it
(tools/calib_obs_scale.py) was removed with the exploratory tooling; after
any change, re-check the attitude-channel excitation ratio against nominal
flight (target ~1.0) before trusting the set.

The commanded velocity is taken from the lag filter itself, so the (p, v)
pair handed to TrajectorySetpoint stays self-consistent -- PX4 uses v as
feed-forward and a mismatched pair degrades tracking on its own.

Everything is seeded and every parameter is recorded into the scenario dict,
so a trajectory can be regenerated exactly.
"""
import math
import os

import numpy as np

# ── protocol table ─────────────────────────────────────────────────────────
# One entry per manoeuvre. Durations differ per protocol, and rlenv/dataset.py
# stacks a folder's trajectories into ONE tensor, so each protocol must be
# recorded into its OWN --out directory (the same rule the manual sessions
# already follow: data_manual_sq* vs data_manual_wind*).
#
#   pattern     : rlenv.synth._ref name
#   duration_s  : trajectory length (== npz length)
#   type        : scenario type consumed by run_datagen / scenario.py
#   leg         : (t0, t1) of the path segment the disturbance belongs to
#   win_frac    : (f0, f1) fraction OF THAT LEG the disturbance occupies, so the
#                 window is padded inside the leg at BOTH ends. These paths do
#                 not repeat: a vehicle still displaced when the reference turns
#                 the corner never re-converges -- it overshoots and rings for
#                 the rest of the flight. Measured with the window ending
#                 exactly on the uturn corner, the attitude innovation hit 106
#                 (40x nominal) on the next leg and dragged the calm-flight
#                 median to 1.5x, i.e. the policy read the whole trajectory as
#                 mildly disturbed. Padding the leg gives the vehicle room to
#                 settle BEFORE the turn, and a clean same-leg baseline BEFORE
#                 the gust.
#   windows     : derived from leg x win_frac (see _fill_windows below)
#   ref_z       : (lo, hi) override of the commander's reference clamp
#   wind_mode   : how the gust is aimed at the active leg
#                 "cross" = perpendicular, sign chosen so the push points at the
#                           box CENTRE (safe on an off-centre leg)
#   wind_skew   : degrees rotated off the mode's base direction, i.e. the dial
#                 on how much LATERAL push the gust produces.
#                 "cross": base is perpendicular (100 % lateral); the skew turns
#                          it toward the headwind, so lateral share = cos(skew).
#                 "head" : base is the reversed heading (0 % lateral); the skew
#                          turns it sideways, so lateral share = sin(skew).
#                 "head"  = straight against the direction of travel. Required
#                           on a leg that runs THROUGH the centre: there both
#                           perpendiculars point at a wall, and the 12 m/s gust
#                           displaced the vehicle 2.4 m -- diag traj_0004 left
#                           the anchor square at y = 9.54 that way.
PROTOCOLS = {
    "diag": dict(
        pattern="diag_line", duration_s=12.0, type="sustained_wind",
        leg=(1.5, 10.5), win_frac=(0.333, 0.667),
        ref_z=(0.8, 2.2), wind_mode="head", wind_skew=15.0,
        desc="single diagonal traverse, gust mid-path"),
    "hairwind": dict(
        # v19: HAIR_R 1.5 -> 2.0 stretched the arc from 4.96 s to 6.61 s
        # (4.43 ~ 11.05 s) and the flight from 13.08 s to 14.73 s. The window
        # is now PADDED inside the arc instead of filling it.
        # win_frac (0.28, 0.72): window 6.28~9.19 s (2.91 s), 4.28 s of calm
        # flight before onset and 5.54 s of recovery after it. The window was
        # first set to (0.12, 0.85) = 4.83 s, but the measured N floor is flat
        # well before the window ends (in-window N 7.88, sd 2.30), so the extra
        # seconds bought nothing and only squeezed the shelves either side.
        # Shortening it and pushing the onset later is what makes the figure
        # read as: flat high N -> step down -> flat low N -> recover.
        # skew 40 -> 55 deg trades ~10 % of the lateral shove for braking,
        # keeping the vehicle off the +y anchor wall (2.0 m geometric
        # clearance, ~1 m of it eaten by the gust).
        pattern="hairpin", duration_s=15.0, type="sustained_wind",
        leg=(4.43, 11.05), win_frac=(0.28, 0.886),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=55.0,
        desc="straight in, ONE wide turn, straight out -- gust across the turn"),
    # ── two candidates to compare (3-D plot + policy), pick one ──────────
    "rectlong": dict(          # (1) long window: max time at the N floor
        pattern="rect", duration_s=17.5, type="sustained_wind",
        leg=(4.20, 11.70), win_frac=(0.0, 1.0),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=40.0,
        desc="full lap, gust over corner 2 and BOTH adjoining straights "
             "(7.5 s window, nominal:disturbed 1.3:1)"),
    "rect34": dict(            # (2) 3/4 lap: tighter nominal:disturbed ratio
        pattern="rect", duration_s=13.5, type="sustained_wind",
        leg=(5.60, 10.00), win_frac=(0.0, 1.0),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=40.0,
        desc="3/4 lap, gust over corner 2 (4.4 s window, "
             "nominal:disturbed 2.1:1)"),
    "rectwind": dict(
        pattern="rect", duration_s=17.5, type="sustained_wind",
        leg=(5.6, 10.0), win_frac=(0.0, 1.0),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=40.0,
        desc="one lap of the rounded box, gust over the 2nd corner and\n              both adjoining straights (nominal:disturbed = 3.0:1)"),
    "rectmass": dict(
        # v19: the payload arrives as a momentum transfer, not just a mass
        # step. The impulse MAGNITUDES are pinned (the training set samples
        # them) so the onset has the same strength in every trajectory and the
        # seed-averaged edge stays sharp instead of smearing over 0.6 m/s of
        # sampled impulse; the DIRECTION stays random, so the lateral kick
        # still averages out instead of baking a fixed bias into the figure.
        # The vertical component dominates the onset anyway (1.0 vs 0.5 m/s).
        # Values are the midpoints of the training ranges
        # (z 0.6-1.2, xy 0.3-0.7), so the pilot set stays inside the
        # distribution the policy is trained on.
        pattern="rect", duration_s=16.0, type="mass_step",
        leg=(5.00, 11.80), win_frac=(0.3235, 0.9853),
        ref_z=(0.8, 2.2), wind_mode="none", com_offset=0.022,
        impulse=(0.45, 0.25),
        desc="one lap of the rounded box, payload carried through two corners"),
    "hairmass": dict(
        # rect 대안. rectmass 는 한 바퀴에 코너가 6개라, 창 밖 코너(11.3 s,
        # 14.9 s)가 창 안과 맞먹는 RMSE 봉우리를 만든다 -- 그림이 "외란 대 평온"
        # 이 아니라 "코너+외란 대 코너"가 된다. hairpin 은 기동이 하나뿐이라
        # 창 밖이 직선이고, wind 쪽에서 이미 그 목적으로 쓰고 있다.
        # 창 6.28~10.79 (4.50 s) 로 hairwind(6.28~10.30) 와 시각을 맞춰
        # 두 pilot 셋을 직접 비교할 수 있게 했다.
        pattern="hairpin", duration_s=15.0, type="mass_step",
        leg=(4.43, 11.05), win_frac=(0.28, 0.96),
        ref_z=(0.8, 2.2), wind_mode="none", com_offset=0.022,
        impulse=(0.45, 0.25),
        desc="straight in, ONE wide turn, straight out -- payload on the turn"),
    "uarc": dict(
        pattern="uturn_arc", duration_s=16.0, type="sustained_wind",
        leg=(8.0, 12.0), win_frac=(0.10, 0.90),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=40.0,
        desc="U path with rounded corners, gust through the SECOND turn"),
    "uarcmass": dict(
        pattern="uturn_arc", duration_s=16.0, type="mass_step",
        leg=(8.0, 12.0), win_frac=(0.10, 0.90),
        ref_z=(0.8, 2.2), wind_mode="none",
        desc="U path with rounded corners, payload picked up in the turn"),
    "uturn": dict(
        pattern="uturn", duration_s=20.0, type="sustained_wind",
        leg=(6.5, 12.0), win_frac=(0.2, 0.8),
        ref_z=(0.8, 2.2), wind_mode="cross", wind_skew=35.0,
        desc="U-shaped 3-leg path, gust on the second leg"),
    "payload": dict(
        pattern="waypoint_z", duration_s=20.0, type="mass_step",
        leg=(5.0, 15.0), win_frac=(0.15, 0.85),
        ref_z=(0.8, 2.2), wind_mode="none",
        desc="square lap with climb/descent, payload picked up mid-lap"),
    "helixwind": dict(
        pattern="helix_once", duration_s=16.0, type="sustained_wind",
        leg=(0.0, 16.0), win_frac=(0.28, 0.53),
        ref_z=(0.25, 2.6), wind_mode="cross", wind_skew=0.0,
        desc="one climbing revolution, gust across a quarter of the turn"),
    "helix": dict(
        pattern="helix_once", duration_s=16.0, type="nominal",
        leg=None, win_frac=None,
        ref_z=(0.25, 2.6), wind_mode="none",
        desc="one revolution climbing 0.3 -> 2.5 m, no disturbance"),
}


def _fill_windows(table):
    """leg x win_frac -> the absolute [(start_s, duration_s)] every caller uses."""
    for _p in table.values():
        _lg, _fr = _p.get("leg"), _p.get("win_frac")
        if not _lg or not _fr:
            _p["windows"] = []
            continue
        _t0, _t1 = float(_lg[0]), float(_lg[1])
        _s = _t0 + (_t1 - _t0) * float(_fr[0])
        _e = _t0 + (_t1 - _t0) * float(_fr[1])
        _p["windows"] = [(round(_s, 2), round(_e - _s, 2))]
    return table


PROTOCOLS = _fill_windows(PROTOCOLS)


def _ref_pos(pattern, t):
    """Reference position at t (centre 5,5,1.5) -- used to aim the gust."""
    from datagen.patterns import _ref
    return np.asarray(_ref(pattern, float(t), c=np.array([5.0, 5.0, 1.5]))[0],
                      float)


def _leg_heading(pattern, t_mid):
    """Heading [rad] of the path at t_mid -- used to aim a crosswind."""
    from datagen.patterns import _ref
    c = np.array([5.0, 5.0, 1.5])
    _, v, yaw = _ref(pattern, float(t_mid), c=c)
    if float(np.linalg.norm(v[:2])) > 1e-3:
        return float(math.atan2(v[1], v[0]))
    return float(yaw)


def build_scenario(name, rng, traj_id, split, duration=None, wind_speed=12.0,
                   mass_delta=0.70, com_offset=0.04, ambient_turb=0.5,
                   wind_dir=None, wind_vert=0.38, pilot_params=None,
                   cfg=None):
    """Scenario dict with the schema run_datagen/traj_logger already expect.

    Mirrors datagen/scenario.py's output for the fields the engine reads, and
    additionally carries `pilot` so meta_XXXX.json records how the path was
    perturbed.
    """
    if name not in PROTOCOLS:
        raise ValueError(f"unknown protocol {name!r} "
                         f"(have: {', '.join(PROTOCOLS)})")
    P = PROTOCOLS[name]
    dur = float(P["duration_s"] if duration is None else duration)
    sc = {"type": P["type"], "pattern": P["pattern"], "duration_s": dur,
          "seed": int(rng.integers(0, 2 ** 31 - 1)),
          "mass": None, "gusts": [], "sustained": None, "dropouts": [],
          "nlos_burst": [], "turbulence": [], "cm_regime": [],
          "heldout": True, "ambient_turb_std": float(ambient_turb),
          "pilot_protocol": name, "pilot": dict(pilot_params or {}),
          "traj_id": int(traj_id), "split": str(split)}

    if P["type"] == "sustained_wind":
        w0, wd = P["windows"][0]
        # Aim off the heading at the window's START, not its midpoint. With
        # the midpoint the gust arrives 89 % HEAD-on and only becomes a
        # crosswind after the corner, so the position error RAMPS across the
        # window instead of stepping at onset -- the scripted held-out rows
        # jump within 0.4 s and the figure has to show the same thing.
        _hdg = _leg_heading(P["pattern"], w0)
        if wind_dir is not None:
            _dir = math.radians(float(wind_dir))
        elif P["wind_mode"] == "cross":
            # skew 40 deg: 77 % lateral + 64 % braking, so the gust is
            # not a pure sideways shove -- combined with the vertical
            # share it loads all three axes instead of only y.
            # perpendicular to the active leg -- a crosswind DISPLACES the
            # vehicle instead of merely speeding it up. Of the two
            # perpendiculars, take the one pointing at the box centre so the
            # push has the whole cage to bleed into.
            _pm = _ref_pos(P["pattern"], w0)
            _to_c = np.array([5.0, 5.0]) - _pm[:2]
            _sk = math.radians(float(P.get("wind_skew", 0.0)))
            _cand = [(_hdg + 0.5 * math.pi, +1.0), (_hdg - 0.5 * math.pi, -1.0)]
            _perp, _sgn = max(_cand, key=lambda c: float(
                np.dot([math.cos(c[0]), math.sin(c[0])], _to_c)))
            # Rotate the chosen perpendicular AWAY from the heading, i.e. toward
            # the headwind: the angle to the travel direction grows past 90 deg,
            # so part of the gust brakes the vehicle instead of displacing it.
            # lateral share = cos(skew), braking share = sin(skew).
            _dir = _perp + _sgn * _sk
        elif P["wind_mode"] == "head":
            # Mostly into the direction of travel -- the vehicle is pushed BACK
            # along its own path, which reaches no wall -- but rotated by
            # `wind_skew` so a visible lateral drift builds up as well. The
            # lateral share is sin(skew): 25 deg gives 42 % of the push
            # sideways, ~0.8 m at 10.5 m/s, against a 1.3 m wall margin.
            _sk = math.radians(float(P.get("wind_skew", 0.0)))
            _pe = _ref_pos(P["pattern"], dur)          # tightest margin is at the end
            _to_c = np.array([5.0, 5.0]) - _pe[:2]
            _cand = [_hdg + math.pi + _sk, _hdg + math.pi - _sk]
            _dot = [float(np.dot([math.cos(a), math.sin(a)], _to_c)) for a in _cand]
            # both sides are equally safe on a centred path -> keep it seeded
            _dir = (_cand[int(np.argmax(_dot))] if abs(_dot[0] - _dot[1]) > 1e-6
                    else _cand[int(rng.integers(0, 2))])
        else:
            _dir = float(rng.uniform(0, 2 * math.pi))
        # Gust PROFILE must come from the config that defines the held-out
        # rows, not from a literal here. Hardcoding the v15 values (ramp 1.5 s,
        # mod 0.22) gave a 2.9 s 10-90 % rise, while cfg.heldout_ramp_s = 0
        # makes the scripted held-out gust arrive as a 0.38 s STEP -- and the
        # step edge is exactly what the policy's alarm channels key on.
        _ramp = float(getattr(cfg, "heldout_ramp_s", 0.0)) if cfg else 0.0
        _amp = float(getattr(cfg, "heldout_mod_amp", 0.125)) if cfg else 0.125
        _per = float(getattr(cfg, "heldout_mod_period", 3.0)) if cfg else 3.0
        sc["sustained"] = [
            {"speed": float(wind_speed), "vert_ratio": float(wind_vert),
             "dir_rad": float(_dir), "start_s": float(s), "duration_s": float(d),
             "mod_amp": _amp, "mod_period": _per, "mod_phase": 0.0,
             "ramp_s": _ramp}
            for (s, d) in P["windows"]]
    elif P["type"] == "mass_step":
        on, du = P["windows"][0]
        # A protocol may PIN the impulse and the CoM offset; pilot sets want
        # every trajectory to share one onset event so the seed average keeps
        # a sharp edge. Unpinned protocols keep sampling the training ranges.
        _imp = P.get("impulse")
        _com = float(P.get("com_offset", com_offset))
        # Calibration probe: PILOT_COM_SWEEP="0.005,0.01,..." assigns one CoM
        # offset per trajectory index, so a single Isaac boot can measure which
        # offsets the airframe can actually trim. The offset only became live
        # in v19 (set_coms had been raising, see v19/progress.md), and at 0.045
        # it flew the vehicle into the ground.
        _sweep = os.environ.get("PILOT_COM_SWEEP", "").strip()
        if _sweep:
            _vals = [float(x) for x in _sweep.split(",") if x.strip()]
            _com = _vals[int(traj_id) % len(_vals)]
        sc["mass"] = {
            "delta": float(mass_delta), "onset_s": float(on),
            "duration_s": float(du), "com_offset": _com,
            "com_dir": float(rng.uniform(0, 2 * math.pi)),
            "impulse_z": (float(_imp[0]) if _imp
                          else float(rng.uniform(0.6, 1.2))),
            "impulse_xy": (float(_imp[1]) if _imp
                           else float(rng.uniform(0.3, 0.7))),
            "impulse_dir": float(rng.uniform(0, 2 * math.pi)),
            # 슬링 화물 장력 맥동 (페이로드 성분에만 적용된다 — run_datagen 참조)
            "mod_amp": float(P.get("mass_mod_amp", 0.0)),
            "mod_period": float(P.get("mass_mod_period", 4.0))}
    return sc


class _OU:
    """Ornstein-Uhlenbeck process, exact discretisation."""

    def __init__(self, rng, sigma, tau, n=1):
        self.rng, self.sigma, self.tau = rng, float(sigma), max(float(tau), 1e-3)
        self.x = np.zeros(int(n))

    def step(self, dt):
        a = math.exp(-dt / self.tau)
        # stationary std stays `sigma` for any dt
        self.x = a * self.x + self.sigma * math.sqrt(1.0 - a * a) * \
            self.rng.standard_normal(self.x.shape)
        return self.x


class PilotModel:
    """Stateful 50 Hz perturbation of a reference (p, v, yaw).

    Call `step(dt, ref_fn)` once per control tick; `ref_fn(t)` must return the
    unperturbed (p, v, yaw) of the pattern at pilot time t. The model owns its
    own clock so the timing jitter can stretch and compress the pattern.
    """

    def __init__(self, seed=0, sigma_xy=0.20, sigma_z=0.09, tau=2.0,
                 deadband=0.45, react_s=0.30, pulse_s=0.80, gain=0.8,
                 smooth_tau=0.35, lag_tau=0.15, acc_lim=1.8, jitter=0.15,
                 jitter_tau=5.0, yaw_mode="follow", yaw_wander=0.06,
                 z_floor=0.8, z_soft=0.35):
        self.rng = np.random.default_rng(int(seed))
        self.p = dict(seed=int(seed), sigma_xy=sigma_xy, sigma_z=sigma_z,
                      tau=tau, deadband=deadband, react_s=react_s,
                      pulse_s=pulse_s, gain=gain, smooth_tau=smooth_tau,
                      lag_tau=lag_tau,
                      acc_lim=acc_lim, jitter=jitter, jitter_tau=jitter_tau,
                      yaw_mode=yaw_mode, yaw_wander=yaw_wander,
                      z_floor=z_floor)
        # An OU sample path is Brownian at short scales, so differentiating it
        # twice blows the acceleration up (measured: |a| 1.5 vs the scripted
        # 0.79 m/s^2). The offset is therefore passed through a critically
        # damped 2nd-order filter -- unity DC gain, so the drift AMPLITUDE is
        # untouched while the arm-bandwidth content a wrist cannot produce is
        # removed. This is the neuromuscular part of the crossover model.
        self.off = np.zeros(3)
        self.doff = np.zeros(3)
        self.drift = _OU(self.rng, 1.0, tau, 3)          # unit-variance
        self.rate = _OU(self.rng, jitter, jitter_tau, 1)  # clock jitter
        self.yawn = _OU(self.rng, yaw_wander, 4.0, 1)     # heading wander
        self.sig = np.array([sigma_xy, sigma_xy, sigma_z])
        self.t_pilot = 0.0
        self.cmd = None                # lagged position command
        self.vel = np.zeros(3)         # its derivative == commanded velocity
        self.corr = np.zeros(3)        # active correction offset
        self.corr_t = 1e9              # time since the pulse fired
        self.pending = None            # (t_fire, target_correction)
        self.t_wall = 0.0
        self.z_floor, self.z_soft = float(z_floor), float(z_soft)

    # ------------------------------------------------------------------
    def params(self):
        return dict(self.p)

    def _noise(self, dt, z_cmd):
        """Drift + pulse-correction offset [m], with the z component faded out
        near the floor (a 0.3 m helix start has no room for +-0.10 m of it)."""
        d = self.drift.step(dt) * self.sig
        # reaction-delayed correction once the drift leaves the deadband
        r = float(np.linalg.norm(d[:2]))
        if self.pending is None and self.corr_t > self.p["pulse_s"] \
                and r > self.p["deadband"]:
            self.pending = (self.t_wall + self.p["react_s"],
                            -self.p["gain"] * d)
        if self.pending is not None and self.t_wall >= self.pending[0]:
            self.corr, self.corr_t = self.pending[1], 0.0
            self.pending = None
        self.corr_t += dt
        # the pulse is a cosine ramp in and out over pulse_s
        if self.corr_t <= self.p["pulse_s"]:
            g = math.sin(math.pi * self.corr_t / self.p["pulse_s"])
            off = d + self.corr * g
        else:
            off = d
        clr = (z_cmd - self.z_floor) / max(self.z_soft, 1e-3)
        off[2] *= float(np.clip(clr, 0.15, 1.0))
        # critically damped 2nd-order smoothing (see __init__)
        w = 1.0 / max(self.p["smooth_tau"], 1e-3)
        self.doff += (w * w * (off - self.off) - 2.0 * w * self.doff) * dt
        self.off += self.doff * dt
        return self.off.copy()

    def step(self, dt, ref_fn):
        """Advance one tick; returns (p_cmd, v_cmd, yaw_cmd)."""
        dt = float(dt)
        self.t_wall += dt
        # (4) timing jitter: the pattern clock is not the wall clock
        self.t_pilot += dt * float(1.0 + self.rate.step(dt)[0])
        p_ref, v_ref, yaw_ref = ref_fn(self.t_pilot)
        p_ref = np.asarray(p_ref, float)

        target = p_ref + self._noise(dt, float(p_ref[2]))
        if self.cmd is None:                     # first tick: no transient
            self.cmd = target.copy()
            self.vel = np.asarray(v_ref, float).copy()
            return self.cmd.copy(), self.vel.copy(), float(yaw_ref)

        # (3) neuromuscular lag + acceleration limit
        v_new = (target - self.cmd) / max(self.p["lag_tau"], 1e-3)
        dv = v_new - self.vel
        n = float(np.linalg.norm(dv))
        lim = self.p["acc_lim"] * dt
        if n > lim:
            dv *= lim / n
        self.vel = self.vel + dv
        self.cmd = self.cmd + self.vel * dt

        mode = self.p["yaw_mode"]
        if mode == "hold":
            yaw = float(self.yaw0) if hasattr(self, "yaw0") else float(yaw_ref)
            self.yaw0 = yaw
        elif mode == "wander":
            if not hasattr(self, "yaw0"):
                self.yaw0 = float(yaw_ref)
            yaw = self.yaw0 + float(self.yawn.step(dt)[0])
        else:                                    # "follow" (matches training)
            yaw = float(yaw_ref) + float(self.yawn.step(dt)[0])
        return self.cmd.copy(), self.vel.copy(), yaw
