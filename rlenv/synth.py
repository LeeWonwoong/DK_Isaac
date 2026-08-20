"""
rlenv/synth.py — Tier-0 synthetic trajectory generator
=======================================================
Produces .npz files with EXACTLY the same schema as the Isaac Sim datagen,
so the whole pipeline (dataset → env → SAC → evaluate) can be developed and
smoke-tested without Isaac Sim, then re-pointed at real sim data.

Plant : full 12-state nonlinear quadrotor (TRUE mass m_true(t), wind drag
        acceleration, small process noise), sub-stepped at dt_int = dt/4.
Control: geometric-ish PD using NOMINAL mass (no integrator) → mass steps and
        wind create realistic tracking + model-mismatch signatures.
Filter model mismatch comes from: m_true != m_nominal, wind force absent from
the filter model, process noise. (decision #5: filter keeps DI-FME model.)

Schema per trajectory  traj_XXXX.npz :
  t        [T]      u [T,4] (thrust N, torques Nm — the model's physical input)
  gt       [T,12]   [p,v,eta,omega]
  m_true   [T]      wind [T,3]
meta_XXXX.json : scenario dict + model constants + anchors.
"""
import json
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import Config                             # noqa: E402
from datagen.scenario import sample_scenario          # noqa: E402
from datagen.wind import WindModel                    # noqa: E402


# ─────────────────────────────── plant dynamics (numpy, single traj)
def _R(eta):
    ph, th, ps = eta
    cp, sp = np.cos(ph), np.sin(ph)
    ct, st = np.cos(th), np.sin(th)
    cy, sy = np.cos(ps), np.sin(ps)
    return np.array([
        [cy * ct, cy * st * sp - sy * cp, cy * st * cp + sy * sp],
        [sy * ct, sy * st * sp + sy * 0 + cy * cp, sy * st * cp - cy * sp],
        [-st, ct * sp, ct * cp]])


def _Weul(eta):
    ph, th, _ = eta
    cp, sp = np.cos(ph), np.sin(ph)
    tt, sec = np.tan(th), 1.0 / max(np.cos(th), 0.35)
    return np.array([[1, sp * tt, cp * tt],
                     [0, cp, -sp],
                     [0, sp * sec, cp * sec]])


def _plant_step(s, u, dt, m, J, g_vec, wind_acc, wn):
    p, v, eta, om = s[0:3], s[3:6], s[6:9], s[9:12]
    R = _R(eta)
    acc = g_vec + R @ np.array([0, 0, u[0]]) / m + wind_acc + wn[:3]
    om_dot = (u[1:4] - np.cross(om, J * om)) / J + wn[3:6]
    return np.concatenate([p + v * dt, v + acc * dt,
                           eta + (_Weul(eta) @ om) * dt, om + om_dot * dt])


# ─────────────────── pilot-protocol geometry (2026-07-27) ──────────────────
# Single-manoeuvre paths for the "offboard flight with pilot-like noise" set.
# The TRAINING patterns are endless periodic shapes; a human in a 6x6 m cage
# flies one traverse, one U-turn, one lap, one climbing turn and stops. These
# four reproduce that structure so the recorded observations keep the held-out
# character while the path itself reads as hand-flown.
#
# Every leg uses a raised-cosine speed profile (zero slope at both ends), so
# there is no velocity step at a corner: the v13 "waypoint" pattern banks up
# to 74 deg at its discontinuities, which no pilot ever commands.
DIAG_HALF = 3.8          # m   half-length of the diagonal traverse
DIAG_HOLD = 1.5          # s   station-keeping before the traverse starts
DIAG_TRAV = 9.0          # s   traverse (mean 0.84, peak 1.33 m/s)
UTURN_SEG = 5.0          # m   leg length of the U ("ㄷ") path
UTURN_TSEG = 5.5         # s   per leg (mean 0.91, peak 1.43 m/s)
UTURN_TCOR = 1.0         # s   dwell at each corner
WPZ_TSIDE = 5.0          # s   per side of the square lap (20 s / lap)
WPZ_HALF = 2.5           # m   half-diagonal of the square
WPZ_Z0, WPZ_ZA = 1.4, 0.6        # m   z = Z0 + ZA*sin(2 pi t / lap)
HELIX_TREV = 16.0        # s   ONE revolution (0.98 m/s tangential)
HELIX_Z0, HELIX_Z1 = 0.3, 2.5    # m   climb band (needs the widened ref clamp)
HELIX_RWOB = 0.055       # -   radius breathing amplitude (fraction of R0)
UARC_T = 16.0            # s   time to fly the rounded U end to end


UARC_H = 2.5             # m   half-size of the U ("ㄷ") path
UARC_R = 1.2             # m   corner radius -- a pilot never stops to yaw in
                         #     place, they fly THROUGH the corner on an arc,
                         #     and the heading then rotates 90 deg CONTINUOUSLY.
                         #     That rotation is what the disturbance needs: a
                         #     gust on a straight leg settles into a constant
                         #     tilt the filter model tracks, so the attitude
                         #     innovation dies (measured contrast 1.21 vs the
                         #     scripted 3.36). On the arc the relative wind
                         #     angle keeps changing and the signal survives.


def _uarc_path():
    """[(kind, ...)] segments of the rounded U, plus the total arc length."""
    h, r = UARC_H, UARC_R
    A = np.array([-h, -h, 0.0])
    segs = [("L", A, np.array([h - r, -h, 0.0])),
            ("A", np.array([h - r, -h + r, 0.0]), -0.5 * np.pi, 0.0),
            ("L", np.array([h, -h + r, 0.0]), np.array([h, h - r, 0.0])),
            ("A", np.array([h - r, h - r, 0.0]), 0.0, 0.5 * np.pi),
            ("L", np.array([h - r, h, 0.0]), np.array([-h, h, 0.0]))]
    lens = []
    for sg in segs:
        lens.append(float(np.linalg.norm(sg[2] - sg[1])) if sg[0] == "L"
                    else UARC_R * abs(sg[3] - sg[2]))
    return segs, np.asarray(lens), float(sum(lens))


_UARC_SEGS, _UARC_LEN, _UARC_TOT = _uarc_path()


def _uarc_at(sd):
    """Point and unit tangent at arc-length sd along the rounded U."""
    acc = 0.0
    for sg, ln in zip(_UARC_SEGS, _UARC_LEN):
        if sd <= acc + ln or sg is _UARC_SEGS[-1]:
            u = np.clip((sd - acc) / max(ln, 1e-9), 0.0, 1.0)
            if sg[0] == "L":
                d = sg[2] - sg[1]
                return sg[1] + d * u, d / max(np.linalg.norm(d), 1e-9)
            a = sg[2] + (sg[3] - sg[2]) * u
            c, r = sg[1], UARC_R
            p = c + np.array([r * np.cos(a), r * np.sin(a), 0.0])
            sgn = 1.0 if sg[3] > sg[2] else -1.0
            return p, np.array([-np.sin(a), np.cos(a), 0.0]) * sgn
        acc += ln
    raise RuntimeError


RECT_HX, RECT_HY = 2.20, 2.05    # m   half-sides -- NOT equal. A hand-flown
                         #     box is never square: the pilot overshoots one
                         #     axis and undershoots the other.
RECT_R = (0.72, 1.06, 0.84, 0.98)  # m  corner radii, one per corner, all
                         #     different: some turns are cut tight, some wide.
RECT_ROT = np.radians(5.0)         # rad  the whole box sits slightly skewed
                         #     w.r.t. the room axes, as a hand-flown one does.
RECT_V = 1.0             # m/s cruise speed, held CONSTANT for the whole lap.
                         #     The leg-based paths used a cosine profile that
                         #     decelerated to 0.27 m/s at the end; a vehicle
                         #     still displaced by the gust then had to null the
                         #     error at low control authority and rang -- the
                         #     attitude innovation hit 178 (68x nominal) on the
                         #     final straight. A closed lap at constant speed
                         #     never enters that state.
RECT_ZA = 0.45           # m   altitude swing of the box lap, one cycle over
                         #     the lap -- same reason as HAIR_ZA: the anchors
                         #     sit at z = 0/0/4/4, so a flat path leaves z
                         #     weakly observable and the payload step (which
                         #     is mostly a THRUST disturbance) lands exactly
                         #     on the weak axis.
RECT_TZ = 16.2           # s   that cycle's period == one lap
RECT_TR = 1.5            # s   ramp-in from hover (no ramp-out: the recording
                         #     ends while the vehicle is still cruising)


# ── hairpin: straight in, ONE wide turn, straight out ──────────────────────
# The box has four corners and closes on itself; this is the single-manoeuvre
# version the pilot set actually needs: fly in, make one big sweeping turn,
# fly out and stop. No corner is taken tightly, nothing crosses itself, and
# the outgoing leg gives the vehicle a long straight to carry whatever
# displacement the gust left it with -- which is what "keep going in the
# direction the wind pushed me" looks like.
HAIR_Y0 = -2.0           # m   inbound leg offset from centre (y)   [v19: -1.5]
HAIR_R = 2.0             # m   turn radius -- the whole point is that it is BIG
                         #     v19: 1.5 -> 2.0. The gust window is the ARC, and
                         #     at r=1.5 it lasted only 4.96 s -- too short to
                         #     hold a flat in-window N floor with clean padding
                         #     at both ends. r=2.0 stretches the arc to 6.61 s,
                         #     which is what lets win_frac shrink to (0.12,0.85)
                         #     and still leave a longer window than before.
                         #     HAIR_Y0 moves with it so the path stays centred
                         #     (y span is 2r, so +y clearance is unchanged).
HAIR_X0, HAIR_X1 = -2.75, 0.75  # m inbound leg (symmetric with the
HAIR_X2 = -2.75          # m   outbound one). After a gust the
                         #     vehicle is left ~1 m off the path and spends
                         #     3-4 s manoeuvring back; that correction is
                         #     unmodelled acceleration, so the innovation stays
                         #     up and the policy keeps N down. With a symmetric
                         #     path the recovery ran into the end of the flight
                         #     and the "N back to high, flat" phase never
                         #     existed. The outbound leg has to outlast it.
HAIR_V = 0.95            # m/s constant cruise (ramp-in only, see _rect_s)
HAIR_ZA = 0.45           # m   altitude swing, ONE cycle over the flight. A flat
                         #     hairpin sits at 1.5 m the whole time, and with the
                         #     anchors at z = 0/0/4/4 that leaves z weakly
                         #     observable: calm flight hides it, but under a
                         #     gust the z error blows up (measured: DRLA-FME
                         #     in-window 0.226 vs the scripted 0.199, while the
                         #     CALM segments already matched at 0.154 / 0.152).
                         #     The scripted set spans z 0.48-2.13 m; this puts
                         #     the pilot set at 0.95-2.05 m.
HAIR_TZ = 14.73          # s   that cycle's period == the whole trajectory
                         #     v19: 13.08 -> 14.73, tracking the longer path
                         #     (r 1.5 -> 2.0 adds pi*0.5 = 1.57 m of arc, i.e.
                         #     1.65 s at HAIR_V). This MUST follow the flight
                         #     time: the identity HAIR_TZ == 0.5*RECT_TR +
                         #     _HAIR_TOT/HAIR_V is what makes the altitude sine
                         #     complete EXACTLY one cycle over the trajectory,
                         #     so z returns to its start value with a matching
                         #     vertical rate. Leaving it at 13.08 would end the
                         #     flight mid-cycle, 0.45*sin(2pi*14.73/13.08) =
                         #     -0.32 m off the start altitude.


def _hair_path():
    y0, r = HAIR_Y0, HAIR_R
    P = lambda x, y: np.array([x, y, 0.0])
    segs = [("L", P(HAIR_X0, y0), P(HAIR_X1, y0)),
            ("A", P(HAIR_X1, y0 + r), -0.5 * np.pi, 0.5 * np.pi, r),
            ("L", P(HAIR_X1, y0 + 2 * r), P(HAIR_X2, y0 + 2 * r))]
    lens = [float(np.linalg.norm(g[2] - g[1])) if g[0] == "L"
            else g[4] * abs(g[3] - g[2]) for g in segs]
    return segs, np.asarray(lens), float(sum(lens))


_HAIR_SEGS, _HAIR_LEN, _HAIR_TOT = _hair_path()


def _hair_at(sd):
    acc = 0.0
    for g, ln in zip(_HAIR_SEGS, _HAIR_LEN):
        if sd <= acc + ln:
            u = (sd - acc) / max(ln, 1e-9)
            if g[0] == "L":
                d = g[2] - g[1]
                return g[1] + d * u, d / max(np.linalg.norm(d), 1e-9)
            a = g[2] + (g[3] - g[2]) * u
            p = g[1] + np.array([g[4] * np.cos(a), g[4] * np.sin(a), 0.0])
            return p, np.array([-np.sin(a), np.cos(a), 0.0])
        acc += ln
    d = _HAIR_SEGS[-1][2] - _HAIR_SEGS[-1][1]
    return _HAIR_SEGS[-1][2], d / max(np.linalg.norm(d), 1e-9)


def _rect_path():
    """Rounded rectangle with unequal sides, four different corner radii and a
    small skew -- the asymmetry is FIXED (same habitual sloppy box every run);
    the run-to-run variation comes from the pilot layer on top."""
    hx, hy = RECT_HX, RECT_HY
    r1, r2, r3, r4 = RECT_R
    P = lambda x, y: np.array([x, y, 0.0])
    segs = [("L", P(0.0, -hy), P(hx - r1, -hy)),
            ("A", P(hx - r1, -hy + r1), -0.5 * np.pi, 0.0, r1),
            ("L", P(hx, -hy + r1), P(hx, hy - r2)),
            ("A", P(hx - r2, hy - r2), 0.0, 0.5 * np.pi, r2),
            ("L", P(hx - r2, hy), P(-hx + r3, hy)),
            ("A", P(-hx + r3, hy - r3), 0.5 * np.pi, np.pi, r3),
            ("L", P(-hx, hy - r3), P(-hx, -hy + r4)),
            ("A", P(-hx + r4, -hy + r4), np.pi, 1.5 * np.pi, r4),
            ("L", P(-hx + r4, -hy), P(0.0, -hy))]
    lens = [float(np.linalg.norm(g[2] - g[1])) if g[0] == "L"
            else g[4] * abs(g[3] - g[2]) for g in segs]
    return segs, np.asarray(lens), float(sum(lens))


_RECT_SEGS, _RECT_LEN, _RECT_TOT = _rect_path()
_RECT_C, _RECT_S = np.cos(RECT_ROT), np.sin(RECT_ROT)


def _rect_rot(v):
    return np.array([_RECT_C * v[0] - _RECT_S * v[1],
                     _RECT_S * v[0] + _RECT_C * v[1], v[2]])


def _rect_at(sd):
    """Point and unit tangent at arc-length sd along the rounded rectangle."""
    sd = sd % _RECT_TOT
    acc = 0.0
    for g, ln in zip(_RECT_SEGS, _RECT_LEN):
        if sd <= acc + ln:
            u = (sd - acc) / max(ln, 1e-9)
            if g[0] == "L":
                d = g[2] - g[1]
                return (_rect_rot(g[1] + d * u),
                        _rect_rot(d / max(np.linalg.norm(d), 1e-9)))
            a = g[2] + (g[3] - g[2]) * u
            p = g[1] + np.array([g[4] * np.cos(a), g[4] * np.sin(a), 0.0])
            return _rect_rot(p), _rect_rot(np.array([-np.sin(a), np.cos(a), 0.0]))
        acc += ln
    d = _RECT_SEGS[-1][2] - _RECT_SEGS[-1][1]
    return _rect_rot(_RECT_SEGS[-1][2]), _rect_rot(d / max(np.linalg.norm(d), 1e-9))


def _rect_s(t, V=None):
    """Arc length travelled by time t: cosine ramp-in, then constant speed."""
    V = RECT_V if V is None else float(V)
    if t <= 0.0:
        return 0.0, 0.0
    if t < RECT_TR:
        v = V * (0.5 - 0.5 * np.cos(np.pi * t / RECT_TR))
        s = V * (0.5 * t - (RECT_TR / (2 * np.pi))
                 * np.sin(np.pi * t / RECT_TR))
        return s, v
    return V * (0.5 * RECT_TR + (t - RECT_TR)), V


def _ramp(x):
    """raised-cosine 0->1 with zero end-slopes."""
    return 0.5 - 0.5 * np.cos(np.pi * float(np.clip(x, 0.0, 1.0)))


def _dramp(x):
    """d/dx of _ramp (0 outside [0,1])."""
    return 0.0 if (x < 0.0 or x > 1.0) else 0.5 * np.pi * np.sin(np.pi * x)


def _leg(t, legs):
    """Piecewise straight legs with cosine-ramped speed and corner dwells.

    `legs` = [(p_from, p_to, t_leg, t_dwell), ...] in flight order. Returns
    (p, v, yaw); the heading is the leg direction, blended across the dwell
    into the next leg's heading -- the yaw-then-go a pilot actually flies at
    a corner, instead of an instantaneous heading jump.
    """
    L = [(np.asarray(a, float), np.asarray(b, float), tl, td)
         for (a, b, tl, td) in legs]
    hdg = [float(np.arctan2((b - a)[1], (b - a)[0])) for (a, b, _, _) in L]
    t0 = 0.0
    for i, (pa, pb, tl, td) in enumerate(L):
        if t < t0:
            return pa.copy(), np.zeros(3), hdg[0]
        if t <= t0 + tl:
            x = (t - t0) / tl
            d = pb - pa
            return pa + d * _ramp(x), d * (_dramp(x) / tl), hdg[i]
        t0 += tl
        if t <= t0 + td:
            nxt = hdg[i + 1] if i + 1 < len(hdg) else hdg[i]
            dh = (nxt - hdg[i] + np.pi) % (2 * np.pi) - np.pi   # shortest turn
            return pb.copy(), np.zeros(3), hdg[i] + dh * _ramp((t - t0) / td)
        t0 += td
    return L[-1][1].copy(), np.zeros(3), hdg[-1]


# ─────────────────────────────── reference patterns (position, velocity, yaw)
def _ref(pattern, t, c=np.array([5.0, 5.0, 1.5]), R0=2.5, w=0.36):
    # v13 GEOMETRY: R0 3.0 -> 2.5 and w 0.30 -> 0.36 (tangential speed R0*w
    # unchanged at 0.90 m/s). The commanded path now spans x,y 2.5-7.5, i.e.
    # 1.5 m of clearance to the 1-9 m anchor square instead of 1.0 m: v12
    # logged excursions up to 2.1 m of tracking error, which pushed 23 % of
    # trajectories OUTSIDE the anchor hull (x 0.28-10.07, y 0.12-10.48).
    # Vertical amplitudes are also reduced because the upper anchors moved
    # 5 m -> 3 m: the flight band must stay well BELOW the anchor plane or the
    # four anchors become near-coplanar and z-observability collapses.
    if pattern == "hover":
        return c, np.zeros(3), 0.0
    if pattern == "circle":
        p = c + np.array([R0 * np.cos(w * t), R0 * np.sin(w * t), 0])
        v = np.array([-R0 * w * np.sin(w * t), R0 * w * np.cos(w * t), 0])
        return p, v, np.arctan2(v[1], v[0])
    if pattern == "figure8":
        # figure-8 WITH altitude variation (z-sweep coupled to the lobe) so the
        # non-coplanar anchors get vertical excitation — helps velocity/attitude
        # observability under UWB-only. Planar 8 (z=0) left as "figure8_flat".
        z = 0.5 * np.sin(w * t)                          # v13: 0.8 -> 0.5
        vz = 0.5 * w * np.cos(w * t)
        p = c + np.array([R0 * np.sin(w * t), 0.5 * R0 * np.sin(2 * w * t), z])
        v = np.array([R0 * w * np.cos(w * t), R0 * w * np.cos(2 * w * t), vz])
        return p, v, np.arctan2(v[1], v[0])
    if pattern == "figure8_flat":
        p = c + np.array([R0 * np.sin(w * t), 0.5 * R0 * np.sin(2 * w * t), 0])
        v = np.array([R0 * w * np.cos(w * t), R0 * w * np.cos(2 * w * t), 0])
        return p, v, np.arctan2(v[1], v[0])
    if pattern == "helical":
        # 3D helical climb/descent: horizontal circle (excites roll/pitch via
        # centripetal tilt) + sustained vertical motion (activates z-observation
        # against the non-coplanar anchors). Observability of attitude through
        # UWB position measurements stays alive at every instant. PRIMARY.
        zc = 1.4 + 0.6 * np.sin(0.18 * w * t)           # v13: 1.5+1.0 -> 1.4+0.6
        vz = 0.6 * 0.18 * w * np.cos(0.18 * w * t)
        p = c + np.array([R0 * np.cos(w * t), R0 * np.sin(w * t), zc - c[2]])
        v = np.array([-R0 * w * np.sin(w * t), R0 * w * np.cos(w * t), vz])
        return p, v, np.arctan2(v[1], v[0])
    if pattern == "figure8_3d":
        # inclined figure-8: lateral 8 + coupled altitude oscillation. Frequent
        # heading reversals give rich attitude excitation; the tilted plane
        # keeps z varying against non-coplanar anchors. SECONDARY.
        z = 0.5 * np.sin(w * t)                          # v13: 0.8 -> 0.5
        vz = 0.5 * w * np.cos(w * t)
        p = c + np.array([R0 * np.sin(w * t), 0.5 * R0 * np.sin(2 * w * t), z])
        v = np.array([R0 * w * np.cos(w * t), R0 * w * np.cos(2 * w * t), vz])
        return p, v, np.arctan2(v[1], v[0])
    if pattern == "waypoint":
        wps = c + np.array([[-2.5, -2.5, 0], [2.5, -2.5, 0],
                            [2.5, 2.5, 0], [-2.5, 2.5, 0]])   # v13: ±3 -> ±2.5
        seg, per = 5.0, 20.0                                  # 5 m / 5 s = 1.0 m/s
        tm = t % per
        i = int(tm // seg)
        f = (tm % seg) / seg
        a, b = wps[i], wps[(i + 1) % 4]
        return a + (b - a) * f, (b - a) / seg, np.arctan2((b - a)[1], (b - a)[0])
    # ── pilot-protocol patterns (single manoeuvre, see the constants above) ──
    if pattern == "diag_line":
        # ONE straight diagonal traverse across the cage; the wind window is
        # placed mid-traverse, so the gust hits with the vehicle in steady
        # translation and the recovery is not confounded by a turn.
        u = np.array([1.0, 1.0, 0.0]) / np.sqrt(2.0)
        x = (t - DIAG_HOLD) / DIAG_TRAV
        p = c + u * (DIAG_HALF * (2.0 * _ramp(x) - 1.0))
        v = u * (2.0 * DIAG_HALF * _dramp(x) / DIAG_TRAV)
        return p, v, float(np.arctan2(u[1], u[0]))
    if pattern == "uturn":
        # "ㄷ" path: out (+x), across (+y), back (-x). The wind window covers
        # the SECOND leg, so the disturbance arrives just after a 90 deg turn.
        h = 0.5 * UTURN_SEG
        A = c + np.array([-h, -h, 0.0])
        B = c + np.array([+h, -h, 0.0])
        C = c + np.array([+h, +h, 0.0])
        D = c + np.array([-h, +h, 0.0])
        return _leg(t, [(A, B, UTURN_TSEG, UTURN_TCOR),
                        (B, C, UTURN_TSEG, UTURN_TCOR),
                        (C, D, UTURN_TSEG, 0.0)])
    if pattern == "waypoint_z":
        # square lap with a gentle climb/descent superposed: the payload step
        # needs vertical excitation to be observable, and the v13 "waypoint"
        # has none (z is dead flat there).
        h = WPZ_HALF
        wps = [c + np.array([-h, -h, 0.0]), c + np.array([+h, -h, 0.0]),
               c + np.array([+h, +h, 0.0]), c + np.array([-h, +h, 0.0])]
        legs = [(wps[i], wps[(i + 1) % 4], WPZ_TSIDE, 0.0) for i in range(4)]
        p, v, yaw = _leg(t % (4 * WPZ_TSIDE), legs)
        lap = 4 * WPZ_TSIDE
        p[2] = WPZ_Z0 + WPZ_ZA * np.sin(2 * np.pi * t / lap)
        v[2] = WPZ_ZA * (2 * np.pi / lap) * np.cos(2 * np.pi * t / lap)
        return p, v, yaw
    if pattern == "hairpin":
        sd, sp = _rect_s(t, HAIR_V)      # same profile, own cruise speed
        p0, tg = _hair_at(sd)
        wz = 2 * np.pi / HAIR_TZ
        p = c + p0
        p[2] = c[2] + HAIR_ZA * np.sin(wz * t)
        v = tg * sp
        v[2] = HAIR_ZA * wz * np.cos(wz * t)
        return p, v, float(np.arctan2(tg[1], tg[0]))
    if pattern == "rect":
        # ONE lap of a rounded rectangle at constant speed -- the natural
        # "fly the box" pattern, and the closed relative of the v17 waypoint
        # row that the policy already handles well (attitude contrast 3.36).
        sd, sp = _rect_s(t)
        p0, tg = _rect_at(sd)
        wz = 2 * np.pi / RECT_TZ
        p = c + p0
        p[2] = c[2] + RECT_ZA * np.sin(wz * t)
        v = tg * sp
        v[2] = RECT_ZA * wz * np.cos(wz * t)
        return p, v, float(np.arctan2(tg[1], tg[0]))
    if pattern == "uturn_arc":
        # the "ㄷ" path with ROUNDED corners, traversed with a cosine speed
        # profile (accelerate out, decelerate in) -- what a stick pilot flies.
        T = UARC_T
        x = t / T
        sd = _UARC_TOT * _ramp(x)
        p0, tg = _uarc_at(sd)
        sp = _UARC_TOT * _dramp(x) / T
        return c + p0, tg * sp, float(np.arctan2(tg[1], tg[0]))
    if pattern == "helix_once":
        # ONE revolution while climbing HELIX_Z0 -> HELIX_Z1. The z sweep is
        # cosine-ramped so the climb starts and ends at zero vertical rate.
        th = 2 * np.pi * float(np.clip(t / HELIX_TREV, 0.0, 1.0))
        om = (2 * np.pi / HELIX_TREV) if 0.0 <= t <= HELIX_TREV else 0.0
        dz = HELIX_Z1 - HELIX_Z0
        x = t / HELIX_TREV
        # A hand-flown circle is never round: the radius breathes. Two
        # incommensurate slow terms give an organic, NON-repeating wobble while
        # _ref stays stateless/deterministic (the pilot layer on top adds the
        # short-term deviation; this is the long-term "I drifted wide on the
        # far side" that a stick pilot always produces).
        rw = R0 * (1.0 + HELIX_RWOB * (np.sin(2.31 * th + 0.7)
                                       + 0.6 * np.sin(3.77 * th + 2.1)))
        drw = R0 * HELIX_RWOB * om * (2.31 * np.cos(2.31 * th + 0.7)
                                      + 0.6 * 3.77 * np.cos(3.77 * th + 2.1))
        p = np.array([c[0] + rw * np.cos(th), c[1] + rw * np.sin(th),
                      HELIX_Z0 + dz * _ramp(x)])
        v = np.array([drw * np.cos(th) - rw * om * np.sin(th),
                      drw * np.sin(th) + rw * om * np.cos(th),
                      dz * _dramp(x) / HELIX_TREV])
        return p, v, float(np.arctan2(v[1], v[0]) if om else 0.0)
    # aggressive: fast fig-8 + altitude bob
    wa = 1.1
    p = c + np.array([R0 * np.sin(wa * t), 0.5 * R0 * np.sin(2 * wa * t),
                      0.35 * np.sin(0.8 * t)])                # v13: 0.5 -> 0.35
    v = np.array([R0 * wa * np.cos(wa * t), R0 * wa * np.cos(2 * wa * t),
                  0.4 * np.cos(0.8 * t)])
    return p, v, np.arctan2(v[1], v[0])


def _cm_gain(t, dyn_intervals, ramp=0.4):
    """smooth attitude-activity gain g(t)∈[0,1]: 1 inside a dynamic segment
    (cosine-ramped at both ends so position/attitude stay continuous), 0 in calm."""
    for (a, b) in dyn_intervals:
        if a <= t <= b:
            up = 0.5 - 0.5 * np.cos(np.pi * min((t - a) / ramp, 1.0))
            dn = 0.5 - 0.5 * np.cos(np.pi * min((b - t) / ramp, 1.0))
            return min(up, dn)
    return 0.0


def _cm_ref(t, gain, c=np.array([5.0, 5.0, 1.5]), R0=3.0, w=0.30):
    """calm = hover at c; dynamic = fast figure-8 + altitude bob, amplitude
    scaled by `gain` → attitude activity turns on/off with the regime."""
    osc = np.array([R0 * np.sin(w * t), 0.5 * R0 * np.sin(2 * w * t),
                    0.4 * np.sin(0.8 * t)])
    vosc = np.array([R0 * w * np.cos(w * t), R0 * w * np.cos(2 * w * t),
                     0.4 * 0.8 * np.cos(0.8 * t)])
    p = c + gain * osc
    v = gain * vosc
    return p, v, float(np.arctan2(v[1], v[0])) if gain > 1e-3 else 0.0


# ─────────────────────────────── PD controller (nominal mass — no integrator)
def _controller(s, p_ref, v_ref, yaw_ref, m_nom, J, g):
    p, v, eta, om = s[0:3], s[3:6], s[6:9], s[9:12]
    kp, kd = 4.0, 3.2
    a_des = kp * (p_ref - p) + kd * (v_ref - v)
    a_des = np.clip(a_des, -6, 6)
    f_w = m_nom * (a_des + np.array([0, 0, g]))                 # desired world force
    fz = max(f_w[2], 0.2 * m_nom * g)
    T = np.linalg.norm(f_w)
    cy, sy = np.cos(yaw_ref), np.sin(yaw_ref)
    # small-angle attitude from desired lateral force
    th_des = np.clip((cy * f_w[0] + sy * f_w[1]) / fz, -0.45, 0.45)
    ph_des = np.clip((sy * f_w[0] - cy * f_w[1]) / fz, -0.45, 0.45)
    eta_des = np.array([ph_des, th_des, yaw_ref])
    e = eta_des - eta
    e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
    kp_a, kd_a = 22.0, 6.0
    tau = J * (kp_a * e - kd_a * om) + np.cross(om, J * om)
    tau = np.clip(tau, -1.2, 1.2)
    return np.array([np.clip(T, 0, 3.0 * m_nom * g), *tau])


# ─────────────────────────────── trajectory rollout
def generate_traj(cfg: Config, scenario: dict, rng: np.random.Generator):
    dt, sub = cfg.dt, 4
    dti = dt / sub
    T = int(scenario["duration_s"] / dt)
    J = np.array([cfg.Ixx, cfg.Iyy, cfg.Izz])
    g_vec = np.array([0, 0, -cfg.g])
    # ambient breeze must be present in EVERY scenario (nominal / payload / wind),
    # including the calm segments of the disturbance scenarios. The Isaac path
    # (run_datagen) passes turb_intensity=ambient_turb_std; synth previously did
    # NOT, so synth trajectories had a dead-calm background (turb_intensity
    # defaults to 0) — a mismatch with Isaac. Read the planned/logged ambient
    # from the scenario when present, else the config default.
    _amb = float(scenario.get("ambient_turb_std",
                              getattr(cfg, "ambient_turb_std", 0.0)))
    wind = WindModel(scenario, seed=scenario["seed"],
                     turb_intensity=_amb,
                     turb_bw=getattr(cfg, "ambient_turb_bw", 2.0))

    if scenario.get("type") == "tag_commonmode":
        p0 = np.array([5.0, 5.0, 1.5])                       # calm hover start
    else:
        p0, _, _ = _ref(scenario["pattern"], 0.0)
    s = np.zeros(12)
    s[0:3] = p0 + rng.normal(0, 0.05, 3)
    m_nom = cfg.mass_nominal

    t_arr = np.zeros(T)
    u_arr = np.zeros((T, 4))
    gt = np.zeros((T, 12))
    mt = np.zeros(T)
    wv = np.zeros((T, 3))

    mass_onset_k = None
    if scenario.get("mass"):
        mass_onset_k = int(scenario["mass"]["onset_s"] / dt)
    cm_dyn = [(seg["start_s"], seg["start_s"] + seg["duration_s"])
              for seg in scenario.get("cm_regime", []) if seg.get("mode") == "dynamic"]
    is_cm = scenario.get("type") == "tag_commonmode"

    for k in range(T):
        t = k * dt
        m_true = m_nom
        if scenario.get("mass"):
            _mm = scenario["mass"]
            # WINDOWED payload (bug fix): release the mass at onset+duration, as
            # the Isaac datagen does (run_datagen RELEASES via set_masses). The
            # old `t >= onset` kept the payload attached to the end of the traj,
            # so the post-window recovery the finite-memory structure is meant to
            # exploit never happened in synth.
            _end = _mm["onset_s"] + _mm.get("duration_s", 1e9)
            if _mm["onset_s"] <= t <= _end:
                m_true = m_nom * (1.0 + _mm["delta"])
        w_vel, w_force = wind.get(t, dt)
        wind_acc = w_force / m_true

        if is_cm:
            p_ref, v_ref, yaw_ref = _cm_ref(t, _cm_gain(t, cm_dyn))
        else:
            p_ref, v_ref, yaw_ref = _ref(scenario["pattern"], t)
        u = _controller(s, p_ref, v_ref, yaw_ref, m_nom, J, cfg.g)

        # turbulence burst: boost the TRUE process-noise σ during the interval
        # (the filters keep believing nominal q0 → fixed-Q KF lags).
        q_boost = 1.0
        for tb in scenario.get("turbulence", []):
            if tb["start_s"] <= t <= tb["start_s"] + tb["duration_s"]:
                q_boost = max(q_boost, tb["boost"])
        acc_std = cfg.proc_acc_std * q_boost
        gyro_std = cfg.proc_gyro_std * q_boost

        # payload-coupling instant: inject a velocity impulse (z-sink + lateral),
        # exactly the UIFM-SLAC Scenario-2 signature (sudden CoG change).
        if mass_onset_k is not None and k == mass_onset_k:
            mm = scenario["mass"]
            s[5] -= mm.get("impulse_z", 0.0)                      # downward z velocity
            ang = mm.get("impulse_dir", 0.0)
            s[3] += mm.get("impulse_xy", 0.0) * np.cos(ang)       # lateral x
            s[4] += mm.get("impulse_xy", 0.0) * np.sin(ang)       # lateral y

        # log BEFORE stepping: (gt_k, u_k) with u_k acting k -> k+1
        t_arr[k], u_arr[k], gt[k], mt[k], wv[k] = t, u, s, m_true, w_vel

        for _ in range(sub):
            wn = np.concatenate([rng.normal(0, acc_std, 3),
                                 rng.normal(0, gyro_std, 3)])
            s = _plant_step(s, u, dti, m_true, J, g_vec, wind_acc, wn)
        s[6:8] = np.clip(s[6:8], -1.1, 1.1)

    return dict(t=t_arr, u=u_arr, gt=gt, m_true=mt, wind=wv)


def generate_dataset(cfg: Config, out_root=None, n_train=None, n_heldout=None,
                     verbose=True):
    out_root = out_root or cfg.data_dir
    n_train = n_train if n_train is not None else cfg.n_train_traj
    n_heldout = n_heldout if n_heldout is not None else cfg.n_heldout_traj
    rng = np.random.default_rng(cfg.seed)
    consts = dict(mass_nominal=cfg.mass_nominal, g=cfg.g, dt=cfg.dt,
                  Ixx=cfg.Ixx, Iyy=cfg.Iyy, Izz=cfg.Izz,
                  anchors=[list(a) for a in cfg.anchors], source="synthetic_tier0")
    for split, n, ho in (("train", n_train, False), ("heldout", n_heldout, True)):
        d = os.path.join(out_root, split)
        os.makedirs(d, exist_ok=True)
        for i in range(n):
            # heldout_idx / train_idx MUST be passed (bug fix): otherwise the
            # heldout split ignores cfg.heldout_plan (random draw instead of the
            # deterministic 3x3 paper set) and the train split skips the pattern
            # round-robin quota. The Isaac commander passes both — synth matches.
            sc = sample_scenario(cfg, rng, heldout=ho,
                                 heldout_idx=(i if ho else None),
                                 train_idx=(None if ho else i))
            arrs = generate_traj(cfg, sc, np.random.default_rng(sc["seed"]))
            np.savez_compressed(os.path.join(d, f"traj_{i:04d}.npz"),
                                **{k: v.astype(np.float32) for k, v in arrs.items()})
            with open(os.path.join(d, f"meta_{i:04d}.json"), "w") as f:
                json.dump({"scenario": sc, "consts": consts}, f, indent=1)
            if verbose and (i + 1) % 20 == 0:
                print(f"[synth] {split} {i + 1}/{n}")
    if verbose:
        print(f"[synth] done → {out_root}/train, {out_root}/heldout")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data")
    ap.add_argument("--n_train", type=int, default=None)
    ap.add_argument("--n_heldout", type=int, default=None)
    args = ap.parse_args()
    c = Config()
    generate_dataset(c, args.out, args.n_train, args.n_heldout)
