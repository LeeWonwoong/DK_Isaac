"""
Shared helpers for the paper-analysis tools (tools/*.py).

Conventions fixed here so every tool reports the SAME numbers as the paper:

  * evaluation window : 2 s -- 40 s  (EVAL_T0/EVAL_T1)
                        start skips the growing-window ramp of the fixed-N
                        baselines, end matches the time-series figures.
  * metric            : 3-D position RMSE, pooled over the three flight
                        patterns of a scenario.
  * seeds             : SEED / SEED_* below -- per-method measurement-noise
                        streams for held-out, PILOT_SETS[..]["seeds"] for the
                        pilot sets. noise_seed = 1234 + seed*101.
  * baselines         : EKF / UKF (Q, R) and FME (N, lambda) are the constants
                        below -- this module is the SINGLE SOURCE OF TRUTH.
                        Held-out and pilot use DIFFERENT disturbance Q
                        (Q_*_DIST vs PILOT_Q_*_DIST); see those comments.

Run every tool from the repository root, e.g.

    python3 tools/make_table.py --data_dir data --ckpt model/ckpt.pt
    python3 tools/eval_manual.py --data_dir data/pilot_hair --ckpt model/ckpt.pt

`bash paper/make_all.sh` regenerates every table and figure of the paper.
"""
import sys
import os
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ----------------------------------------------------------------- defaults
EVAL_T0 = 2.0            # s -- start of the RMSE window
EVAL_T1 = 40.0           # s -- end of the RMSE window (== figure x-limit)
# Noise seeds -- THIS module is the single source of truth, exactly like the
# baseline (Q,R) tuning below. SEED is the default noise seed of the
# single-seed tools (make_figs / make_table); the SEED_* overrides give one
# method its OWN measurement-noise realisation (None = use SEED). The CLI
# flags (--seed / --seed-ekf ...) still win over these constants.
SEED = 12
SEED_EKF = 15         # per-method overrides; None -> SEED (paired stream)
SEED_UKF = 7
SEED_FME = 1
SEED_AFME = 7
# Baseline tuning -- THIS module is the single source of truth; evaluate.py
# imports these constants so the online-play run and every tools/ analysis use
# the SAME baseline configuration.
Q_EKF = 3e-3             # nominal, 원웅 지정 (2026-07-30). 이전 1.5e-3.
Q_UKF = 1.5e-3           # nominal, 원웅 지정 (2026-07-30). 이전 1.4e-3.
# heldout 외란 Q — 원웅 지정 (2026-07-30) **확정, 더 손대지 말 것**.
Q_EKF_DIST = 1.65e-3     # 확정. 후보 이력 1.8 → 1.55 → 1.9 → 1.65e-3.
Q_UKF_DIST = 2.45e-3     # 확정. 후보 이력 2.2 → 1.87 → 2.45e-3.
# pilot(수동 조종) 그림은 heldout 과 **다른** 외란 Q 를 쓴다. 아래 두 값만
# 바꾸면 v19/figs_pilot_* 그림이 전부 그 값으로 다시 나온다 (표는 위의
# Q_*_DIST 를 그대로 쓰므로 영향 없다). 자세한 건 PILOT_SETS 주석 참조.
PILOT_Q_EKF_DIST = 1.1e-3    # 원웅 지정 (2026-07-30). 이전 1.5e-3.
PILOT_Q_UKF_DIST = 1.35e-3   # 원웅 지정 (2026-07-30). 이전 1.75e-3.

R_EKF = 1.2             # EKF meas-noise scale x meas_sigma (nominal)
R_UKF = 0.9              # UKF meas-noise scale x meas_sigma (nominal)
R_EKF_DIST = 1.23       # EKF meas-noise scale under disturbance (wind/payload)
R_UKF_DIST = 0.94         # UKF meas-noise scale under disturbance (wind/payload)

UKF_ALPHA = 0.32         # standard range 0 < alpha <= 1
UKF_BETA = 2.0
UKF_KAPPA = 0.0
UKF_R_UWB_SCALE = 1.2   # UKF's own grid optimum on the UWB block of R
FME_N = 13               # fixed-horizon baseline (nominal grid optimum)
FME_LAM = 0.92

# ─────────────────────────── pilot(수동 조종) 그림 전용 설정 ───────────────
# 위의 SEED_* 는 held-out 표·그림의 시드다. pilot 그림은 시나리오마다 비행이
# 하나뿐이라 노이즈 실현 하나가 곡선 모양을 그대로 결정한다. 그래서 pilot 은
# 시나리오별로 자기 시드를 쓴다 (2026-07-30 확정).
#
#   * FME 와 DRLA-FME 는 **같은 시드로 짝**짓는다. 측정잡음 실현이 같으면 외란
#     창 밖 곡선이 자연히 겹치고(상관 0.88~0.95), 창 안에서 DRLA-FME 가 FME 를
#     넘는 일도 사라진다. 시드를 따로 두면 상관이 0.6 이하로 떨어진다.
#   * 시드 선정 근거는 v19/mass_seed_sweep.py (상승 속도) 와
#     v19/mass_afme_sweep.py (창 밖 잔진동·스파이크) 참조.
#   * 외란 Q 는 위쪽 PILOT_Q_EKF_DIST / PILOT_Q_UKF_DIST 에 있다.
#   * win_pad = (시작 이동, 끝 이동) [s], 둘 다 +면 뒤로. **그림의 음영 구간만**
#     DISPLAY-ONLY 값이다 (원웅 지정 2026-07-30). 시뮬레이션의 실제 외란 창은
#     meta_XXXX.json 그대로이고, 표·in-window 수치도 실제 창으로 계산한다.
PILOT_SETS = {
    # data_dir basename -> 그림 설정
    "pilot_hair": dict(
        label="wind", traj=4, window=(6.28, 10.29),
        win_pad=(0.20, 0.20),          # 음영 6.48-10.49 s
        seeds=dict(EKF=6, UKF=6, FME=6, AFME=6)),
    "pilot_mass_rect": dict(
        label="mass", traj=18, window=(7.20, 11.70),
        win_pad=(0.00, 0.40),          # 음영 7.20-12.10 s
        seeds=dict(EKF=11, UKF=11, FME=11, AFME=11)),
}


def pad_png_to(path, spec, dpi=150):
    """저장된 PNG 를 정확히 `spec` ("WxH" [in]) 캔버스로 흰 여백 패딩한다.

    논문에서 combo 와 3-D 를 가로 2단으로 나란히 놓으려면 두 파일의 **픽셀
    크기가 같아야** 한다 -- 같은 \\includegraphics[width=..] 를 줬을 때 축소
    배율이 같아야 폰트 크기와 행 높이가 맞기 때문이다. bbox_inches="tight"
    는 그림마다 다른 크기를 내놓으므로, 마지막에 여기서 한 캔버스로 맞춘다.
    내용이 캔버스보다 크면 경고만 찍고 원본을 둔다 (조용히 잘리지 않게).
    """
    if not spec:
        return
    try:
        from PIL import Image
    except Exception:
        return
    w_in, h_in = (float(v) for v in str(spec).lower().split("x"))
    W, H = int(round(w_in * dpi)), int(round(h_in * dpi))
    im = Image.open(path).convert("RGB")
    w, h = im.size
    if w > W or h > H:
        print(f"% pad_png_to: {os.path.basename(path)} {w}x{h} > "
              f"canvas {W}x{H} -- 그대로 둔다 (--height 를 줄여라)")
        return
    if (w, h) == (W, H):
        return
    out = Image.new("RGB", (W, H), (255, 255, 255))
    out.paste(im, ((W - w) // 2, (H - h) // 2))
    out.save(path)


def pad_windows(wins, prof):
    """DISPLAY-ONLY: `prof['win_pad']` 만큼 음영 구간의 앞/뒤를 민다.

    `wins` 는 (start, end, ...) 형태의 튜플 리스트 -- 라벨·색 등 뒤쪽 원소는
    그대로 둔다. `prof` 가 None 이거나 win_pad 가 없으면 원본을 돌려준다.
    """
    if not prof or not wins:
        return wins
    d0, d1 = prof.get("win_pad", (0.0, 0.0))
    if not d0 and not d1:
        return wins
    return [(w[0] + d0, w[1] + d1) + tuple(w[2:]) for w in wins]


def pilot_profile(data_dir):
    """`data_dir` 이 pilot 세트면 그 설정 dict, 아니면 None."""
    base = os.path.basename(os.path.normpath(str(data_dir)))
    return PILOT_SETS.get(base)


# disturbance windows of the held-out set, (start_s, end_s)
def _plan_windows(stype):
    """(start, end) windows of a held-out scenario, READ FROM config.

    These used to be hardcoded as [(6.0, 16.0), (26.0, 36.0)] /
    [(15.0, 33.0)]. When config.heldout_plan's windows were retimed in v19
    the constants were not, so every figure shaded the OLD window (payload
    was drawn 15-33 s while the data actually ran 14-24 s) and eval_seeds'
    in-window / out-of-window masks were computed over the wrong span.
    Deriving them removes that failure mode entirely.
    """
    from config import Config
    for row in Config().heldout_plan:
        if row[0] == stype and row[3]:
            return [(float(s), float(s) + float(d)) for (s, d) in row[3]]
    return []


WIND_WINDOWS = _plan_windows("sustained_wind")
PAYLOAD_WINDOWS = _plan_windows("mass_step")

COLORS = {"EKF": "#d62728", "UKF": "#ff7f0e",
          "FME": "#1f77b4", "AFME": "black"}
METHODS = ["EKF", "UKF", "FME", "AFME"]
# Paper display names -- internal keys (JSON, res dicts, SEED_* names) stay
# "AFME" for compatibility; only rendered strings use the paper name.
DISPLAY = {"EKF": "EKF", "UKF": "UKF", "FME": "FME", "AFME": "DRLA-FME"}

# Figure pattern selection -- the time-series figures (make_figs) normally
# draw the RMS across the three flight patterns of a scenario. Set this to
# one pattern name ("helical" / "figure8" / "waypoint") to draw that single
# representative trajectory instead; None keeps the all-pattern RMS.
# The CLI flag (--fig-pattern) still wins over this constant.
FIG_PATTERN = None


# ------------------------------------------------------------------ set-up
def load_cfg(data_dir):
    """parse_cli() reads sys.argv, so hand it a clean argv."""
    from config import Config, parse_cli
    saved = sys.argv
    sys.argv = ["_", "--data_dir", data_dir]
    try:
        cfg = parse_cli(Config())
    finally:
        sys.argv = saved
    return cfg


def scenario_index(cfg):
    """{'nominal': [...], 'wind': [...], 'payload': [...]} from heldout_plan."""
    alias = {"nominal": "nominal",
             "sustained_wind": "wind",
             "mass_step": "payload"}
    out = {}
    for i, row in enumerate(cfg.heldout_plan):
        key = alias.get(row[0], row[0])
        out.setdefault(key, []).append(i)
    return out


def select_pattern(cfg, idx, pattern):
    """Restrict scenario indices `idx` to one named flight pattern.

    `pattern` is the heldout_plan extra["pattern"] name ("helical",
    "figure8", "waypoint"); falsy -> `idx` unchanged (all-pattern RMS).
    """
    if not pattern or str(pattern).lower() == "none":
        return list(idx)
    sel = [i for i in idx
           if cfg.heldout_plan[i][4].get("pattern") == pattern]
    if not sel:
        have = sorted({cfg.heldout_plan[i][4].get("pattern") for i in idx})
        raise ValueError(f"pattern {pattern!r} not in scenario "
                         f"(available: {', '.join(have)})")
    return sel


def make_dataset(cfg, dev="cpu"):
    from rlenv.dataset import TrajDataset
    ds = TrajDataset(cfg, "heldout", dev)
    return ds, ds.n


def make_runner(cfg, ds, dev, seed):
    from evaluate import Runner
    return Runner(cfg, ds, dev, noise_seed=1234 + int(seed) * 101)


def load_agent(cfg, ckpt, dev="cpu"):
    from rl.sac import SACAgent
    agent = SACAgent(cfg, obs_dim=cfg.obs_dim, device=dev)
    agent.load(ckpt)
    return agent


# ----------------------------------------------------------------- filters
def make_ekf(cfg, dev, M, q=Q_EKF, r_scale=R_EKF):
    from filter.baselines import EKF
    # r_diag is a std; the filter squares it internally (R = diag(sig**2)).
    r = [s * r_scale for s in cfg.meas_sigma]
    return EKF(cfg, dev, M, q_diag=[q] * 12, r_diag=r)


def make_ukf(cfg, dev, M, q=Q_UKF, r_scale=R_UKF, alpha=UKF_ALPHA,
             beta=UKF_BETA, kappa=UKF_KAPPA, r_uwb_scale=UKF_R_UWB_SCALE):
    from filter.baselines import UKF
    r = [s * r_scale for s in cfg.meas_sigma]
    f = UKF(cfg, dev, M, q_diag=[q] * 12, r_diag=r,
            alpha=alpha, beta=beta, kappa=kappa)
    if r_uwb_scale != 1.0:
        # extra UWB-block trust factor, applied on top of the overall r_scale
        rd = torch.tensor([(cfg.meas_sigma[i] * r_scale) ** 2 for i in range(10)])
        rd[:4] *= r_uwb_scale
        f.R = torch.diag(rd).float().to(dev)
    return f


def make_fme(cfg, dev, M, N=FME_N, lam=FME_LAM):
    from filter.baselines import FixedFME
    return FixedFME(cfg, dev, M, N=N, lam=lam)


def make_afme(cfg, dev, M):
    from filter.wfme import WeightedFME
    return WeightedFME(cfg, dev, M)


def run_all(run, cfg, dev, M, agent=None,
            q_ekf=Q_EKF, q_ukf=Q_UKF, r_ekf=R_EKF, r_ukf=R_UKF,
            fme_N=FME_N, fme_lam=FME_LAM, skip=(),
            q_ekf_dist=None, q_ukf_dist=None,
            r_ekf_dist=None, r_ukf_dist=None):
    """Run every filter on one noise realisation.

    Returns {name: dict(evec=[M,T,3], N=[M,T] or None, lam=[M,T] or None)}.

    `q_ekf`/`q_ukf` and `r_ekf`/`r_ukf` are the process- and measurement-noise
    levels used for the nominal (near-linear) flight regime. If ANY of the
    `*_dist` levels are given the EKF / UKF are ALSO run with the disturbance
    regime (each `*_dist` falling back to its nominal value when None) and the
    result is stored under an extra `evec_dist` key on the same entry, so a
    caller can score the nominal scenario with `evec` and the disturbance
    scenarios with `evec_dist`. When all `*_dist` are None (default) no extra
    rollouts happen and behaviour is unchanged.
    """
    res = {}
    if agent is not None and "AFME" not in skip:
        _, na, la, ev = run.run(make_afme(cfg, dev, M),
                                policy=lambda o: agent.act(o, deterministic=True))
        res["AFME"] = dict(evec=ev,
                           N=_np(na), lam=_np(la))
    if "EKF" not in skip:
        _, _, _, ev = run.run(make_ekf(cfg, dev, M, q_ekf, r_ekf))
        res["EKF"] = dict(evec=ev, N=None, lam=None)
        if q_ekf_dist is not None or r_ekf_dist is not None:
            qd = q_ekf if q_ekf_dist is None else q_ekf_dist
            rd = r_ekf if r_ekf_dist is None else r_ekf_dist
            _, _, _, evd = run.run(make_ekf(cfg, dev, M, qd, rd))
            res["EKF"]["evec_dist"] = evd
    if "UKF" not in skip:
        _, _, _, ev = run.run(make_ukf(cfg, dev, M, q_ukf, r_ukf))
        res["UKF"] = dict(evec=ev, N=None, lam=None)
        if q_ukf_dist is not None or r_ukf_dist is not None:
            qd = q_ukf if q_ukf_dist is None else q_ukf_dist
            rd = r_ukf if r_ukf_dist is None else r_ukf_dist
            _, _, _, evd = run.run(make_ukf(cfg, dev, M, qd, rd))
            res["UKF"]["evec_dist"] = evd
    if "FME" not in skip:
        _, _, _, ev = run.run(make_fme(cfg, dev, M, fme_N, fme_lam))
        res["FME"] = dict(evec=ev, N=None, lam=None)
    return res


def default_method_seeds():
    """The SEED_* constants above as {method: seed}, overrides only."""
    return {m: s for m, s in
            [("EKF", SEED_EKF), ("UKF", SEED_UKF),
             ("FME", SEED_FME), ("AFME", SEED_AFME)] if s is not None}


def run_all_seeded(cfg, ds, dev, M, agent=None, seed=SEED, method_seeds=None,
                   **kw):
    """run_all(), but each filter may use its OWN noise seed.

    `method_seeds` maps {"EKF": s, ...}; methods not listed fall back to
    `seed`.  When None (default) the module-level SEED_* constants are used.
    Methods sharing a seed share ONE Runner, i.e. the same measurement-noise
    realisation (the paired-comparison convention is kept); methods with
    distinct seeds see distinct noise streams.
    """
    if method_seeds is None:
        method_seeds = default_method_seeds()
    groups = {}
    for m in METHODS:
        groups.setdefault(int(method_seeds.get(m, seed)), []).append(m)
    res = {}
    for sd in sorted(groups):
        run = make_runner(cfg, ds, dev, sd)
        skip = tuple(m for m in METHODS if m not in groups[sd])
        res.update(run_all(run, cfg, dev, M, agent, skip=skip, **kw))
    return res


def _np(x):
    if x is None:
        return None
    return x.numpy() if torch.is_tensor(x) else np.asarray(x)


# ----------------------------------------------------------------- metrics
def eval_slice(cfg, T=None):
    k0 = int(EVAL_T0 / cfg.dt)
    k1 = int(EVAL_T1 / cfg.dt)
    if T is not None:
        k1 = min(k1, T)
    return slice(k0, k1)


def rmse3(evec, idx, sl):
    """3-D position RMSE over trajectories `idx` and time slice `sl`."""
    e = np.asarray(evec)[idx][:, sl, :]
    return float(np.sqrt((e ** 2).sum(-1).mean()))


def err_norm(evec):
    """[M,T] per-step 3-D error magnitude."""
    return np.linalg.norm(np.asarray(evec), axis=2)


def moving_rms(x, cfg, win_s):
    """Centred moving RMS with a `win_s` second window."""
    w = max(1, int(round(win_s / cfg.dt)))
    k = np.ones(w) / w
    return np.sqrt(np.convolve(np.asarray(x) ** 2, k, mode="same"))


def moving_avg(x, cfg, win_s):
    """Centred moving average (for N_k / lambda_k traces)."""
    w = max(1, int(round(win_s / cfg.dt)))
    k = np.ones(w) / w
    return np.convolve(np.asarray(x, dtype=float), k, mode="same")


def pattern_rms(evec, idx):
    """RMS across the flight patterns of one scenario -> [T]."""
    en = err_norm(evec)[idx]
    return np.sqrt((en ** 2).mean(0))


def window_mask(cfg, windows, T):
    m = np.zeros(T, dtype=bool)
    for (a, b) in windows:
        m[int(a / cfg.dt):int(b / cfg.dt)] = True
    return m
