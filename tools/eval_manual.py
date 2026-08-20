#!/usr/bin/env python3
"""
Evaluate EKF / UKF / FME / AFME on MANUAL (pilot-in-the-loop) trajectories.

Unlike tools/eval_seeds.py this does NOT group by cfg.heldout_plan (manual
flights are free-form); each trajectory is reported individually using the
windows stored in its own meta_XXXX.json, with the same constants and the
same 2-40 s window as the paper (tools/_common.py).

All filters are causal, so post-processing the recorded stream is bit-exact
equivalent to running them online during the flight.

  python3 tools/eval_manual.py --data_dir data_manual \
      --ckpt results/v12_50k/ckpt.pt --seed 13 --outdir figures_manual
"""
import argparse
import glob
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from _common import (load_cfg, make_dataset, make_runner, load_agent, run_all,
                     run_all_seeded, default_method_seeds,
                     eval_slice, rmse3, err_norm, moving_rms, moving_avg,
                     COLORS, DISPLAY, METHODS, EVAL_T0, EVAL_T1, Q_EKF, Q_UKF,
                     Q_EKF_DIST, Q_UKF_DIST, R_EKF, R_UKF,
                     R_EKF_DIST, R_UKF_DIST, FME_N, FME_LAM,
                     pilot_profile, pad_windows, pad_png_to,
                     PILOT_Q_EKF_DIST, PILOT_Q_UKF_DIST)
# the combo figure is the SAME object as make_figs' fig_combo3, so it reuses
# that module's band-label headroom and lambda-tick helpers rather than
# growing a second, drifting copy of them
from make_figs import _annotate, _lam_ticks                       # noqa: E402

# error panel: EKF dotted / UKF dashed / FME dash-dot / DRLA-FME solid+thick
STYLE = {m: "-" for m in METHODS}   # 전부 실선 + 마커로 구분


MARK = {"EKF": "|", "UKF": "*", "FME": "o", "AFME": None}
MSIZE = {"EKF": 5.0, "UKF": 5.0, "FME": 3.2, "AFME": 0}
DASH = {"EKF": ":", "UKF": "--", "FME": "-.", "AFME": "-"}


def _mk(m, n, dashed=False):
    """실선 + 마커 스타일 인자. 파선/점선은 3-D 원근이나 좁은 패널에서
    끊겨 보여 오히려 구분이 어렵다 -- 선은 전부 실선으로 두고 마커로 나눈다."""
    if dashed:
        return dict(linestyle=DASH[m])
    return dict(marker=MARK[m], markevery=max(1, n // 16),
                markersize=MSIZE[m], markerfacecolor="none",
                markeredgewidth=0.9)



def _ref_label(ax, y, text):
    """기준선 값 표기 — 오른쪽 안쪽, 흰 배경. 곡선/격자와 겹쳐도 읽힌다."""
    ax.annotate(text, xy=(0.995, y), xycoords=("axes fraction", "data"),
                ha="right", va="center", fontsize=6.6,
                color=COLORS["FME"], zorder=6,
                bbox=dict(boxstyle="round,pad=0.15", fc="white",
                          ec="none", alpha=0.82))


def combo_fig(a, cfg, evec_for, i, wins, t, t_end, sl, N, L, tag):
    """3-panel paper figure for ONE trajectory: RMSE over N_k over lambda_k."""
    from matplotlib.ticker import MaxNLocator
    figc, axc = plt.subplots(
        3, 1, figsize=(a.width, a.combo_height), sharex=True,
        gridspec_kw={"height_ratios": [1.0, 0.74, 0.56]},
        constrained_layout=True)
    figc.get_layout_engine().set(h_pad=0.012, hspace=a.combo_hspace, w_pad=0.02)

    lo, hi = np.inf, -np.inf
    for m in METHODS:
        c = moving_rms(err_norm(evec_for(m, i))[i], cfg, a.smooth)
        lo, hi = min(lo, c[sl].min()), max(hi, c[sl].max())
        axc[0].plot(t, c, STYLE[m], color=COLORS[m],
                    lw=2.0 if m == "AFME" else 1.4, label=DISPLAY[m],
                    **_mk(m, len(t), a.dashed))
    span = max(hi - lo, 1e-6)
    axc[0].set_ylim(max(0.0, lo - 0.06 * span), hi + 0.06 * span)
    axc[0].set_ylabel(a.error_label, fontsize=7.5)
    axc[0].legend(fontsize=7, ncol=4, frameon=False, loc="lower left",
                  borderaxespad=0.1, bbox_to_anchor=(0.0, 1.02, 1.0, 0.2),
                  mode="expand", handlelength=3.0, columnspacing=0.9,
                  handletextpad=0.4)

    # RAW staircase under the smoothed curve. The bold trace is a CENTRED
    # moving average (no phase lag, but it hides how the policy actually
    # steps), so the raw per-decision value is drawn faintly underneath --
    # the reader sees both the decision sequence and its envelope.
    _raw_n = np.asarray(N[i], float)
    _nb = _raw_n if a.adapt_smooth <= 0 else moving_avg(_raw_n, cfg,
                                                        a.adapt_smooth)
    _show_raw = a.raw_alpha > 0 and a.adapt_smooth > 0
    if _show_raw:
        axc[1].plot(t, _raw_n, color=COLORS["AFME"], lw=0.6,
                    alpha=a.raw_alpha, zorder=1, drawstyle="steps-post")
    axc[1].plot(t, _nb, "-", color=COLORS["AFME"], lw=1.3, zorder=3)
    if a.fme_ref:
        axc[1].axhline(a.fme_n, ls="--", color=COLORS["FME"], lw=0.9, zorder=2)
        _ref_label(axc[1], a.fme_n, f"FME $N{{=}}{a.fme_n}$")
    axc[1].set_ylabel(r"$N_k$", fontsize=8.5)
    _nlo = min(_nb[sl].min(), _raw_n[sl].min()) if _show_raw else _nb[sl].min()
    _nhi = max(_nb[sl].max(), _raw_n[sl].max()) if _show_raw else _nb[sl].max()
    axc[1].set_ylim(_nlo - 1, _nhi + 1)
    axc[1].yaxis.set_major_locator(MaxNLocator(integer=True, nbins=4))

    _raw_l = np.asarray(L[i], float)
    _lb = _raw_l if a.adapt_smooth <= 0 else moving_avg(_raw_l, cfg,
                                                        a.adapt_smooth)
    if _show_raw:
        axc[2].plot(t, _raw_l, color=COLORS["AFME"], lw=0.6,
                    alpha=a.raw_alpha, zorder=1, drawstyle="steps-post")
    axc[2].plot(t, _lb, "-", color=COLORS["AFME"], lw=1.4, zorder=3)
    if a.fme_ref:
        axc[2].axhline(a.fme_lam, ls="--", color=COLORS["FME"], lw=0.9,
                       zorder=2)
        _ref_label(axc[2], a.fme_lam, f"FME $\\lambda{{=}}{a.fme_lam:g}$")
    axc[2].set_ylabel(r"$\lambda_k$", fontsize=9)
    if a.lam_ylim == "auto":
        # include the raw staircase so it is not clipped out of the panel
        _l = np.concatenate([_lb[sl], _raw_l[sl]]) if _show_raw \
            else np.asarray(_lb[sl], float)
        _p = max(0.004, 0.15 * (float(_l.max()) - float(_l.min())))
        axc[2].set_ylim(max(cfg.lam_min - 0.01, float(_l.min()) - _p),
                        min(1.002, float(_l.max()) + _p))
    elif a.lam_ylim:
        _lo, _hi = (float(x) for x in a.lam_ylim.split(","))
        axc[2].set_ylim(_lo, _hi)
    _lam_ticks(axc[2])

    for _ax in axc:
        for (s0, s1, _lab, shade) in wins:
            _ax.axvspan(s0, s1, color=shade, alpha=0.12, lw=0)
        _ax.set_xlim(EVAL_T0 + 1, t_end - 0.6)
        _ax.grid(alpha=0.25)
    if wins:
        _annotate(axc[0], [(w[0], w[1]) for w in wins], wins[0][2],
                  "#555555", 7.0, a.label_y)
    figc.align_ylabels(list(axc))
    axc[2].set_xlabel(a.combo_xlabel, fontsize=9, labelpad=1.0)
    out = []
    for ext in ("png",):   # v19: PDF 생성 안 함
        p = os.path.join(a.outdir, f"fig_combo3_{tag}.{ext}")
        figc.savefig(p, bbox_inches="tight", pad_inches=0.02, dpi=150)
        pad_png_to(p, a.pad_to)
        out.append(p)
    plt.close(figc)
    return out[-1]


def meta_windows(meta):
    """[(start, end, label, shade_color)] from a manual/scripted meta."""
    sc = meta.get("scenario", meta)
    out = []
    if sc.get("sustained"):
        for w in sc["sustained"]:
            out.append((w["start_s"], w["start_s"] + w["duration_s"],
                        "sustained wind", "#d62728"))
    if sc.get("mass"):
        m = sc["mass"]
        out.append((m["onset_s"], m["onset_s"] + m["duration_s"],
                    "payload attached", "#ff7f0e"))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data_dir", required=True,
                    help="engine --out dir containing <split>/traj_*.npz")
    ap.add_argument("--split", default="heldout")
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--seed", type=int, default=13)
    # heldout(make_figs) 은 필터별 시드를 쓰는데 여기는 러너를 하나만 만들어
    # 네 필터가 같은 노이즈를 공유했다. 두 그림 계열의 규약을 맞춘다.
    ap.add_argument("--seed-ekf", type=int, default=None)
    ap.add_argument("--seed-ukf", type=int, default=None)
    ap.add_argument("--seed-fme", type=int, default=None)
    ap.add_argument("--seed-afme", type=int, default=None)
    ap.add_argument("--paired-seed", action="store_true",
                    help="필터별 시드를 무시하고 --seed 하나로 묶는다 "
                         "(짝지은 비교)")
    ap.add_argument("--outdir", default="figures_manual")
    ap.add_argument("--smooth", type=float, default=1.5)
    ap.add_argument("--dashed", action="store_true",
                    help="옛 스타일: 실선+마커 대신 파선/점선으로 구분")
    ap.add_argument("--fme-n", dest="fme_n", type=int, default=FME_N,
                    help="fixed-FME horizon: 계산과 기준선 표시에 함께 쓰인다")
    ap.add_argument("--fme-ref", dest="fme_ref", action="store_true",
                    help="고정 FME 의 N/lambda 기준선 표시 (기본 OFF)")
    ap.add_argument("--fme-lam", dest="fme_lam", type=float, default=FME_LAM,
                    help="fixed-FME lambda: 계산과 기준선 표시에 함께 쓰인다")
    ap.add_argument("--label-y", type=float, default=0.975)
    ap.add_argument("--adapt-smooth", dest="adapt_smooth", type=float,
                    default=0.3,
                    help="moving-average window [s] for the BOLD N/lambda "
                         "curve; 0 = none (raw staircase only)")
    ap.add_argument("--raw-alpha", dest="raw_alpha", type=float, default=0.30,
                    help="opacity of the faint RAW per-step trace drawn under "
                         "the smoothed curve; 0 hides it. The raw trace is the "
                         "integer horizon actually applied, so showing both "
                         "keeps the figure honest and readable.")
    ap.add_argument("--obs-scale", dest="obs_scale", default="",
                    help="comma triple overriding cfg.obs_group_scale, i.e. "
                         "the sigma_bar recalibrated on THIS session's calm "
                         "flight (see tools/calib_obs_scale.py). The paper "
                         "defines sigma_bar as measured once on nominal "
                         "flight, so a manually piloted session -- whose calm "
                         "innovation floor is raised by stick activity -- is "
                         "calibrated on its own nominal segments.")
    # ── 3-panel paper figure (same object as make_figs' fig_combo3) ────────
    ap.add_argument("--q-ekf-dist", dest="q_ekf_dist", type=float,
                    default=Q_EKF_DIST)
    ap.add_argument("--q-ukf-dist", dest="q_ukf_dist", type=float,
                    default=Q_UKF_DIST)
    ap.add_argument("--r-ekf-dist", dest="r_ekf_dist", type=float,
                    default=R_EKF_DIST)
    ap.add_argument("--r-ukf-dist", dest="r_ukf_dist", type=float,
                    default=R_UKF_DIST)
    ap.add_argument("--only", default="",
                    help="restrict the per-trajectory figures to these indices "
                         "(the table always covers every trajectory)")
    ap.add_argument("--no-per-traj", dest="no_per_traj", action="store_true",
                    help="skip manual<i>_rmse/_adapt entirely; write only the "
                         "--combo figure")
    ap.add_argument("--combo", default="",
                    help="trajectory indices to render as the stacked "
                         "RMSE / N_k / lambda_k figure, e.g. '2' or '0,3'; "
                         "'all' does every trajectory")
    ap.add_argument("--combo-tag", dest="combo_tag", default="",
                    help="basename suffix: fig_combo3_<tag>.png "
                         "(default: the trajectory index)")
    ap.add_argument("--combo-height", dest="combo_height", type=float,
                    default=3.0, help="figure height [in] of the stack")
    ap.add_argument("--combo-hspace", dest="combo_hspace", type=float,
                    default=0.02)
    ap.add_argument("--combo-xlabel", dest="combo_xlabel",
                    default="time [s]")   # v19: 축 데이터는 초 단위다
    ap.add_argument("--error-label", dest="error_label",
                    default="position RMSE [m]")
    ap.add_argument("--width", type=float, default=4.2)
    ap.add_argument("--pad-to", dest="pad_to", default="",
                    help="combo 저장 후 'WxH'[in] 캔버스로 흰 여백 패딩 "
                         "(3-D 그림과 가로 2단으로 크기를 맞출 때)")
    ap.add_argument("--lam-ylim", dest="lam_ylim", default="auto",
                    help="'auto', 'lo,hi', or empty for the full action range")
    ap.add_argument("--device", default="cpu")
    a = ap.parse_args()

    # ── pilot 세트면 _common.PILOT_SETS 의 시드/외란 Q 를 기본값으로 쓴다.
    # CLI 로 명시한 값은 그대로 이긴다 (--seed-* 는 None 이 아니면, Q 는
    # 모듈 기본값과 다르면 사용자가 준 것).
    _prof = pilot_profile(a.data_dir)
    if _prof and not a.paired_seed:
        for _m, _dest in (("EKF", "seed_ekf"), ("UKF", "seed_ukf"),
                          ("FME", "seed_fme"), ("AFME", "seed_afme")):
            if getattr(a, _dest) is None:
                setattr(a, _dest, _prof["seeds"][_m])
        if a.q_ekf_dist == Q_EKF_DIST:
            a.q_ekf_dist = PILOT_Q_EKF_DIST
        if a.q_ukf_dist == Q_UKF_DIST:
            a.q_ukf_dist = PILOT_Q_UKF_DIST
        _w0, _w1 = _prof["window"]
        _p0, _p1 = _prof.get("win_pad", (0.0, 0.0))
        print(f"% pilot 프로파일 [{_prof['label']}]: "
              f"traj {_prof['traj']}, 창 {_w0:g}-{_w1:g} s"
              + (f" (음영 {_w0 + _p0:g}-{_w1 + _p1:g} s, DISPLAY-ONLY)"
                 if (_p0 or _p1) else "")
              + f", Q_dist EKF {a.q_ekf_dist:g} / UKF {a.q_ukf_dist:g}")

    os.makedirs(a.outdir, exist_ok=True)
    cfg = load_cfg(a.data_dir)
    if a.obs_scale:
        _sc = tuple(float(x) for x in a.obs_scale.split(","))
        cfg.obs_group_scale = _sc
        print(f"% obs_group_scale overridden: {_sc}")
    ds, M = make_dataset(cfg, a.device)          # TrajDataset globs the split dir
    run = make_runner(cfg, ds, a.device, a.seed)
    agent = load_agent(cfg, a.ckpt, a.device)
    # SCENARIO-level (Q,R) regime, exactly as tools/make_table.py: a
    # sustained_wind / mass_step trajectory is scored end-to-end with the
    # DISTURBANCE tuning, not the nominal one -- the pilot protocols are
    # disturbance scenarios, so nominal Q/R would report the baselines in a
    # regime they were not tuned for.
    _split = (a.q_ekf_dist != Q_EKF or a.q_ukf_dist != Q_UKF
              or a.r_ekf_dist != R_EKF or a.r_ukf_dist != R_UKF)
    if a.paired_seed:
        _ms = {m: a.seed for m in METHODS}
    else:
        _ms = dict(default_method_seeds())
        for _m, _v in (("EKF", a.seed_ekf), ("UKF", a.seed_ukf),
                       ("FME", a.seed_fme), ("AFME", a.seed_afme)):
            if _v is not None:
                _ms[_m] = _v
    print("% method seeds: " + " ".join(f"{m}={_ms[m]}" for m in METHODS))
    res = run_all_seeded(cfg, ds, a.device, M, agent,
                         seed=a.seed, method_seeds=_ms,
                         fme_N=a.fme_n, fme_lam=a.fme_lam,
                         q_ekf_dist=a.q_ekf_dist if _split else None,
                         q_ukf_dist=a.q_ukf_dist if _split else None,
                         r_ekf_dist=a.r_ekf_dist if _split else None,
                         r_ukf_dist=a.r_ukf_dist if _split else None)
    sl = eval_slice(cfg, ds.T)
    t = np.arange(ds.T) * cfg.dt
    t_end = min(EVAL_T1, ds.T * cfg.dt)      # short manual flights: clamp axis

    metas = []
    for f in sorted(glob.glob(os.path.join(a.data_dir, a.split, "meta_*.json"))):
        with open(f) as fh:
            metas.append(json.load(fh))

    def evec_for(m, i):
        """EKF/UKF on a disturbance trajectory use the disturbance-regime run."""
        d = res[m]
        sc = metas[i].get("scenario", metas[i])
        if sc.get("type", "nominal") != "nominal" and "evec_dist" in d:
            return d["evec_dist"]
        return d["evec"]
    assert len(metas) == M, f"{len(metas)} metas vs {M} trajs"
    _wl = []
    for f in sorted(glob.glob(os.path.join(a.data_dir, a.split, "traj_*.npz"))):
        with np.load(f) as z:
            _wl.append(np.asarray(z["wind"], float))
    _wind_log = (np.stack([w[:ds.T] for w in _wl])
                 if _wl and all(len(w) >= ds.T for w in _wl) else None)

    # ---------------------------------------------------------- per-traj table
    _ndist = sum(1 for m in metas
                 if m.get("scenario", m).get("type", "nominal") != "nominal")
    _reg = (f"Q_EKF={a.q_ekf_dist:g} R_EKF={a.r_ekf_dist:g} "
            f"Q_UKF={a.q_ukf_dist:g} R_UKF={a.r_ukf_dist:g} (DIST regime, "
            f"{_ndist}/{M} trajs)" if (_split and _ndist) else
            f"Q_EKF={Q_EKF:g} R_EKF={R_EKF:g} Q_UKF={Q_UKF:g} R_UKF={R_UKF:g} "
            f"(nominal regime)")
    print(f"# manual evaluation | window {EVAL_T0:g}-{t_end:g}s | {_reg} | "
          f"FME N={FME_N} lam={FME_LAM:g} | noise seed {a.seed} | 3-D RMSE [m]")
    hdr = " ".join(f"{m:>7}" for m in METHODS)
    print(f"{'traj':>5} {'type':>15} | {hdr} | in-window ({'/'.join(METHODS)})")
    agg = {m: [] for m in METHODS}
    for i, meta in enumerate(metas):
        sc = meta.get("scenario", meta)
        vals = {m: rmse3(evec_for(m, i), [i], sl) for m in METHODS}
        for m in METHODS:
            agg[m].append(vals[m])
        wins = meta_windows(meta)
        if wins:
            k = np.zeros(ds.T, dtype=bool)
            for (s0, s1, _, _) in wins:
                k[int(s0 / cfg.dt):int(s1 / cfg.dt)] = True
            k[:sl.start] = False; k[sl.stop:] = False
            iw = "/".join(f"{np.sqrt((np.asarray(evec_for(m, i))[i][k]**2).sum(-1).mean()):.3f}"
                          for m in METHODS)
        else:
            iw = "-"
        print(f"{i:>5} {sc.get('type','?'):>15} | "
              + " ".join(f"{vals[m]:7.3f}" for m in METHODS) + f" | {iw}")
    print(f"{'mean':>5} {'':>15} | "
          + " ".join(f"{np.mean(agg[m]):7.3f}" for m in METHODS))

    order_ok = all(np.mean(agg['AFME']) < np.mean(agg['FME'])
                   < min(np.mean(agg['EKF']), np.mean(agg['UKF']))
                   for _ in [0])
    print(f"# mean ordering KF > FME > AFME: {'OK' if order_ok else 'CHECK'}")

    # ---------------------------------------------------------- figures
    N, L = res["AFME"]["N"], res["AFME"]["lam"]
    _sel = (set(range(M)) if not a.only else
            set(int(x) for x in a.only.split(",")))
    for i, meta in enumerate(metas):
        if i not in _sel or a.no_per_traj:
            continue
        sc = meta.get("scenario", meta)
        wins = pad_windows(meta_windows(meta), _prof)   # 음영만 DISPLAY-ONLY
        title = f"Manual flight #{i} ({sc.get('type', '?')})"

        # RMSE time series (all four filters)
        fig, ax = plt.subplots(figsize=(4.6, 2.7))
        lo, hi = np.inf, -np.inf
        for m in METHODS:
            c = moving_rms(err_norm(evec_for(m, i))[i], cfg, a.smooth)
            lo, hi = min(lo, c[sl].min()), max(hi, c[sl].max())
            ax.plot(t, c, "--" if m == "FME" else "-", color=COLORS[m],
                    lw=2.2 if m == "AFME" else 1.5,
                    label=m + (" (proposed)" if m == "AFME" else ""))
        for (s0, s1, lab, shade) in wins:
            ax.axvspan(s0, s1, color=shade, alpha=0.10)
        span = hi - lo
        ax.set_ylim(max(0, lo - 0.08 * span),
                    hi + (0.24 if wins else 0.08) * span)
        import matplotlib.transforms as mtr
        tr = mtr.blended_transform_factory(ax.transData, ax.transAxes)
        for (s0, s1, lab, _) in wins:
            ax.text(0.5 * (s0 + s1), a.label_y, lab, transform=tr,
                    ha="center", va="top", fontsize=6.5, color="#555555",
                    style="italic")
        ax.set_title(title, fontsize=10.5, pad=22)
        ax.set_xlabel("time [s]"); ax.set_ylabel("RMSE [m]")
        ax.set_xlim(EVAL_T0 + 1, t_end); ax.grid(alpha=0.25)
        ax.legend(fontsize=7.5, ncol=4, frameon=False, loc="lower center",
                  bbox_to_anchor=(0.5, 1.0), borderaxespad=0.0,
                  handlelength=1.5, columnspacing=1.0, handletextpad=0.4)
        fig.tight_layout()
        fig.savefig(os.path.join(a.outdir, f"manual{i:02d}_rmse.png"),
                    bbox_inches="tight", dpi=130)
        plt.close(fig)

        # N / lambda adaptation
        fig, ax = plt.subplots(2, 1, figsize=(4.6, 3.4), sharex=True)
        if a.raw_alpha > 0:
            ax[0].plot(t, N[i], color=COLORS["AFME"], lw=0.7,
                       alpha=a.raw_alpha, zorder=1,
                       drawstyle="steps-post")
        _nb = N[i] if a.adapt_smooth <= 0 else moving_avg(N[i], cfg,
                                                          a.adapt_smooth)
        ax[0].plot(t, _nb, color=COLORS["AFME"],
                   lw=1.8, label=DISPLAY["AFME"])
        if a.fme_ref:
            ax[0].axhline(a.fme_n, color=COLORS["FME"], ls="--", lw=1.3,
                          label=f"FME ($N{{=}}{a.fme_n}$)")
        # sustained-wind takes: overlay the ACTUAL gust profile (ramp x
        # modulation) so the horizon trace reads as envelope tracking --
        # the shaded box marks the schedule, not the force.
        # Overlay the LOGGED wind (npz "wind" column), not a reconstruction
        # from the meta parameters. The reconstruction has to guess ramp/
        # modulation and silently drew a smooth 2.9 s ramp for a gust that the
        # engine actually applies as a 0.4 s step -- the figure then argues the
        # opposite of what the data contains.
        if _wind_log is not None and float(np.linalg.norm(
                _wind_log[i], axis=1).max()) > 1.0:
            _spd = np.linalg.norm(_wind_log[i], axis=1)
            axw = ax[0].twinx()
            axw.fill_between(t, 0, _spd, color="#d62728", alpha=0.12, lw=0)
            axw.plot(t, _spd, color="#d62728", lw=0.8, alpha=0.55)
            axw.set_ylabel("wind [m/s]", fontsize=7.5, color="#d62728")
            axw.tick_params(labelsize=7, colors="#d62728")
            axw.set_ylim(0, max(1.0, float(_spd.max()) * 2.2))
        if a.raw_alpha > 0:
            ax[1].plot(t, L[i], color=COLORS["AFME"], lw=0.7,
                       alpha=a.raw_alpha, zorder=1)
        _lb = L[i] if a.adapt_smooth <= 0 else moving_avg(L[i], cfg,
                                                          a.adapt_smooth)
        ax[1].plot(t, _lb, color=COLORS["AFME"], lw=1.8)
        for (s0, s1, lab, _) in wins:
            ax[0].axvspan(s0, s1, color="#888", alpha=0.13)
            ax[1].axvspan(s0, s1, color="#888", alpha=0.13)
        ax[0].set_title(title, fontsize=10.5, pad=22)
        ax[0].set_ylabel(r"$N_k$"); ax[1].set_ylabel(r"$\lambda_k$")
        ax[1].set_ylim(cfg.lam_min - 0.02, 1.0)
        ax[1].set_xlabel("time [s]")
        ax[1].set_xlim(EVAL_T0 + 1, t_end - 0.6)   # trim smoothing edge
        ax[0].grid(alpha=0.25); ax[1].grid(alpha=0.25)
        ax[0].legend(fontsize=7.5, ncol=2, frameon=False, loc="lower center",
                     bbox_to_anchor=(0.5, 1.0), borderaxespad=0.0)
        fig.tight_layout()
        fig.savefig(os.path.join(a.outdir, f"manual{i:02d}_adapt.png"),
                    bbox_inches="tight", dpi=130)
        plt.close(fig)

    _n = 0 if a.no_per_traj else 2 * len(_sel)
    print(f"# wrote {_n} per-trajectory figures to {a.outdir}/")

    if a.combo:
        sel = (list(range(M)) if a.combo.strip().lower() == "all"
               else [int(x) for x in a.combo.split(",")])
        for i in sel:
            tag = a.combo_tag or f"{i:02d}"
            if len(sel) > 1 and a.combo_tag:
                tag = f"{a.combo_tag}{i:02d}"
            p = combo_fig(a, cfg, evec_for, i,
                          pad_windows(meta_windows(metas[i]), _prof),
                          t, t_end, sl, N, L, tag)
            print(f"#   {p}")


if __name__ == "__main__":
    main()
