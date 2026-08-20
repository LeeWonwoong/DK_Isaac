#!/usr/bin/env python3
"""
Generate the two paper figures for one seed -- one per disturbance scenario.

  fig_wind       wind scenario:    error / N_k / lambda_k stacked vertically
  fig_payload    payload scenario: error / N_k / lambda_k stacked vertically

Each figure has three panels sharing one time axis:
  [0] 3-D position error of all four estimators (EKF, UKF, FME, AFME)
  [1] adapted horizon N_k of AFME vs the fixed FME window
  [2] adapted forgetting factor lambda_k of AFME vs the fixed FME value
The shared x-axis makes the disturbance shading line up across the panels.

Curves are the RMS across the three flight patterns of the scenario, shown as
a centred moving RMS (--smooth, default 1.5 s).  The x-range equals the RMSE
evaluation window (2-40 s), so figures and table describe the same interval.
Set FIG_PATTERN in tools/_common.py (or pass --fig-pattern helical/figure8/
waypoint) to draw ONE representative pattern instead of the all-pattern RMS.

  python3 tools/make_figs.py --data_dir data_isaac_v12 \
      --ckpt results/v12_50k/ckpt.pt --seed 13 --outdir figures/
"""
import argparse
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({
    "font.size": 7.5, "axes.labelsize": 7.5,
    "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7,
    "lines.linewidth": 0.9, "pdf.fonttype": 42,
})

from _common import (DISPLAY, load_cfg, scenario_index, make_dataset,
                     load_agent, run_all_seeded, default_method_seeds,
                     SEED, FIG_PATTERN, select_pattern,
                     eval_slice, err_norm, moving_rms,
                     moving_avg, METHODS,
                     COLORS, EVAL_T0, EVAL_T1,
                     WIND_WINDOWS, PAYLOAD_WINDOWS, Q_EKF, Q_UKF,
                     Q_EKF_DIST, Q_UKF_DIST, R_EKF, R_UKF,
                     R_EKF_DIST, R_UKF_DIST, FME_N, FME_LAM,
                     pad_png_to)


def _headroom(ax, wins, size, label_y, gap=0.02):
    """Open up the top of the y-range so a band label never sits on a curve.

    The label is drawn top-down from `label_y` (axes fraction), so anything
    plotted inside a shaded band has to stay below
    `label_y - text_height - gap`. Raise the upper y-limit until it does;
    never lower it (a figure that already has room is left alone).
    """
    h_in = max(0.3, ax.get_position().height * ax.figure.get_figheight())
    th = 1.15 * size / (72.0 * h_in)         # label height in axes fraction
    free = label_y - th - gap                # curves must stay below this
    if free < 0.15:
        return
    lo, hi = ax.get_ylim()
    need = hi
    for ln in ax.get_lines():
        x = np.asarray(ln.get_xdata(), dtype=float)
        yv = np.asarray(ln.get_ydata(), dtype=float)
        if x.size < 3 or x.size != yv.size:   # axhline & friends: 2 points
            continue
        for (s0, s1) in wins:
            m = (x >= s0) & (x <= s1) & np.isfinite(yv)
            if not m.any():
                continue
            vmax = float(yv[m].max())
            if vmax > lo:
                need = max(need, lo + (vmax - lo) / free)
    if need > hi:
        ax.set_ylim(lo, need)


def _annotate(ax, wins, label, color, size, y=0.975, headroom=True):
    """Write `label` inside each shaded disturbance band."""
    if not label:
        return
    import matplotlib.transforms as mtransforms
    if headroom and wins:
        _headroom(ax, wins, size, y)
    tr = mtransforms.blended_transform_factory(ax.transData, ax.transAxes)
    for (s0, s1) in wins:
        ax.text(0.5 * (s0 + s1), y, label, transform=tr,
                ha="center", va="top", fontsize=size, color=color,
                style="italic")


def _variant_dir(a, pat, sfx):
    """(outdir, filename suffix) of one pattern variant.

    Default: everything in --outdir, the pattern carried by the file-name
    suffix. With --sweep-subdirs the pattern moves into the folder name
    (<outdir>/helical/fig2_wind.png) and the suffix drops.
    """
    if not getattr(a, "sweep_subdirs", False):
        return a.outdir, sfx
    d = os.path.join(a.outdir, pat or "all_pattern")
    os.makedirs(d, exist_ok=True)
    return d, ""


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
    """기준선 값 표기. 오른쪽 끝 안쪽에 붙이고 흰 배경을 깔아, 곡선이나
    격자와 겹쳐도 글자가 읽히게 한다 (겹침 민원 대응)."""
    ax.annotate(text, xy=(0.995, y), xycoords=("axes fraction", "data"),
                ha="right", va="center", fontsize=6.6,
                color=COLORS["FME"], zorder=6,
                bbox=dict(boxstyle="round,pad=0.15", fc="white",
                          ec="none", alpha=0.82))


def _lam_ticks(axl, nbins=4):
    """Lambda ticks on a round grid, 2 decimals whenever the range allows.

    A tick step below 0.01 would render every label as the same two-decimal
    string, so the formatter falls back to 3 decimals there.
    """
    from matplotlib.ticker import FormatStrFormatter, MaxNLocator
    lo, hi = axl.get_ylim()
    axl.yaxis.set_major_locator(MaxNLocator(nbins=nbins, steps=[1, 2, 5, 10]))
    dec = 2 if (hi - lo) / max(nbins, 1) >= 0.01 else 3
    axl.yaxis.set_major_formatter(FormatStrFormatter(f"%.{dec}f"))


def _legend(ax, mode, ncol):
    """Place the legend so it never sits on top of the curves."""
    if mode == "none":
        return
    if mode == "above":
        ax.legend(fontsize=7.5, ncol=ncol, frameon=False,
                  loc="lower center", bbox_to_anchor=(0.5, 1.0),
                  borderaxespad=0.0, handlelength=1.6,
                  columnspacing=1.1, handletextpad=0.5)
    else:
        ax.legend(fontsize=8, ncol=2, frameon=False, loc="upper right")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data_dir", required=True)
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--seed", type=int, default=SEED)
    # per-method noise-seed overrides; a method without an override uses the
    # SEED_* constant from tools/_common.py, then --seed. Methods sharing a
    # seed still share ONE measurement stream.
    ap.add_argument("--seed-ekf", type=int, default=None)
    ap.add_argument("--seed-ukf", type=int, default=None)
    ap.add_argument("--seed-fme", type=int, default=None)
    ap.add_argument("--seed-afme", type=int, default=None)
    ap.add_argument("--no-lam", action="store_true",
                    help="fig3 = N panel only (use with the lam-fixed "
                         "N-only formulation, where the lambda trace is a "
                         "constant line)")
    ap.add_argument("--adapt-stat", dest="adapt_stat", default="mean",
                    choices=["mean", "median"],
                    help="statistic for the fig3 N/lambda curves under "
                         "--avg-seeds. 'median' picks the median REALIZATION "
                         "per step (inverted-CDF), so the horizon curve "
                         "stays on the integer grid while seed noise is "
                         "suppressed. fig2 error curves always use RMS.")
    ap.add_argument("--avg-seeds", dest="avg_seeds", default="",
                    help='e.g. "1-20": draw Monte-Carlo averaged curves '
                         "(paired streams within each seed are unchanged)")
    ap.add_argument("--fig-pattern", default=FIG_PATTERN,
                    choices=["helical", "figure8", "waypoint"],
                    help="draw ONE representative flight pattern instead of "
                         "the RMS across all three (default: FIG_PATTERN "
                         "in tools/_common.py)")
    ap.add_argument("--pattern-sweep", action="store_true",
                    help="write every variant instead of just --fig-pattern: "
                         "fig{2,3}_<scen>_all (3-pattern RMS) plus "
                         "_helical/_figure8/_waypoint; the filter rollouts "
                         "run only once")
    ap.add_argument("--sweep-subdirs", dest="sweep_subdirs",
                    action="store_true",
                    help="with --pattern-sweep: write each pattern into its "
                         "OWN folder <outdir>/{all_pattern,helical,figure8,"
                         "waypoint}/ with unsuffixed file names")
    ap.add_argument("--outdir", default="figures")
    ap.add_argument("--smooth", type=float, default=1.5)
    ap.add_argument("--dashed", action="store_true",
                    help="옛 스타일: 실선+마커 대신 파선/점선으로 구분")
    ap.add_argument("--combo", default="", choices=["", "2", "3", "both"],
                    help="also write fig_combo<K>_<scen>: single-column "
                         "stacked layout. '2' = error panel over a shared "
                         "N(left)/lambda(right) panel; '3' = error / N / "
                         "lambda as three rows; 'both' = write both variants")
    ap.add_argument("--combo-xlabel", dest="combo_xlabel",
                    default="time [s]",   # v19: 축은 tt = tk*dt 로 초 단위다
                    help="x-axis label of the combo figures (the axis itself "
                         "is in seconds; pass '$t$ [s]' for the unit form)")
    ap.add_argument("--error-label", dest="error_label",
                    default="position RMSE [m]",
                    help="y-label of the combo error panel. The curve is a "
                         "--smooth-second centred moving RMS of the 3-D error "
                         "norm pooled over the scenario's flight patterns, "
                         "i.e. the table's RMSE resolved in time -- state the "
                         "window in the caption, it does not fit the axis")
    ap.add_argument("--adapt-color", dest="adapt_color",
                    default=COLORS["AFME"],
                    help="colour of the N_k / lambda_k traces. Default is the "
                         "DRLA-FME green: those two signals ARE the proposed "
                         "policy's actions, so the colour ties them to its "
                         "error curve. Pass 'k' for the neutral black look")
    ap.add_argument("--combo-height", dest="combo_height", type=float,
                    default=3.0,
                    help="figure height [in] of the combo stack (the panels "
                         "share it via the height_ratios; the lambda y-range "
                         "does NOT affect it)")
    ap.add_argument("--combo-hspace", dest="combo_hspace", type=float,
                    default=0.02,
                    help="vertical gap between the stacked combo panels "
                         "(fraction of the panel height; 0 = panels touch)")
    ap.add_argument("--lam-ylim", dest="lam_ylim", default="",
                    help="y-range of the lambda panel: 'auto' fits the trace "
                         "tightly (in-band variation becomes visible), or an "
                         "explicit 'lo,hi' such as 0.85,0.95; empty keeps the "
                         "full action range [lam_min, 1]")
    ap.add_argument("--adapt-smooth", type=float, default=0.3,
                    help="moving-average window [s] for the N_k/lambda_k "
                         "traces in fig3")
    ap.add_argument("--raw-alpha", type=float, default=0.0,
                    help="opacity of the raw per-step N_k/lambda_k trace "
                         "drawn behind the smoothed line (0 = off; e.g. "
                         "0.3 with --adapt-smooth 0.8 for a raw underlay)")
    ap.add_argument("--wind-label", default="wind gust",
                    help="text drawn inside the wind shading ('' to disable)")
    ap.add_argument("--payload-label", default="payload attached",
                    help="text drawn inside the payload shading ('' to disable)")
    ap.add_argument("--label-size", type=float, default=7.5,
                    help="font size of the payload label")
    ap.add_argument("--wind-label-size", type=float, default=6.5,
                    help="font size of the (smaller) wind label")
    ap.add_argument("--label-color", default="#555555")
    ap.add_argument("--label-y", type=float, default=0.975,
                    help="vertical position of the band labels "
                         "(1.0 = top of the axes)")
    ap.add_argument("--legend", default="above",
                    choices=["above", "inside", "none"],
                    help="legend placement; 'above' avoids overlapping curves")
    ap.add_argument("--width", type=float, default=4.2)
    ap.add_argument("--pad-to", dest="pad_to", default="",
                    help="combo 저장 후 'WxH'[in] 캔버스로 흰 여백 패딩 "
                         "(3-D 그림과 가로 2단으로 크기를 맞출 때)")
    ap.add_argument("--q-ekf", "--q-ekf-nom", dest="q_ekf",
                    type=float, default=Q_EKF,
                    help="EKF process noise in nominal flight")
    ap.add_argument("--q-ukf", "--q-ukf-nom", dest="q_ukf",
                    type=float, default=Q_UKF,
                    help="UKF process noise in nominal flight")
    ap.add_argument("--q-ekf-dist", type=float, default=Q_EKF_DIST,
                    help="EKF process noise under disturbance (wind/payload)")
    ap.add_argument("--q-ukf-dist", type=float, default=Q_UKF_DIST,
                    help="UKF process noise under disturbance (wind/payload)")
    # KF measurement noise (R), scalar x datasheet meas_sigma, same nominal /
    # disturbance split as Q.
    ap.add_argument("--r-ekf", "--r-ekf-nom", dest="r_ekf",
                    type=float, default=R_EKF,
                    help="EKF meas-noise scale in nominal flight")
    ap.add_argument("--r-ukf", "--r-ukf-nom", dest="r_ukf",
                    type=float, default=R_UKF,
                    help="UKF meas-noise scale in nominal flight")
    ap.add_argument("--r-ekf-dist", type=float, default=R_EKF_DIST,
                    help="EKF meas-noise scale under disturbance (wind/payload)")
    ap.add_argument("--r-ukf-dist", type=float, default=R_UKF_DIST,
                    help="UKF meas-noise scale under disturbance (wind/payload)")
    ap.add_argument("--fme-n", type=int, default=FME_N)
    ap.add_argument("--fme-ref", dest="fme_ref", action="store_true",
                    help="고정 FME 의 N/lambda 를 기준선으로 그린다. v19 기본은 "
                         "OFF -- 적응 곡선만 보이는 편이 깔끔하다는 판단.")
    ap.add_argument("--fme-lam", dest="fme_lam", type=float, default=FME_LAM,
                    help="fixed-FME lambda drawn as the reference line. It "
                         "used to be hardcoded 0.9 in the combo panel because "
                         "this flag did not exist, so the line stopped "
                         "following _common.FME_LAM the moment it changed.")
    ap.add_argument("--device", default="cpu")
    a = ap.parse_args()

    # the wind / payload figures are disturbance scenarios, so the EKF / UKF
    # curves must be drawn with the SAME disturbance-regime (Q,R) rollout the
    # RMSE table (eval_seeds) scores them with; else figure and table disagree.
    split_q = (a.q_ekf_dist != a.q_ekf) or (a.q_ukf_dist != a.q_ukf) \
        or (a.r_ekf_dist != a.r_ekf) or (a.r_ukf_dist != a.r_ukf)

    os.makedirs(a.outdir, exist_ok=True)
    cfg = load_cfg(a.data_dir)
    scen = scenario_index(cfg)
    ds, M = make_dataset(cfg, a.device)
    agent = load_agent(cfg, a.ckpt, a.device)

    # --avg-seeds "1-20": Monte-Carlo averaged curves. Evaluation methodology
    # is unchanged (within each seed all filters share ONE measurement
    # stream = paired comparison); averaging across seeds only removes the
    # realization-specific wiggle from the DISPLAYED curves, the standard MC
    # presentation in the filtering literature. evec entries are replaced by
    # sqrt(mean over seeds of squared error) per step; N/lam are averaged.
    # seed precedence: --seed-<m> CLI flag > SEED_<M> in _common.py > --seed
    method_seeds = default_method_seeds()
    method_seeds.update({m: s for m, s in
                         [("EKF", a.seed_ekf), ("UKF", a.seed_ukf),
                          ("FME", a.seed_fme), ("AFME", a.seed_afme)]
                         if s is not None})
    _cli_ms = {m: v for m, v in [("EKF", a.seed_ekf), ("UKF", a.seed_ukf),
                                 ("FME", a.seed_fme), ("AFME", a.seed_afme)]
               if v is not None}
    if a.avg_seeds:
        # MC averaging: each realization uses ONE shared seed for all
        # methods (paired streams within a realization). The SEED_* single-
        # seed constants in _common only apply to single-seed renders, so
        # they are ignored here; only EXPLICIT CLI per-method seeds clash.
        if _cli_ms:
            ap.error("--seed-ekf/--seed-ukf/--seed-fme/--seed-afme are "
                     "single-seed options; drop --avg-seeds to use them")
        method_seeds = {}
        lo, hi = (int(x) for x in a.avg_seeds.split("-"))
        seeds = list(range(lo, hi + 1))
    else:
        seeds = [a.seed]
    res = None
    _adapt_stack = {}
    for si, sd in enumerate(seeds):
        r1 = run_all_seeded(cfg, ds, a.device, M, agent,
                            seed=sd, method_seeds=method_seeds,
                            q_ekf=a.q_ekf, q_ukf=a.q_ukf,
                            r_ekf=a.r_ekf, r_ukf=a.r_ukf, fme_N=a.fme_n,
                            fme_lam=a.fme_lam,
                            q_ekf_dist=a.q_ekf_dist if split_q else None,
                            q_ukf_dist=a.q_ukf_dist if split_q else None,
                            r_ekf_dist=a.r_ekf_dist if split_q else None,
                            r_ukf_dist=a.r_ukf_dist if split_q else None)
        if a.adapt_stat == "median":
            _adapt_stack.setdefault("N", []).append(
                np.asarray(r1["AFME"]["N"], dtype=float))
            _adapt_stack.setdefault("lam", []).append(
                np.asarray(r1["AFME"]["lam"], dtype=float))
        if res is None:
            res = {m: {k: (np.asarray(v, dtype=float) ** 2
                           if k.startswith("evec") else
                           np.asarray(v, dtype=float))
                       for k, v in d.items()} for m, d in r1.items()}
        else:
            for m, d in r1.items():
                for k, v in d.items():
                    res[m][k] += (np.asarray(v, dtype=float) ** 2
                                  if k.startswith("evec") else
                                  np.asarray(v, dtype=float))
    for m, d in res.items():
        for k in d:
            d[k] /= len(seeds)
            if k.startswith("evec"):
                d[k] = np.sqrt(d[k])          # per-step RMS error over seeds
    if a.adapt_stat == "median" and _adapt_stack:
        for k in ("N", "lam"):
            _st = np.stack(_adapt_stack[k])          # (S, M, T)
            res["AFME"][k] = np.percentile(
                _st, 50, axis=0, method="inverted_cdf")
        print("[make_figs] fig3 N/lambda = per-step median realization "
              "(integer-grid preserving)")
    if len(seeds) > 1:
        print(f"[make_figs] curves averaged over {len(seeds)} seeds "
              f"({seeds[0]}..{seeds[-1]})")

    def evec_for(m, scenario):
        """EKF/UKF use the disturbance-regime (Q,R) rollout in the wind/payload
        figures; every other filter (and the nominal case) uses the single
        rollout."""
        d = res[m]
        if scenario != "nominal" and "evec_dist" in d:
            return d["evec_dist"]
        return d["evec"]

    t = np.arange(ds.T) * cfg.dt     # x-axis: time in seconds
    xticks = [10, 20, 30, 40]
    methods = list(METHODS)          # EKF, UKF, FME, AFME -- always all four

    # per-method line style / colour for the error panel:
    #   EKF -> black dotted   UKF -> its colour dashed
    #   FME -> dash-dot       AFME -> solid (proposed, thicker)
    STYLE = {m: "-" for m in METHODS}   # 전부 실선 + 마커로 구분

    labels = {"wind": (a.wind_label, a.wind_label_size),
              "payload": (a.payload_label, a.label_size)}

    wind_speed = next((r[1] for r in cfg.heldout_plan
                       if r[0] == "sustained_wind"), None)
    cases = [
        ("wind", f"Wind ({wind_speed:g} m/s)" if wind_speed else "Wind",
         scen["wind"], WIND_WINDOWS, "#d62728"),
        ("payload", "Payload", scen["payload"], PAYLOAD_WINDOWS, "#ff7f0e"),
    ]

    # ---- per-scenario figures (paper convention) ----
    # fig2_<scen>: ONE panel, localization error only, x-axis in time steps k
    # fig3_<scen>: two stacked panels N_k / lambda_k sharing the same axis
    k0, k1 = int((EVAL_T0 + 1) / cfg.dt), int(EVAL_T1 / cfg.dt)
    tk = np.arange(ds.T)                     # x-axis: time step k
    kticks = [500, 1000, 1500, 2000]
    N, L = res["AFME"]["N"], res["AFME"]["lam"]
    # --pattern-sweep: same rollouts, but the plot loop below runs once per
    # (pattern, suffix) variant; (None, "_all") is the 3-pattern RMS.
    if a.pattern_sweep:
        pat_list = [(None, "_all"), ("helical", "_helical"),
                    ("figure8", "_figure8"), ("waypoint", "_waypoint")]
    else:
        pat_list = [(a.fig_pattern, "")]
    for (pat, sfx), (key, title, idx, wins, shade) in (
            (p, c) for p in pat_list for c in cases):
        # --fig-pattern: one representative trajectory instead of the
        # all-pattern RMS (idx then has a single element, mean(0) is a no-op)
        idx = select_pattern(cfg, idx, pat)
        if a.pattern_sweep:            # self-describing titles in sweep mode
            title = f"{title} – {pat or 'all-pattern RMS'}"
        # --sweep-subdirs: one folder per pattern instead of one flat folder
        # with _helical/_figure8/... suffixes; file names stay unsuffixed.
        _od, _sfx = _variant_dir(a, pat, sfx)
        wins_k = [(s0 / cfg.dt, s1 / cfg.dt) for (s0, s1) in wins]
        _lab, _sz = labels[key]

        # ── fig2: localization error, single panel ──
        fig, ax = plt.subplots(figsize=(a.width, 2.6),
                               constrained_layout=True)
        lo, hi = np.inf, -np.inf
        for m in methods:
            c = moving_rms(np.sqrt((err_norm(evec_for(m, key))[idx] ** 2).mean(0)),
                           cfg, a.smooth)
            lo, hi = min(lo, c[k0:k1].min()), max(hi, c[k0:k1].max())
            # black is DRLA-FME's colour now, so the EKF keeps its own red
            ax.plot(tk, c, STYLE[m], color=COLORS[m], **_mk(m, len(tk), a.dashed),
                    lw=2.0 if m == "AFME" else 1.2,
                    label=DISPLAY[m]
                    + (" (proposed)" if m == "AFME" else ""))
        for (w0, w1) in wins_k:
            ax.axvspan(w0, w1, color=shade, alpha=0.12, zorder=0)
        span = hi - lo
        ax.set_ylim(max(0.0, lo - 0.08 * span), hi + 0.12 * span)
        # after set_ylim: _annotate opens extra headroom on top of this range
        _annotate(ax, wins_k, _lab, a.label_color, _sz, a.label_y)
        ax.set_xlim(k0, k1)
        ax.set_xticks(kticks)
        ax.set_ylabel("Localization error [m]")
        ax.set_xlabel("time step ($k$)")
        ax.grid(alpha=0.25)
        ax.legend(ncol=len(methods), loc="lower center",
                  bbox_to_anchor=(0.5, 1.0), frameon=False,
                  columnspacing=1.0, handlelength=1.6, handletextpad=0.4)
        fig.suptitle(title, y=1.16, fontsize=11)
        for ext in ("png",):   # v19: PDF 생성 안 함
            fig.savefig(os.path.join(_od, f"fig2_{key}{_sfx}.{ext}"),
                        bbox_inches="tight", dpi=150)
        plt.close(fig)

        # ── fig3: adaptation, N_k over lambda_k (or N only) ──
        nrows = 1 if a.no_lam else 2
        fig, ax = plt.subplots(nrows, 1,
                               figsize=(a.width, 2.2 if a.no_lam else 3.1),
                               sharex=True, constrained_layout=True)
        if nrows == 1:
            ax = [ax]
        _bt = __import__('matplotlib.transforms',
                         fromlist=['x']).blended_transform_factory
        nraw = N[idx].mean(0)
        _stair = (a.adapt_stat == "median") or (a.adapt_smooth <= 0)
        if _stair:
            # integer-grid preserving: the median realisation (or a single
            # seed) IS the sequence actually applied — no display smoothing.
            nc = nraw
        else:
            nc = moving_avg(nraw, cfg, a.adapt_smooth)
        if a.raw_alpha > 0:      # raw per-step trace as a faint underlay
            ax[0].plot(tk, nraw, "-", color=a.adapt_color, lw=0.6,
                       alpha=a.raw_alpha, zorder=1)
        ax[0].plot(tk, nc, "-", color=a.adapt_color, lw=1.3, zorder=2,
                   drawstyle="steps-post" if _stair else "default")
        from matplotlib.ticker import MaxNLocator
        ax[0].yaxis.set_major_locator(MaxNLocator(integer=True))
        ax[0].axhline(a.fme_n, ls="--", color=COLORS["FME"], lw=0.9)
        ax[0].text(0.995, a.fme_n, f"FME $N{{=}}{a.fme_n}$",
                   transform=_bt(ax[0].transAxes, ax[0].transData),
                   ha="right", va="bottom", fontsize=6.5, color=COLORS["FME"])
        ax[0].set_ylabel(r"$N_k$")
        # y-range from the raw trace when it is visible, so it isn't clipped
        nb = nraw if a.raw_alpha > 0 else nc
        nlo, nhi = nb[k0:k1].min(), max(nb[k0:k1].max(), a.fme_n)
        ax[0].set_ylim(max(cfg.N_min - 2, nlo - 2), min(cfg.N_max, nhi + 2))
        # N is a window length -> integer ticks only (no 7.5 / 12.5 labels)
        from matplotlib.ticker import MaxNLocator
        ax[0].yaxis.set_major_locator(MaxNLocator(integer=True))

        if not a.no_lam:
            lraw = L[idx].mean(0)
            if a.raw_alpha > 0:
                ax[1].plot(tk, lraw, "-", color=a.adapt_color, lw=0.6,
                           alpha=a.raw_alpha, zorder=1)
            lsm = lraw if _stair else moving_avg(lraw, cfg, a.adapt_smooth)
            ax[1].plot(tk, lsm, "-", color=a.adapt_color, lw=1.3, zorder=2)
        if not a.no_lam:
            ax[1].axhline(a.fme_lam, ls="--", color=COLORS["FME"], lw=0.9)
        if not a.no_lam:
            ax[1].text(0.995, a.fme_lam, f"FME $\\lambda{{=}}{a.fme_lam:g}$",
                       transform=_bt(ax[1].transAxes, ax[1].transData),
                       ha="right", va="bottom", fontsize=6.5,
                       color=COLORS["FME"])
        if not a.no_lam:
            ax[1].set_ylabel(r"$\lambda_k$")
            if a.lam_ylim == "auto":
                _l = np.asarray(locals().get("lsm", lraw), dtype=float)
                _lo, _hi = float(np.nanmin(_l)), float(np.nanmax(_l))
                _pad = max(0.004, 0.15 * (_hi - _lo))
                ax[1].set_ylim(max(cfg.lam_min - 0.01, _lo - _pad),
                               min(1.002, _hi + _pad))
            elif a.lam_ylim:
                _lo, _hi = (float(x) for x in a.lam_ylim.split(","))
                ax[1].set_ylim(_lo, _hi)
            else:
                ax[1].set_ylim(cfg.lam_min - 0.02, 1.0)
            _lam_ticks(ax[1])
        ax[-1].set_xlabel("time step ($k$)")

        for A in ax:
            for (w0, w1) in wins_k:
                A.axvspan(w0, w1, color=shade, alpha=0.12, zorder=0)
            A.set_xlim(k0, k1)
            A.grid(alpha=0.25)
        ax[0].set_xticks(kticks)
        _annotate(ax[0], wins_k, _lab, a.label_color, _sz, a.label_y)
        ax[0].set_title(title, fontsize=11, pad=6)
        for ext in ("png",):   # v19: PDF 생성 안 함
            fig.savefig(os.path.join(_od, f"fig3_{key}{_sfx}.{ext}"),
                        bbox_inches="tight", dpi=150)
        plt.close(fig)

        # ── combo: single-column stacked error + adaptation ──
        if a.combo:
            def _lam_ylim(axl, trace):
                if a.lam_ylim == "auto":
                    _l = np.asarray(trace, float)
                    _lo, _hi = float(np.nanmin(_l)), float(np.nanmax(_l))
                    _p = max(0.004, 0.15 * (_hi - _lo))
                    axl.set_ylim(max(cfg.lam_min - 0.01, _lo - _p),
                                 min(1.002, _hi + _p))
                elif a.lam_ylim:
                    _lo, _hi = (float(x) for x in a.lam_ylim.split(","))
                    axl.set_ylim(_lo, _hi)
                else:
                    axl.set_ylim(cfg.lam_min - 0.02, 1.0)
            _nc = N[idx].mean(0)
            _lc = L[idx].mean(0)
            _nsm = _nc if a.adapt_smooth <= 0 else moving_avg(_nc, cfg,
                                                              a.adapt_smooth)
            _lsm = _lc if a.adapt_smooth <= 0 else moving_avg(_lc, cfg,
                                                              a.adapt_smooth)
            variants = ["2", "3"] if a.combo == "both" else [a.combo]
            for var in variants:
                if var == "2":
                    figc, axc = plt.subplots(
                        2, 1, figsize=(a.width, a.combo_height * 0.97),
                        sharex=True,
                        gridspec_kw={"height_ratios": [1.15, 1.0]},
                        constrained_layout=True)
                else:
                    figc, axc = plt.subplots(
                        3, 1, figsize=(a.width, a.combo_height), sharex=True,
                        gridspec_kw={"height_ratios": [1.0, 0.74, 0.56]},
                        constrained_layout=True)
                # stacked panels share one x-axis -> squeeze the row gap
                figc.get_layout_engine().set(h_pad=0.012, hspace=a.combo_hspace,
                                             w_pad=0.02)
                # combo x-axis in SECONDS (papers read time, not steps)
                tt = tk * cfg.dt
                # (1) error panel: 4 estimators
                for m in ("EKF", "UKF", "FME", "AFME"):
                    c = moving_rms(np.sqrt(
                        (err_norm(evec_for(m, key))[idx] ** 2).mean(0)),
                        cfg, a.smooth)
                    axc[0].plot(tt, c, STYLE[m], color=COLORS[m],
                                **_mk(m, len(tt), a.dashed),
                                lw=2.0 if m == "AFME" else 1.4,
                                label=DISPLAY.get(m, m))
                # 7.5pt: "position error [m]" has to fit INSIDE the panel
                # height, else it grows past the axes into the legend row
                axc[0].set_ylabel(a.error_label, fontsize=7.5)
                if var == "3":
                    # one horizontal legend row above the stack
                    axc[0].legend(fontsize=7, ncol=4, frameon=False,
                                  loc="lower left", borderaxespad=0.1,
                                  bbox_to_anchor=(0.0, 1.02, 1.0, 0.2),
                                  mode="expand",
                                  # 1.6 x 7pt is shorter than one dash-dot
                                  # cycle, so the FME handle came out looking
                                  # solid; 3.0 shows a full "-." period
                                  handlelength=3.0, columnspacing=0.9,
                                  handletextpad=0.4)
                    # tight error y-range
                    _ecurves = [moving_rms(np.sqrt(
                        (err_norm(evec_for(m, key))[idx] ** 2).mean(0)),
                        cfg, a.smooth)[k0:k1] for m in
                        ("EKF", "UKF", "FME", "AFME")]
                    _elo = min(float(np.nanmin(c)) for c in _ecurves)
                    _ehi = max(float(np.nanmax(c)) for c in _ecurves)
                    _ep = 0.06 * (_ehi - _elo)
                    axc[0].set_ylim(max(0.0, _elo - _ep), _ehi + _ep)
                else:
                    axc[0].legend(fontsize=6.8, ncol=2, loc="upper right",
                                  framealpha=0.85)
                    axc[0].set_title(title, fontsize=10.5, pad=4)
                if var == "2":
                    # (2) shared panel: N left (step) + lambda right
                    axN = axc[1]
                    axN.plot(tt, _nsm, "-", color=a.adapt_color, lw=1.4)
                    if a.fme_ref:
                        axN.axhline(a.fme_n, ls="--", color=COLORS["FME"],
                                    lw=0.9)
                    axN.set_ylabel(r"$N_k$", fontsize=9)
                    axN.set_ylim(max(cfg.N_min - 2, _nsm.min() - 2),
                                 min(cfg.N_max, _nsm.max() + 2))
                    axL2 = axN.twinx()
                    axL2.plot(tt, _lsm, "-", color=a.adapt_color, lw=1.2,
                              alpha=0.9)
                    axL2.set_ylabel(r"$\lambda_k$", fontsize=9,
                                    color=a.adapt_color)
                    axL2.tick_params(labelsize=8, colors=a.adapt_color)
                    _lam_ylim(axL2, _lsm)
                    _lam_ticks(axL2)
                    panels = [axc[0], axN]
                else:
                    axc[1].plot(tt, _nsm, "-", color=a.adapt_color, lw=1.3)
                    if a.fme_ref:
                        axc[1].axhline(a.fme_n, ls="--",
                                       color=COLORS["FME"], lw=0.9)
                        _ref_label(axc[1], a.fme_n,
                                   f"FME $N{{=}}{a.fme_n}$")
                    axc[1].set_ylabel(r"$N_k$", fontsize=8.5)
                    axc[1].set_ylim(_nsm[k0:k1].min() - 1,
                                    _nsm[k0:k1].max() + 1)
                    from matplotlib.ticker import MaxNLocator
                    axc[1].yaxis.set_major_locator(
                        MaxNLocator(integer=True, nbins=4))
                    axc[2].plot(tt, _lsm, "-", color=a.adapt_color, lw=1.4)
                    if a.fme_ref:
                        axc[2].axhline(a.fme_lam, ls="--",
                                       color=COLORS["FME"], lw=0.9)
                        _ref_label(axc[2], a.fme_lam,
                                   f"FME $\\lambda{{=}}{a.fme_lam:g}$")
                    axc[2].set_ylabel(r"$\lambda_k$", fontsize=9)
                    _lam_ylim(axc[2], _lsm)
                    # 2-decimal lambda labels: narrower than 0.875/0.900/0.925,
                    # so the tick column no longer widens the saved figure
                    _lam_ticks(axc[2])
                    panels = list(axc)
                for _ax in panels:
                    for (w0, w1) in wins:
                        _ax.axvspan(w0, w1, color=shade, alpha=0.12, lw=0)
                _annotate(axc[0], wins, _lab, a.label_color, _sz,
                          a.label_y)
                figc.align_ylabels(list(axc))
                panels[-1].set_xlabel(a.combo_xlabel, fontsize=9,
                                      labelpad=1.0)
                panels[-1].set_xlim(EVAL_T0 + 1, EVAL_T1)
                panels[-1].set_xticks([10, 20, 30, 40])
                for ext in ("png",):   # v19: PDF 생성 안 함
                    # small pad_inches: the default 0.1 in leaves a visible
                    # band under the x-label once the stack is this short
                    _cp = os.path.join(
                        _od, f"fig_combo{var}_{key}{_sfx}.{ext}")
                    figc.savefig(_cp, bbox_inches="tight", pad_inches=0.02,
                                 dpi=150)
                    pad_png_to(_cp, a.pad_to)
                plt.close(figc)

    outabs = os.path.abspath(a.outdir)
    qnote = (f"Q_EKF={a.q_ekf:g}/{a.q_ekf_dist:g} Q_UKF={a.q_ukf:g}/{a.q_ukf_dist:g} "
             f"R_EKF={a.r_ekf:g}/{a.r_ekf_dist:g} R_UKF={a.r_ukf:g}/{a.r_ukf_dist:g}"
             " (nominal/disturb)" if split_q
             else f"Q_EKF={a.q_ekf:g} Q_UKF={a.q_ukf:g} "
                  f"R_EKF={a.r_ekf:g} R_UKF={a.r_ukf:g}")
    if method_seeds:
        snote = "seeds " + " ".join(
            f"{m}={method_seeds.get(m, a.seed)}" for m in METHODS)
    else:
        snote = f"seed {a.seed}"
    pnote = ("pattern sweep (all/helical/figure8/waypoint)" if a.pattern_sweep
             else f"pattern {a.fig_pattern}" if a.fig_pattern
             else "all-pattern RMS")
    ncombo = 2 if a.combo == "both" else 1 if a.combo else 0
    nfig = (2 + ncombo) * 2 * len(pat_list)     # {fig2,fig3,combo} x {wind,payload}
    print(f"wrote {nfig} figures to {outabs} "
          f"({snote}, {pnote}, {a.smooth:g}s moving RMS, "
          f"{a.adapt_smooth:g}s N/lam avg + raw alpha {a.raw_alpha:g}, "
          f"filters: {', '.join(methods)}, {qnote})")
    for _pat, _s in pat_list:
        _d, _x = _variant_dir(a, _pat, _s)
        _d = os.path.abspath(_d)
        _pfx = ["fig2", "fig3"] + ([f"fig_combo{a.combo}"]
                                   if a.combo and a.combo != "both"
                                   else ["fig_combo2", "fig_combo3"]
                                   if a.combo == "both" else [])
        for key in ("wind", "payload"):
            for pfx in _pfx:
                print(f"  {os.path.join(_d, f'{pfx}_{key}{_x}.png')}")


if __name__ == "__main__":
    main()
