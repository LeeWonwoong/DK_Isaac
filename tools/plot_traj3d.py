#!/usr/bin/env python3
"""
3-D trajectory figure: ground truth + estimator tracks + UWB anchors, with
the disturbance window highlighted and an optional zoomed panel -- the same
composition as the trajectory figures in recent UWB-UAV papers (GT solid,
estimators dashed/dotted, anchors as yellow squares).

  python3 tools/plot_traj3d.py --data_dir data_manual15 \
      --ckpt results/v12_50k/ckpt.pt --seed 13 --traj 2 --outdir figures_manual

  # all trajectories, no zoom panel
  python3 tools/plot_traj3d.py --data_dir data_manual15 --ckpt ... --no-zoom
"""
import argparse
import glob
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from _common import (load_cfg, make_dataset, make_runner, load_agent, run_all,
                     COLORS, METHODS, Q_EKF, Q_UKF, R_EKF, R_UKF,
                     Q_EKF_DIST, Q_UKF_DIST, R_EKF_DIST, R_UKF_DIST,
                     FME_N, FME_LAM, DISPLAY, pilot_profile, pad_windows,
                     pad_png_to)

MARK = {"EKF": "|", "UKF": "*", "FME": "o", "AFME": None}
MSIZE = {"EKF": 5.0, "UKF": 5.0, "FME": 3.2, "AFME": 0}


def _mk(m, n):
    """실선 + 마커 스타일 인자. 파선/점선은 3-D 원근이나 좁은 패널에서
    끊겨 보여 오히려 구분이 어렵다 -- 선은 전부 실선으로 두고 마커로 나눈다."""
    return dict(marker=MARK[m], markevery=max(1, n // 16),
                markersize=MSIZE[m], markerfacecolor="none",
                markeredgewidth=0.9)


GT_GREEN = "#0bb04a"
GT_LIME = "#7ac943"      # 연두 후보
GT_BLUE = "#1f4fd8"      # 3-D 의 ground truth (원웅 지정 2026-07-30). 예전에는
                         # 이 파랑이 DRLA-FME 였고 GT 가 검정이었는데, combo 와
                         # 색을 맞추려고 서로 바꿨다: DRLA-FME 검정 / GT 파랑.
GT_COLOR = GT_GREEN      # 확정 (원웅 2026-07-30): GT 초록 / DRLA-FME 검정.
                         # --gt-color 로 덮어쓸 수 있다 (이름 또는 #hex)
COL3D = dict(COLORS)     # combo 와 동일 (DRLA-FME = 검정)
BOX_YELLOW = "#e8b800"   # 앵커 프레임 (원웅 지정: 노란 굵은 파선)


def add_flat_highlight(fig, ax, pts, mask, label):
    """UIFM-SLAC-style FLAT yellow rectangle over the disturbance segment.

    Drawn in the axes 2-D screen space (not a 3-D volume): the segment
    points are projected with the CURRENT view and their screen bounding
    box is shaded. Call AFTER ax.view_init (a canvas draw settles the
    projection first).
    """
    if not mask.any():
        return
    import matplotlib.patches as mpatches
    from mpl_toolkits.mplot3d import proj3d
    fig.canvas.draw()
    p = pts[mask]
    x2, y2, _ = proj3d.proj_transform(p[:, 0], p[:, 1], p[:, 2],
                                      ax.get_proj())
    disp = ax.transData.transform(np.column_stack([x2, y2]))
    fr = ax.transAxes.inverted().transform(disp)
    fx0, fy0 = fr.min(0) - 0.015
    fx1, fy1 = fr.max(0) + 0.015
    rect = mpatches.Rectangle(
        (fx0, fy0), fx1 - fx0, fy1 - fy0, transform=ax.transAxes,
        facecolor="#fff3a3", alpha=0.45, edgecolor="#5a5a5a",
        linewidth=0.9)
    # Axes3D asks every artist for a depth via do_3d_projection(); a plain
    # 2-D patch lacks it. Return a huge depth so the panel is treated as
    # the FARTHEST artist -> drawn first -> stays behind the 3-D tracks.
    rect.do_3d_projection = lambda *a, **k: 1e9
    ax.add_patch(rect)
    ax.text2D(0.5 * (fx0 + fx1), fy1 - 0.012, label,
              transform=ax.transAxes, ha="center", va="top",
              fontsize=8.5, style="italic", color="#6b5b00", zorder=1)


def add_box_highlight(ax, pts, mask, label, pad=0.35, color="#9aa7b4"):
    """Translucent 3-D box around the disturbed segment.

    Replaces the screen-space panel: that one is a flat rectangle in the
    CURRENT projection, so it also covers whatever else happens to project
    inside it and it moves when the view angle changes. A real axis-aligned
    box in world coordinates hugs only the disturbed part of the path, which
    is what makes the window readable on a non-self-intersecting trajectory.
    """
    if not mask.any():
        return
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    q = pts[mask]
    lo, hi = q.min(0) - pad, q.max(0) + pad
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    faces = [[v[0], v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]],
             [v[0], v[1], v[5], v[4]], [v[2], v[3], v[7], v[6]],
             [v[1], v[2], v[6], v[5]], [v[0], v[3], v[7], v[4]]]
    ax.add_collection3d(Poly3DCollection(
        faces, facecolor=color, alpha=0.13, edgecolor="#8a7400",
        linewidths=0.7, zsort="min"))
    ax.text(0.5 * (x0 + x1), 0.5 * (y0 + y1), z1 + 0.12, label,
            ha="center", va="bottom", fontsize=8.5, style="italic",
            color="#6b5b00", zorder=6)


def meta_windows(sc):
    out = []
    if sc.get("sustained"):
        for w in sc["sustained"]:
            out.append((w["start_s"], w["start_s"] + w["duration_s"],
                        "sustained wind"))
    if sc.get("mass"):
        m = sc["mass"]
        out.append((m["onset_s"], m["onset_s"] + m["duration_s"],
                    "payload attached"))
    return out



def _rotate_xy(pts, deg, centre):
    """앵커 사각 중심을 축으로 xy 평면 회전 (DISPLAY ONLY)."""
    th = np.radians(float(deg))
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    out = np.asarray(pts, float).copy()
    out[:, :2] = (out[:, :2] - centre) @ R.T + centre
    return out


def _auto_rot_deg(gt, dt, t0=1.0, t1=15.0, win=1.5, thresh_deg=6.0):
    """출발 후 처음 만나는 직진 구간을 +x 와 나란하게 만들 회전각.

    '가장 직진적인' 구간이 아니라 '첫 번째' 직진 구간을 쓴다 -- 요청이
    "start 에서 첫 turn 전까지"이기 때문이다. 전역 최소를 쓰면 비행 후반의
    다른 직선을 집어 엉뚱하게 크게 돌아간다.
    """
    v = gt[:, 3:5]
    hd = np.arctan2(v[:, 1], v[:, 0])
    best = None
    t = t0
    while t + win <= t1 and int((t + win) / dt) <= len(gt):
        seg = np.unwrap(hd[int(t / dt):int((t + win) / dt)])
        sd = float(np.degrees(seg.std()))
        m = float(np.degrees(seg.mean()))
        if sd < thresh_deg:                      # 처음 만나는 직진 구간
            return (-m, t, sd)
        if best is None or sd < best[2]:
            best = (-m, t, sd)
        t += 0.5
    return best if best else (0.0, 0.0, 0.0)


def _trim_white(path, pad=6):
    """Crop the uniform white border off a saved PNG.

    matplotlib inscribes the 3-D cube in a square axes box, so a vertically
    squashed scene leaves a wide empty band that `bbox_inches="tight"` does
    not remove (the band is INSIDE the axes). Trimming pixels is the reliable
    fix and costs nothing. No-op if Pillow is unavailable.
    """
    try:
        from PIL import Image, ImageChops
    except Exception:
        return
    try:
        im = Image.open(path).convert("RGB")
        bg = Image.new("RGB", im.size, (255, 255, 255))
        bbox = ImageChops.difference(im, bg).getbbox()
        if not bbox:
            return
        l, t, r, b = bbox
        l, t = max(0, l - pad), max(0, t - pad)
        r, b = min(im.size[0], r + pad), min(im.size[1], b + pad)
        im.crop((l, t, r, b)).save(path)
    except Exception:
        pass


def draw_scene(ax, cfg, gt, est, wins, dt, title, zoom=None, zscale=1.0,
               anchor_z=None, err_track=None, err_clim=None,
               hl_line=False):
    anchors = np.array([list(a) for a in cfg.anchors], dtype=float)
    # DISPLAY-ONLY origin shift (paper convention): translate so the anchor
    # square reads 0..8 m instead of 1..9 m. Pure translation -- ranges and
    # every error are invariant, the estimator maths all ran in the original
    # frame. The tex lists the anchors as (0,0,0),(8,0,3),(8,8,0),(0,8,3).
    _sh = np.array([anchors[:, 0].min(), anchors[:, 1].min(), 0.0])
    anchors = anchors - _sh
    # DISPLAY-ONLY anchor height override (--anchor-z). cfg.anchors is what
    # the RANGES were synthesised from; this only moves the drawn markers, so
    # use it strictly to preview a different rig geometry. If the paper is to
    # claim that height, cfg.anchors must be changed and the run redone.
    if anchor_z is not None:
        anchors[anchors[:, 2] > 0, 2] = float(anchor_z)
    gt = gt.copy(); gt[:, :3] = gt[:, :3] - _sh
    est = {m: e - _sh for m, e in est.items()}
    # anchor frame: markers + drop lines + dashed ground rectangle
    ax.scatter(anchors[:, 0], anchors[:, 1], anchors[:, 2], marker="s",
               s=48, c="#ffd400", edgecolors="k", linewidths=0.6,
               depthshade=False, zorder=5, clip_on=False)
    # clip_on=False: 축 범위를 앵커 사각에 딱 맞췄기 때문에 (0,0),(8,0),(8,8),(0,8)
    # 의 마커가 경계에서 반쯤 잘려 나갔다. 범례에서는 제외 (label 없음).
    xs = [anchors[:, 0].min(), anchors[:, 0].max()]
    ys = [anchors[:, 1].min(), anchors[:, 1].max()]
    _top = float(anchors[:, 2].max())
    # anchor frame drawn as a BLUE wireframe box: ground rectangle, top
    # rectangle at the anchor plane, and the four verticals joining them.
    # It gives the eye a metric reference the bare markers did not.
    _BOX = BOX_YELLOW
    rect = [(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]),
            (xs[0], ys[1]), (xs[0], ys[0])]
    for _z, _al in ((0.0, 0.95), (_top, 0.85)):
        ax.plot([p[0] for p in rect], [p[1] for p in rect], _z,
                ls=(0, (6, 3)), lw=1.8, color=_BOX, alpha=_al)
    for (_x, _y) in rect[:4]:
        ax.plot([_x, _x], [_y, _y], [0, _top], ls=(0, (6, 3)), lw=1.8,
                color=_BOX, alpha=0.75)

    T = gt.shape[0]
    mask = np.zeros(T, dtype=bool)
    for (s0, s1, _) in wins:
        mask[int(s0 / dt):min(int(s1 / dt), T)] = True

    # estimator tracks (downsampled, thin) UNDER the ground truth
    order = [m for m in METHODS if m in est]
    for m in order:
        e = est[m]
        ax.plot(e[:, 0], e[:, 1], e[:, 2], "-", color=COL3D[m],
                lw=1.7 if m == "AFME" else 1.0,
                alpha=0.95 if m == "AFME" else 0.8,
                label=DISPLAY.get(m, m), **_mk(m, len(e)))

    # ground truth. 위치오차는 0.1~0.2 m 인데 상자는 8 m 라, 추정 트랙을 겹쳐
    # 그려도 1~2 % 차이는 눈에 보이지 않는다 -- 선만 뭉쳐 지저분해질 뿐이다.
    # err_track 이 주어지면 오차를 위치가 아니라 COLOR 로 싣는다: 참값 경로를
    # 그 시점의 추정오차로 칠하면 "어느 구간에서 추정이 나빠졌나"가 한눈에 보이고,
    # 외란 구간이 색으로 드러난다.
    if err_track is not None:
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
        from matplotlib.colors import Normalize
        _p = gt[:, :3]
        _seg = np.stack([_p[:-1], _p[1:]], axis=1)
        _c = 0.5 * (err_track[:-1] + err_track[1:])
        _lo, _hi = err_clim if err_clim else (float(np.percentile(err_track, 2)),
                                              float(np.percentile(err_track, 98)))
        _lc = Line3DCollection(_seg, cmap="inferno_r",
                               norm=Normalize(_lo, max(_hi, _lo + 1e-6)),
                               linewidths=2.2, zorder=4)
        _lc.set_array(_c)
        ax.add_collection3d(_lc)
        ax._err_lc = _lc                      # 컬러바용
    else:
        ax.plot(gt[:, 0], gt[:, 1], gt[:, 2], "-", color=GT_COLOR, lw=1.4,
                label="Ground truth", zorder=4)
        if hl_line and mask.any():
            # 외란 구간을 상자가 아니라 경로 자체에 굵은 빨간 선으로 얹는다.
            # 창이 여러 개면 NaN 으로 끊어 각각 그려진다.
            _hg = gt[:, :3].astype(float).copy()
            _hg[~mask] = np.nan
            ax.plot(_hg[:, 0], _hg[:, 1], _hg[:, 2], "-", color="#d62728",
                    lw=3.2, alpha=0.95, zorder=6, label="disturbance")
    ax.scatter(*gt[0, :3], marker="o", s=30, c=GT_COLOR, depthshade=False)
    ax.text(gt[0, 0], gt[0, 1], gt[0, 2] + 0.25, "start", fontsize=7.5)

    if zoom is None:
        # 앵커가 눈금 끝에 오도록 축을 앵커 사각/평면에 정확히 맞춘다
        # (0,0,0) (8,0,h) (8,8,0) (0,8,h). 궤적이 넘치면 그만큼만 넓힌다.
        # x축을 반전해 x·y 눈금이 (0,0) 에서 만나게 한다 (원웅 지정)
        ax.set_xlim(max(xs[1], gt[:, 0].max()), min(xs[0], gt[:, 0].min()))
        ax.set_ylim(min(ys[0], gt[:, 1].min()), max(ys[1], gt[:, 1].max()))
        ax.set_zlim(0, max(_top, float(gt[:, 2].max())))
    else:
        p = gt[mask][:, :3] if mask.any() else gt[:, :3]
        pad = 0.6
        ax.set_xlim(p[:, 0].min() - pad, p[:, 0].max() + pad)
        ax.set_ylim(p[:, 1].min() - pad, p[:, 1].max() + pad)
        # keep the FULL vertical scale (0 .. anchor plane): a tight z-crop
        # stretches the axis and makes centimetre-level z jitter look wild
        ax.set_zlim(0, max(anchors[:, 2].max(), p[:, 2].max()) + 0.3)
    from matplotlib.ticker import MultipleLocator
    for _axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        _axis.set_major_locator(MultipleLocator(1.0))
    # 3-D 기본 여백이 과해 숫자가 눈금에서, 축 이름이 숫자에서 멀리 뜬다.
    ax.set_xlabel("x (m)", fontsize=8, labelpad=-8)
    ax.set_ylabel("y (m)", fontsize=8, labelpad=-8)
    ax.set_zlabel("z (m)", fontsize=8, labelpad=-1)
    ax.tick_params(labelsize=7, pad=-3)
    ax.tick_params(axis="z", pad=-1)
    try:
        # True 1:1:1 metres makes the z axis as tall as the 8 m room while the
        # flight only uses ~1 m of it, so the tracks pile up near the floor.
        # `zscale` < 1 squashes the vertical axis for readability; it is a
        # DISPLAY aspect only, no coordinate is altered.
        ax.set_box_aspect((np.ptp(ax.get_xlim()), np.ptp(ax.get_ylim()),
                           np.ptp(ax.get_zlim()) * float(zscale)))
    except Exception:
        pass
    if title:
        ax.set_title(title, fontsize=10)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data_dir", required=True)
    ap.add_argument("--split", default="heldout")
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--seed", type=int, default=13)
    ap.add_argument("--traj", type=int, default=-1,
                    help="trajectory index; -1 = all")
    ap.add_argument("--outdir", default="figures_manual")
    ap.add_argument("--stride", type=int, default=0,
                    help="0 (default) = draw ONLY the post-measurement-update "
                         "estimates at the 10 Hz UWB epochs; prediction "
                         "sub-steps between updates are never drawn. "
                         "Any n>0 = every n-th 50 Hz step.")
    ap.add_argument("--filters", default="EKF,UKF,FME,AFME",
                    help="comma list of estimator tracks to draw (fewer = "
                         "clearer; the quantitative comparison lives in the "
                         "error-time-series figure, not here)")
    ap.add_argument("--est-smooth", type=float, default=0.0,
                    help="optional display-only moving average [s] on the "
                         "estimator tracks (0 = raw estimates)")
    ap.add_argument("--zscale", type=float, default=0.98,
                    help="display-only vertical squash of the 3-D box "
                         "(1.0 = true metric aspect)")
    ap.add_argument("--highlight", default="line",
                    choices=["none", "box", "panel", "line"],
                    help="'box' = translucent 3-D box hugging the disturbed "
                         "segment (readable only if the path does not cross "
                         "itself); 'panel' = the old screen-space rectangle")
    ap.add_argument("--highlight-pad", dest="highlight_pad", type=float,
                    default=0.35, help="margin [m] around the disturbed "
                                       "segment when --highlight box")
    ap.add_argument("--legend-mode", dest="legend_mode", default="top",
                    choices=["top", "box"],
                    help="'top' = 큐브 위 가로 한 줄(기본), "
                         "'box' = 큐브 안 오른쪽 위 세로 상자")
    ap.add_argument("--legend-xy", dest="legend_xy", default="0.93,0.88",
                    help="box 모드 범례 위치 'x,y' (축 좌표, upper right 기준)")
    # 0.90 이면 큐브 윗면과 범례 사이에 40~50 px 흰 띠가 남는다. 큐브 높이가
    # 시점(elev)·궤적에 따라 달라져 값 하나로는 안 맞으므로 make_all.sh 가
    # 장면별로 준다 (wind 0.81 / mass 0.86 -> combo 와 같은 5 px 간격).
    ap.add_argument("--legend-y", dest="legend_y", type=float, default=0.90,
                    help="legend anchor in AXES coords; the axes is oversized "
                         "to crop the 3-D cube's empty band, so 1.0 sits off "
                         "canvas -- lower this to close the gap")
    ap.add_argument("--error-track", dest="error_track", default="",
                    help="참값 경로를 이 필터의 3-D 오차로 색칠한다 "
                         "(예: AFME). 겹친 추정 트랙 대신 오차를 색으로 싣는 "
                         "방식 -- 8 m 상자에서 0.1 m 오차는 위치로는 안 보인다. "
                         "빈 값이면 기존 방식(검은 참값 + 추정 트랙).")
    ap.add_argument("--error-label", dest="error_label",
                    default="DRLA-FME position error [m]")
    ap.add_argument("--shift-traj", dest="shift_traj", default="",
                    help="DISPLAY-ONLY 궤적 평행이동 'dx,dy' [m]. 회전과 같은 "
                         "성격 -- 앵커는 그대로이므로 상대 기하가 실제와 달라진다.")
    ap.add_argument("--trim-after", dest="trim_after", type=float, default=None,
                    help="이 시각[s] 이후 구간을 그리지 않는다 (복귀 turn 제거).")
    ap.add_argument("--rotate-traj", dest="rotate_traj", default="",
                    help="DISPLAY-ONLY 궤적 회전. 'auto' 는 출발 직후 직진 "
                         "구간이 +x 와 나란해지도록 각을 계산하고, 숫자를 "
                         "주면 그 각[deg]만큼 앵커 사각 중심을 축으로 돌린다. "
                         "앵커·격자는 그대로이므로 그림 속 궤적과 앵커의 상대 "
                         "기하는 실제와 달라진다 -- 구도용이며, 거리 측정이 "
                         "이 배치에서 나왔다는 뜻이 아니다.")
    # 그림 크기: 0.49\textwidth (= 3.5 in) 슬롯에 **1:1** 로 실리는 크기가
    # 기본이다. 그림이 크면 LaTeX 이 축소하면서 축 라벨이 5 pt 급으로
    # 쪼그라든다. 3.6 x 2.7 in 으로 뽑고 pad_inches=0.02 로 여백을 깎으면
    # 저장본이 3.5 in 안쪽으로 들어와 폰트가 그대로 실린다.
    ap.add_argument("--width", type=float, default=3.6,
                    help="패널 하나의 폭 [in]. 0.49\\textwidth 에 1:1 로 실리는 "
                         "값이 기본 (예전 4.2 → 축소되며 라벨이 작아졌다)")
    ap.add_argument("--height", type=float, default=2.7,
                    help="그림 높이 [in]; zoom 패널이 붙으면 x1.26")
    ap.add_argument("--pad-to", dest="pad_to", default="",
                    help="저장 후 'WxH'[in] 캔버스로 흰 여백 패딩. combo 와 "
                         "가로 2단으로 나란히 놓을 때 두 파일의 픽셀 크기를 "
                         "같게 맞추는 용도 (예: 3.6x2.72).")
    ap.add_argument("--gt-color", dest="gt_color", default="",
                    help="ground truth 선·start 점 색. 'lime'(연두 #7ac943) / "
                         "'green'(#0bb04a) / '#rrggbb'. 기본은 파랑 #1f4fd8.")
    ap.add_argument("--suffix", default="",
                    help="파일명 접미사: traj3d_<i><suffix>.png")
    ap.add_argument("--no-zoom", action="store_true")
    ap.add_argument("--no-title", action="store_true",
                    help="drop the per-panel title (it only eats headroom "
                         "once the figure is placed in the paper)")
    ap.add_argument("--anchor-z", dest="anchor_z", type=float, default=None,
                    help="DISPLAY-ONLY anchor height [m]. cfg.anchors is what "
                         "the UWB ranges were synthesised from, so this only "
                         "moves the drawn markers -- a preview, not a rig "
                         "change. Claiming this height in the paper requires "
                         "editing cfg.anchors and re-running.")
    ap.add_argument("--elev", type=float, default=32.0)   # 원래 30 에서 살짝만 위
    ap.add_argument("--azim", type=float, default=-52.0)
    ap.add_argument("--device", default="cpu")
    a = ap.parse_args()
    if a.gt_color:
        globals()["GT_COLOR"] = {"lime": GT_LIME, "green": GT_GREEN,
                                 "blue": GT_BLUE}.get(a.gt_color.lower(),
                                                      a.gt_color)

    os.makedirs(a.outdir, exist_ok=True)
    cfg = load_cfg(a.data_dir)
    ds, M = make_dataset(cfg, a.device)
    run = make_runner(cfg, ds, a.device, a.seed)
    agent = load_agent(cfg, a.ckpt, a.device)
    # SCENARIO-level (Q,R) regime, same rule as tools/make_table.py and
    # tools/eval_manual.py: a wind / payload trajectory IS a disturbance
    # scenario, so its EKF/UKF tracks are drawn from the disturbance-tuned
    # rollout. Otherwise the 3-D figure and the RMSE table would show
    # different estimators.
    _split = (Q_EKF_DIST != Q_EKF or Q_UKF_DIST != Q_UKF
              or R_EKF_DIST != R_EKF or R_UKF_DIST != R_UKF)
    res = run_all(run, cfg, a.device, M, agent,
                  q_ekf=Q_EKF, q_ukf=Q_UKF, r_ekf=R_EKF, r_ukf=R_UKF,
                  fme_N=FME_N, fme_lam=FME_LAM,
                  q_ekf_dist=Q_EKF_DIST if _split else None,
                  q_ukf_dist=Q_UKF_DIST if _split else None,
                  r_ekf_dist=R_EKF_DIST if _split else None,
                  r_ukf_dist=R_UKF_DIST if _split else None)
    metas = [json.load(open(f)) for f in
             sorted(glob.glob(os.path.join(a.data_dir, a.split, "meta_*.json")))]

    def evec_for(m, i):
        d = res[m]
        _sc = metas[i].get("scenario", metas[i])
        if _sc.get("type", "nominal") != "nominal" and "evec_dist" in d:
            return d["evec_dist"]
        return d["evec"]

    gt_all = ds.gt.cpu().numpy() if hasattr(ds.gt, "cpu") else np.asarray(ds.gt)
    idxs = range(M) if a.traj < 0 else [a.traj]
    for i in idxs:
        sc = metas[i].get("scenario", metas[i])
        # 음영 구간만 DISPLAY-ONLY 로 민다 (_common.PILOT_SETS[...]["win_pad"]).
        wins = pad_windows(meta_windows(sc), pilot_profile(a.data_dir))
        gt = gt_all[i]
        # evec = gt - est (evaluate.py L153), so est = gt - evec.
        # Display sampling: estimates are drawn ONLY at the 10 Hz UWB
        # measurement epochs (stride = cfg.uwb_stride). The 50 Hz record
        # also contains the prediction-only sub-steps BETWEEN updates;
        # plotting those adds a drift-and-jump sawtooth that makes the
        # tracks look far noisier than the estimator output actually is.
        us = int(getattr(cfg, "uwb_stride", 5)) if a.stride == 0 else a.stride
        sel = ([] if a.error_track
               else [m.strip() for m in a.filters.split(",")
                     if m.strip() in METHODS])
        if a.stride == 0:
            # measurement-update instants only: evaluate.py fires updates at
            # is_epoch = (t % uwb_stride == 0) with t starting from 1, i.e.
            # t = us, 2*us, ...  Index 0 is the INIT state (no measurement),
            # so start sampling at us.
            est = {m: (gt[:, :3] - np.asarray(evec_for(m, i))[i])[us::us]
                   for m in sel}
        else:
            est = {m: (gt[:, :3] - np.asarray(evec_for(m, i))[i])[::us]
                   for m in sel}
        if a.est_smooth > 0:                     # optional display smoothing
            w = max(1, int(round(a.est_smooth / (cfg.dt * us))))
            if w > 1:
                ker = np.ones(w) / w
                est = {m: np.stack([np.convolve(e[:, j], ker, mode="same")
                                    for j in range(3)], 1)
                       for m, e in est.items()}

        if a.trim_after is not None:
            _kg = int(a.trim_after / cfg.dt)
            gt = gt[:_kg]
            _ke = max(1, int(a.trim_after / (cfg.dt * us)))
            est = {m: e[:_ke] for m, e in est.items()}
            wins = [(w0, min(w1, a.trim_after), lab)
                    for (w0, w1, lab) in wins if w0 < a.trim_after]
        panels = 1 if (a.no_zoom or not wins) else 2
        fig = plt.figure(figsize=(a.width * panels + (0.4 if panels > 1 else 0),
                                  a.height if panels == 1 else a.height * 1.26))
        ax = fig.add_subplot(1, panels, 1, projection="3d")
        # zscale 은 그동안 zoom 패널에만 전달되고 메인 패널은 1.0 이었다 —
        # 그래서 메인 3-D 상자만 세로로 길게 나왔다.
        if a.rotate_traj:
            _c = np.array([float(np.mean([p[0] for p in cfg.anchors])),
                           float(np.mean([p[1] for p in cfg.anchors]))])
            if a.rotate_traj.strip().lower() == "auto":
                _deg, _t, _sd = _auto_rot_deg(gt, cfg.dt)
                print(f"  traj {i}: auto rotate {_deg:+.1f} deg "
                      f"(직진 구간 t={_t:.1f}s, 변동 {_sd:.1f} deg)")
            else:
                _deg = float(a.rotate_traj)
            gt = _rotate_xy(gt, _deg, _c)
            est = {m: _rotate_xy(e, _deg, _c) for m, e in est.items()}
        if a.shift_traj:
            _dx, _dy = (float(x) for x in a.shift_traj.split(","))
            gt = gt.copy(); gt[:, 0] += _dx; gt[:, 1] += _dy
            est = {m: e + np.array([_dx, _dy, 0.0]) for m, e in est.items()}
        _et = None
        if a.error_track:
            _et = np.linalg.norm(
                np.asarray(evec_for(a.error_track.strip(), i))[i], axis=1)
        draw_scene(ax, cfg, gt, est, wins, cfg.dt,
                   "" if a.no_title
                   else f"Manual flight #{i} ({sc.get('type', '?')})",
                   zscale=a.zscale, anchor_z=a.anchor_z, err_track=_et,
                   hl_line=(a.highlight == "line"))
        if _et is not None and getattr(ax, "_err_lc", None) is not None:
            # 3-D 축에 colorbar 를 붙이면 큐브 위로 겹쳐 들어온다. 전용 축을
            # 캔버스 상단에 가로로 두어 경로를 가리지 않게 한다.
            cax = fig.add_axes([0.30, 0.93, 0.42, 0.026])
            cb = fig.colorbar(ax._err_lc, cax=cax, orientation="horizontal")
            cb.set_label(a.error_label, fontsize=7.2, labelpad=2)
            cb.ax.tick_params(labelsize=6.3, pad=1)
            cb.outline.set_linewidth(0.4)
        ax.view_init(elev=a.elev, azim=a.azim)
        _h, _l = ax.get_legend_handles_labels()
        # 범례 순서: 기준(참값) 먼저 -> 베이스라인 -> 제안 기법 마지막.
        # (앵커 노란 사각은 범례에 넣지 않는다 -- 캡션의
        #  "Yellow squares: UWB anchors." 한 줄이 더 깔끔하다.)
        _ord = (["Ground truth"] + [DISPLAY[m] for m in METHODS]
                + ["disturbance"])
        _pair = sorted(zip(_l, _h),
                       key=lambda p: (_ord.index(p[0]) if p[0] in _ord
                                      else len(_ord)))
        _l = [p[0] for p in _pair]; _h = [p[1] for p in _pair]
        # 축을 캔버스보다 크게 잡아 두었으므로 축 좌표 1.0 은 캔버스 밖이다.
        # 범례를 큐브 윗면 바로 위(축 좌표 ~0.86)에 붙여 빈 띠를 없앤다.
        # 오차 색칠 모드에서는 트랙이 없어 범례 자체가 비므로 건너뛴다.
        if _l and a.legend_mode == "box":
            # 큐브 안 오른쪽 위에 세로 범례(테두리 있는 상자). 위쪽 띠를 쓰지
            # 않으므로 같은 캔버스에서 큐브를 더 크게 그릴 수 있다. 위치는
            # --legend-xy 로 옮긴다 (축 좌표, 앵커 마커와 겹치지 않게).
            _lx, _ly = (float(v) for v in a.legend_xy.split(","))
            ax.legend(_h, _l, fontsize=6.2, ncol=1,
                      loc="upper right", bbox_to_anchor=(_lx, _ly),
                      frameon=True, framealpha=0.88, edgecolor="#9a9a9a",
                      fancybox=False, borderpad=0.4, labelspacing=0.32,
                      handlelength=1.5, handletextpad=0.4,
                      borderaxespad=0.0).get_frame().set_linewidth(0.5)
        elif _l:
            # 한 줄 범례가 그림보다 넓어지면 bbox_inches="tight" 가 그만큼
            # 캔버스를 넓혀 3.5 in 슬롯을 넘긴다 -> 간격·핸들을 좁게 잡는다.
            ax.legend(_h, _l, fontsize=6.2, frameon=False,
                      ncol=max(1, len(_l)),
                      loc="lower center", bbox_to_anchor=(0.5, a.legend_y),
                      columnspacing=0.7, handlelength=1.3, handletextpad=0.3,
                      borderaxespad=0.0)
        _mask = np.zeros(gt.shape[0], dtype=bool)
        for (_s0, _s1, _l) in wins:
            _mask[int(_s0 / cfg.dt):min(int(_s1 / cfg.dt), gt.shape[0])] = True
        _sh2 = np.array([min(a[0] for a in cfg.anchors),
                         min(a[1] for a in cfg.anchors), 0.0])
        _lab = wins[0][2] if wins else ""
        _pts = gt[:, :3] - _sh2
        if a.highlight == "box":
            add_box_highlight(ax, _pts, _mask, _lab, pad=a.highlight_pad)
        elif a.highlight == "panel":
            add_flat_highlight(fig, ax, _pts, _mask, _lab)
        if panels == 2:
            ax2 = fig.add_subplot(1, 2, 2, projection="3d")
            draw_scene(ax2, cfg, gt, est, wins, cfg.dt,
                       "" if a.no_title else "disturbance window (zoom)",
                       zoom=True, zscale=a.zscale, anchor_z=a.anchor_z,
                       hl_line=(a.highlight == "line"))
            ax2.view_init(elev=a.elev, azim=a.azim)
            if a.highlight == "box":
                add_box_highlight(ax2, _pts, _mask, _lab, pad=a.highlight_pad)
            elif a.highlight == "panel":
                add_flat_highlight(fig, ax2, _pts, _mask, _lab)
        if panels == 1:
            # 3-D axes reserve a large bbox for the cube, so tight_layout
            # leaves a wide empty band under the plot. Place the axes by hand.
            # matplotlib inscribes the (flat) 3-D cube in a square axes box,
            # so a squashed z leaves a wide empty band. Oversize the axes and
            # let bbox_inches="tight" crop it back to the drawn content.
            ax.set_position([-0.04, -0.12, 1.08, 1.20])
        else:
            fig.tight_layout()
        for ext in ("png",):   # v19: PDF 생성 안 함
            _p = os.path.join(a.outdir, f"traj3d_{i:02d}{a.suffix}.{ext}")
            fig.savefig(_p, bbox_inches="tight", pad_inches=0.02, dpi=150)
            _trim_white(_p)
            pad_png_to(_p, a.pad_to)
        plt.close(fig)
        print(f"wrote traj3d_{i:02d}{a.suffix}.png")


if __name__ == "__main__":
    main()
